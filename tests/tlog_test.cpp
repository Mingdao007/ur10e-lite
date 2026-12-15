#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "log/records.hpp"
#include "log/spsc.hpp"
#include "log/tlog.hpp"

static std::atomic<bool> count_writer_allocations{false};
static std::atomic<unsigned> writer_allocations{0};
static thread_local bool test_thread = false;

void* operator new(std::size_t bytes) {
  if (!test_thread && count_writer_allocations.load(std::memory_order_relaxed))
    writer_allocations.fetch_add(1, std::memory_order_relaxed);
  if (auto* p = std::malloc(bytes ? bytes : 1)) return p;
  throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

using namespace tase::log;

static int fails = 0;
#define CHECK(c)                                                    \
  do {                                                              \
    if (!(c)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++fails; } \
  } while (0)

static std::int64_t now_ns() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return std::int64_t(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

template <class R>
static void check_layout() {
  std::uint32_t end = 0;
  for (const auto& f : R::kFields) {
    CHECK(f.offset == end);
    end = f.offset + f.size;
  }
  CHECK(end == sizeof(R));
  std::printf("%s: %zu fields, %zu bytes (+16 prefix)\n", R::kRecordName, R::kFields.size(), sizeof(R));
}

static void test_spsc_single() {
  Spsc<int> q(5);
  CHECK(q.capacity() == 8);
  for (int i = 0; i < 8; ++i) CHECK(q.push(i));
  CHECK(!q.push(99));
  CHECK(!q.push(100));
  CHECK(q.drops() == 2);
  int v = -1;
  for (int i = 0; i < 8; ++i) { CHECK(q.pop(v)); CHECK(v == i); }
  CHECK(!q.pop(v));
  CHECK(q.push(8));
  CHECK(q.pop(v) && v == 8);
}

static void test_spsc_threads() {
  Spsc<std::uint64_t> q(1024);
  const std::uint64_t N = 2000000;
  std::atomic<bool> done{false};
  std::uint64_t got = 0, last = 0;
  bool order_ok = true;
  std::thread consumer([&] {
    std::uint64_t v;
    for (;;) {
      const bool fin = done.load(std::memory_order_acquire);
      while (q.pop(v)) {
        if (got && v <= last) order_ok = false;
        last = v;
        ++got;
      }
      if (fin) break;
      std::this_thread::yield();
    }
  });
  std::uint64_t accepted = 0;
  for (std::uint64_t i = 1; i <= N; ++i) accepted += q.push(i);
  done.store(true, std::memory_order_release);
  consumer.join();
  CHECK(order_ok);
  CHECK(got == accepted);
  CHECK(accepted + q.drops() == N);
  std::printf("spsc threads: %llu pushed, %llu dropped (producer never waits)\n", (unsigned long long)accepted,
              (unsigned long long)q.drops());
}

static KwrRecord sample(std::int64_t i) {
  KwrRecord k{};
  k.sequence = i;
  k.kernel_rx_ns = 1000 + i;
  for (int a = 0; a < 6; ++a) {
    k.raw_kg[a] = float(a + 0.5f);
    k.wrench[a] = double(k.raw_kg[a]) * 9.80665;
  }
  k.vendor_wrench[0] = std::nan("");

  for (unsigned j = 0; j < k.wire.size(); ++j) k.wire[j] = std::uint8_t(i + j);
  k.flags = kKwrWireValid;
  return k;
}

static void test_writer(const std::string& dir) {
  TlogWriter w(dir);
  auto* kwr = w.add_stream<KwrRecord>(1024, R"({"synthetic":true})");
  auto* faults = w.add_stream<KwrFaultRecord>(4);
  auto* ev = w.add_stream<EventRecord>(64);
  CHECK(kwr && faults && ev);
  if (!kwr || !faults || !ev) return;
  CHECK(w.start());
  ev->push(make_event(now_ns(), kEvRunStart, 0, "tlog_test start"));
  for (int i = 0; i < 1024; ++i) CHECK(kwr->push(sample(i)));
  KwrFaultRecord fault{};
  fault.recv_chunk = 3;
  fault.source_fault = 1;
  fault.length = fault.bytes.size();
  fault.bytes.front() = 0x7c;
  fault.bytes.back() = 0x4e;
  CHECK(faults->push(fault));
  ev->push(make_event(now_ns(), kEvRunEnd, 0, "tlog_test end"));
  w.stop();
  for (const auto& s : w.streams()) {
    CHECK(s->write_errors() == 0 && s->drops() == 0);
    const TlogInfo info = read_tlog_info(s->path());
    CHECK(info.ok && info.valid_records == s->written());
    CHECK(info.data_offset % 64 == 0 && info.record_size == s->record_size());
    CHECK(info.torn_bytes == 0 && info.last_drops == 0);
  }
  CHECK(kwr->written() == 1024 && faults->written() == 1);

  std::ifstream f(kwr->path(), std::ios::binary);
  f.seekg(std::streamoff(read_tlog_info(kwr->path()).data_offset));
  for (std::int64_t i = 0; i < 1024; ++i) {
    RecordPrefix p{};
    KwrRecord r{};
    f.read(reinterpret_cast<char*>(&p), sizeof p);
    f.read(reinterpret_cast<char*>(&r), sizeof r);
    const auto expected = sample(i);
    CHECK(f && p.seq == std::uint64_t(i) && p.drops == 0);
    CHECK(std::memcmp(&expected, &r, sizeof r) == 0);
  }
}

static void copy_file(const std::string& a, const std::string& b) {
  std::ifstream in(a, std::ios::binary);
  std::ofstream out(b, std::ios::binary | std::ios::trunc);
  out << in.rdbuf();
}

static void test_torn(const std::string& dir) {
  const std::string src = dir + "/kwr.tlog";
  const TlogInfo full = read_tlog_info(src);
  const std::string bad = dir + "/bad-version.tlog.bin";
  copy_file(src, bad);
  {
    std::fstream patch(bad, std::ios::in | std::ios::out | std::ios::binary);
    patch.seekp(8);
    patch.put(char(kTlogVersion + 1));
  }
  CHECK(!read_tlog_info(bad).ok);

  const std::string torn = dir + "/torn.tlog.bin";
  copy_file(src, torn);
  const std::uint64_t cut = full.data_offset + (full.valid_records - 1) * full.record_size + full.record_size / 3;
  CHECK(::truncate(torn.c_str(), off_t(cut)) == 0);
  TlogInfo t = read_tlog_info(torn);
  CHECK(t.ok && t.valid_records == full.valid_records - 1 && t.torn_bytes == full.record_size / 3);

  const std::string zero = dir + "/zerotail.tlog.bin";
  copy_file(src, zero);
  {
    std::ofstream z(zero, std::ios::binary | std::ios::app);
    std::vector<char> zeros(2 * full.record_size, 0);
    z.write(zeros.data(), std::streamsize(zeros.size()));
  }
  TlogInfo zt = read_tlog_info(zero);
  CHECK(zt.ok && zt.full_records == full.valid_records + 2 && zt.valid_records == full.valid_records);
  std::printf("torn: cut tail -> %llu valid (+%llu torn bytes ignored); zero tail -> %llu valid of %llu\n",
              (unsigned long long)t.valid_records, (unsigned long long)t.torn_bytes,
              (unsigned long long)zt.valid_records, (unsigned long long)zt.full_records);
}

static void test_preallocated_backlog(const std::string& dir) {
  TlogWriterOptions options;
  options.flush_bytes = 16 * 1024;
  TlogWriter writer(dir, options);
  auto* kwr = writer.add_stream<KwrRecord>(1024);
  auto* events = writer.add_stream<EventRecord>(1024);
  CHECK(kwr && events);
  if (!kwr || !events) return;
  for (unsigned i = 0; i < 1024; ++i) {
    CHECK(kwr->push({}));
    CHECK(events->push(make_event(i, kEvRunStart, 0, "queued")));
  }
  CHECK(!kwr->push({}));
  writer_allocations.store(0);
  count_writer_allocations.store(true);
  CHECK(writer.start());
  writer.stop();
  count_writer_allocations.store(false);
  CHECK(writer_allocations.load() == 0);
  CHECK(kwr->written() == 1024 && kwr->drops() == 1 && kwr->write_errors() == 0);
  CHECK(events->written() == 1027 && events->drops() == 0 && events->write_errors() == 0);
  CHECK(read_tlog_info(kwr->path()).valid_records == 1024);
  CHECK(read_tlog_info(events->path()).valid_records == 1027);
}

int main(int argc, char** argv) {
  test_thread = true;
  if (argc != 2) return 2;
  const std::string dir = argv[1];
  ::mkdir(dir.c_str(), 0755);
#ifdef __linux__

  TlogFile write_failure;
  CHECK(!write_failure.open("/dev/full", "{}", sizeof(KwrRecord)));
  CHECK(write_failure.last_errno() != 0);
  TlogFile sync_failure;
  CHECK(!sync_failure.open("/dev/null", "{}", sizeof(KwrRecord)));
  CHECK(sync_failure.last_errno() != 0);
#endif
  check_layout<KwrFaultRecord>();
  check_layout<KwrRecord>();
  check_layout<EventRecord>();
  test_spsc_single();
  test_spsc_threads();
  test_writer(dir);
  test_torn(dir);
  test_preallocated_backlog(dir + "/backlog");
  std::printf(fails ? "tlog_test: %d FAILURES\n" : "tlog_test: OK\n", fails);
  return fails ? 1 : 0;
}
