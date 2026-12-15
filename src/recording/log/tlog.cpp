#include "log/tlog.hpp"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <string_view>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace tase::log {

namespace {
void json_str(std::string& o, const char* s) {
  o += '"';
  for (const char* p = s; *p; ++p) {
    const unsigned char c = static_cast<unsigned char>(*p);
    if (c == '"' || c == '\\') { o += '\\'; o += char(c); }
    else if (c < 0x20) { char b[8]; std::snprintf(b, sizeof b, "\\u%04x", c); o += b; }
    else o += char(c);
  }
  o += '"';
}
std::int64_t clock_ns(clockid_t id) {
  timespec ts{};
  clock_gettime(id, &ts);
  return std::int64_t(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}
void field_json(std::string& o, const FieldInfo& f, std::uint64_t offset) {
  o += "{\"name\":"; json_str(o, f.name);
  o += ",\"ctype\":"; json_str(o, f.ctype);
  o += ",\"shape\":[";
  if (f.kind == 'M') o += std::to_string(f.rows) + "," + std::to_string(f.cols);
  else if (f.kind == 'A') o += std::to_string(f.cols);
  o += "],\"offset\":" + std::to_string(offset);
  o += ",\"size\":" + std::to_string(f.size);
  o += ",\"unit\":"; json_str(o, f.unit);
  o += ",\"doc\":"; json_str(o, f.doc);
  o += "}";
}
}

std::string schema_json_impl(const char* record, const char* stream, int schema_version, std::size_t struct_size,
                             const FieldInfo* fields, std::size_t n, const std::string& meta_json) {
  std::string o = "{\"format\":\"tase.tlog\",\"version\":" + std::to_string(kTlogVersion);
  o += ",\"stream\":"; json_str(o, stream);
  o += ",\"record\":"; json_str(o, record);
  o += ",\"schema_version\":" + std::to_string(schema_version);
  o += ",\"byte_order\":\"little\"";
  o += ",\"record_size\":" + std::to_string(sizeof(RecordPrefix) + struct_size);
  o += ",\"prefix_size\":" + std::to_string(sizeof(RecordPrefix));
  o += ",\"torn_rule\":\"keep floor((size-data_offset)/record_size) records, then truncate at first _seq != index\"";
  o += ",\"fields\":[";
  const FieldInfo pre[2] = {
      {"_seq", "u64", 1, 1, 8, 0, "", "writer-stamped record ordinal", 'S'},
      {"_drops", "u64", 1, 1, 8, 8, "", "producer cumulative ring drops at push", 'S'}};
  for (const auto& f : pre) { field_json(o, f, f.offset); o += ","; }
  for (std::size_t i = 0; i < n; ++i) {
    field_json(o, fields[i], sizeof(RecordPrefix) + fields[i].offset);
    if (i + 1 < n) o += ",";
  }
  o += "]";
  if (!meta_json.empty()) o += ",\"meta\":" + meta_json;
  o += "}";
  return o;
}

std::string make_header_text(const std::string& schema_json_text) {

  std::string body = schema_json_text;
  const std::string clocks = "{\"created_monotonic_ns\":" + std::to_string(clock_ns(CLOCK_MONOTONIC)) +
                             ",\"created_realtime_ns\":" + std::to_string(clock_ns(CLOCK_REALTIME)) + ",";
  body.replace(0, 1, clocks);
  std::size_t total = 16 + body.size() + 1;
  const std::size_t padded = (total + kDataAlign - 1) / kDataAlign * kDataAlign;
  body.append(padded - total, ' ');
  body += '\n';
  return body;
}

TlogFile::~TlogFile() { close(); }

static bool write_all(int fd, const void* data, std::size_t n, int& err) {
  const char* p = static_cast<const char*>(data);
  while (n > 0) {
    const ssize_t w = ::write(fd, p, n);
    if (w < 0) {
      if (errno == EINTR) continue;
      err = errno;
      return false;
    }
    p += w;
    n -= std::size_t(w);
  }
  return true;
}

bool TlogFile::open(const std::string& path, const std::string& header_json, std::size_t record_size) {
  close();
  errno_ = 0;
  fd_ = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (fd_ < 0) { errno_ = errno; return false; }
  const std::string header = make_header_text(header_json);
  unsigned char pre[16];
  std::memcpy(pre, kTlogMagic, 8);
  const std::uint32_t ver = kTlogVersion, len = std::uint32_t(header.size());
  std::memcpy(pre + 8, &ver, 4);
  std::memcpy(pre + 12, &len, 4);
  static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "tlog assumes a little-endian host");
  if (!write_all(fd_, pre, 16, errno_) || !write_all(fd_, header.data(), header.size(), errno_)) {
    const int failure = errno_; close(); errno_ = failure; return false;
  }
  data_offset_ = 16 + header.size();
  (void)record_size;
  if (!sync()) { const int failure = errno_; close(); errno_ = failure; return false; }
  return true;
}

bool TlogFile::append(const void* data, std::size_t bytes) {
  if (fd_ < 0) return false;
  if (!write_all(fd_, data, bytes, errno_)) return false;
  bytes_ += bytes;
  return true;
}

bool TlogFile::sync() {
  if (fd_ < 0) { errno_ = EBADF; return false; }
  if (::fdatasync(fd_) == 0) return true;
  errno_ = errno;
  return false;
}

bool TlogFile::close() {
  if (fd_ < 0) return true;
  const bool synced = sync();
  const int sync_error = errno_;
  const bool closed = ::close(fd_) == 0;
  const int close_error = errno;
  fd_ = -1;
  if (!synced) errno_ = sync_error;
  else if (!closed) errno_ = close_error;
  return synced && closed;
}

TlogWriter::TlogWriter(std::string dir, TlogWriterOptions opt) : dir_(std::move(dir)), opt_(opt) {
  ::mkdir(dir_.c_str(), 0755);
}

TlogWriter::~TlogWriter() { stop(); }

bool TlogWriter::open_stream(TlogStreamBase& s, const char* name, const std::string& schema, std::size_t rec_size) {
  if (started_) return false;
  s.name_ = name;
  s.path_ = dir_ + "/" + name + ".tlog";
  if (!s.file_.open(s.path_, schema, rec_size)) return false;
  scratch_.reserve(std::max(opt_.flush_bytes, rec_size));
  return true;
}

bool TlogWriter::start() {
  if (started_) return false;
  started_ = true;
  stop_.store(false);
  thread_ = std::thread([this] { run(); });
  if (opt_.cpu >= 0) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(opt_.cpu, &set);
    pthread_setaffinity_np(thread_.native_handle(), sizeof(set), &set);
  }
  return true;
}

void TlogWriter::flush(TlogStreamBase& s, std::vector<unsigned char>& buf) {
  if (buf.empty()) return;
  if (!s.file_.append(buf.data(), buf.size())) s.write_errors_.fetch_add(1, std::memory_order_relaxed);
  buf.clear();
}

void TlogWriter::drain_stream(TlogStreamBase& s, std::vector<unsigned char>& buf) {

  for (;;) {
    const std::size_t room = (buf.capacity() - buf.size()) / s.record_size();
    if (room == 0) {
      flush(s, buf);
      continue;
    }
    const std::size_t n = s.drain(buf, room);
    s.written_.fetch_add(n, std::memory_order_relaxed);
    if (buf.size() >= opt_.flush_bytes) flush(s, buf);
    if (n < room) break;
  }
}

void TlogWriter::write_logger_event(std::int32_t kind, std::int64_t a, std::int64_t b, std::string_view text) {

  if (!events_) return;
  TlogStreamBase* ev = events_;

  drain_stream(*ev, scratch_);
  if (scratch_.capacity() - scratch_.size() < sizeof(TlogStream<EventRecord>::Slot)) flush(*ev, scratch_);
  TlogStream<EventRecord>::Slot slot{};
  slot.prefix.seq = ev->next_seq_++;
  slot.prefix.drops = events_->drops();
  slot.rec = make_event(0, kind, 0, nullptr);
  std::memcpy(slot.rec.text.data(), text.data(), std::min(slot.rec.text.size(), text.size()));
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  slot.rec.t_ns = std::int64_t(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
  slot.rec.a = a;
  slot.rec.b = b;
  const std::size_t at = scratch_.size();
  scratch_.resize(at + sizeof slot);
  std::memcpy(scratch_.data() + at, &slot, sizeof slot);
  ev->written_.fetch_add(1, std::memory_order_relaxed);
  flush(*ev, scratch_);
}

void TlogWriter::drain_all() {
  for (std::size_t i = 0; i < streams_.size(); ++i) {
    auto& s = *streams_[i];
    drain_stream(s, scratch_);
    flush(s, scratch_);
    const std::uint64_t d = s.drops();
    if (d != s.reported_drops_) {
      s.reported_drops_ = d;
      write_logger_event(kEvRingDrops, std::int64_t(i), std::int64_t(d), s.name());
    }
  }
}

void TlogWriter::run() {
  using clock = std::chrono::steady_clock;
  auto last_sync = clock::now();
  while (!stop_.load(std::memory_order_acquire)) {
    drain_all();
    if (opt_.fsync_interval_ms > 0 && clock::now() - last_sync >= std::chrono::milliseconds(opt_.fsync_interval_ms)) {
      for (auto& s : streams_)
        if (!s->file_.sync()) s->write_errors_.fetch_add(1, std::memory_order_relaxed);
      last_sync = clock::now();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(opt_.poll_ms));
  }
  drain_all();
  for (std::size_t i = 0; i < streams_.size(); ++i)
    write_logger_event(kEvStreamClose, std::int64_t(i), std::int64_t(streams_[i]->written()), streams_[i]->name());
  for (auto& s : streams_)
    if (!s->file_.close()) s->write_errors_.fetch_add(1, std::memory_order_relaxed);
}

void TlogWriter::stop() {
  if (!started_) {
    for (auto& s : streams_)
      if (!s->file_.close()) s->write_errors_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  stop_.store(true, std::memory_order_release);
  if (thread_.joinable()) thread_.join();
  started_ = false;
}

TlogInfo read_tlog_info(const std::string& path) {
  TlogInfo info;
  std::ifstream f(path, std::ios::binary);
  if (!f) { info.error = "open failed"; return info; }
  char pre[16];
  if (!f.read(pre, 16) || std::memcmp(pre, kTlogMagic, 8) != 0) { info.error = "bad magic"; return info; }
  std::uint32_t len = 0;
  std::memcpy(&info.version, pre + 8, 4);
  std::memcpy(&len, pre + 12, 4);
  if (info.version != kTlogVersion) { info.error = "unsupported version"; return info; }
  f.seekg(0, std::ios::end);
  info.data_offset = sizeof(pre) + std::uint64_t(len);
  if (f.tellg() < std::streamoff(info.data_offset)) { info.error = "short header"; return info; }
  const auto size = std::uint64_t(f.tellg());
  f.seekg(sizeof(pre));
  info.header_json.resize(len);
  if (!f.read(info.header_json.data(), len)) { info.error = "short header"; return info; }
  const auto key = info.header_json.find("\"record_size\":");
  if (key == std::string::npos) { info.error = "no record_size"; return info; }
  info.record_size = std::strtoull(info.header_json.c_str() + key + 14, nullptr, 10);
  if (info.record_size < sizeof(RecordPrefix)) { info.error = "bad record_size"; return info; }
  const std::uint64_t body = size - info.data_offset;
  info.full_records = body / info.record_size;
  info.torn_bytes = body % info.record_size;
  f.seekg(std::streamoff(info.data_offset));
  RecordPrefix p{};
  for (std::uint64_t i = 0; i < info.full_records; ++i) {
    if (!f.read(reinterpret_cast<char*>(&p), sizeof p) || p.seq != i) break;
    info.last_drops = p.drops;
    info.valid_records = i + 1;
    f.ignore(std::streamsize(info.record_size - sizeof p));
  }
  info.ok = true;
  return info;
}

}
