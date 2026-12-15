#pragma once

#include <atomic>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "log/records.hpp"
#include "log/schema.hpp"
#include "log/spsc.hpp"

namespace tase::log {

inline constexpr char kTlogMagic[8] = {'T', 'A', 'S', 'E', 'T', 'L', 'O', 'G'};
inline constexpr std::uint32_t kTlogVersion = 1;
inline constexpr std::size_t kDataAlign = 64;

class TlogFile {
 public:
  TlogFile() = default;
  ~TlogFile();
  TlogFile(const TlogFile&) = delete;
  TlogFile& operator=(const TlogFile&) = delete;

  bool open(const std::string& path, const std::string& header_json, std::size_t record_size);

  bool append(const void* data, std::size_t bytes);
  bool sync();

  bool close();
  bool is_open() const { return fd_ >= 0; }
  std::uint64_t data_offset() const { return data_offset_; }
  std::uint64_t bytes_written() const { return bytes_; }
  int last_errno() const { return errno_; }

 private:
  int fd_ = -1;
  int errno_ = 0;
  std::uint64_t data_offset_ = 0;
  std::uint64_t bytes_ = 0;
};

std::string make_header_text(const std::string& schema_json_text);

class TlogStreamBase {
 public:
  virtual ~TlogStreamBase() = default;
  const std::string& name() const { return name_; }
  const std::string& path() const { return path_; }
  std::uint64_t written() const { return written_.load(std::memory_order_relaxed); }
  std::uint64_t write_errors() const { return write_errors_.load(std::memory_order_relaxed); }
  virtual std::uint64_t drops() const = 0;
  virtual std::size_t record_size() const = 0;

 protected:
  friend class TlogWriter;

  virtual std::size_t drain(std::vector<unsigned char>& buf, std::size_t max) = 0;
  std::string name_, path_;
  TlogFile file_;
  std::uint64_t next_seq_ = 0;
  std::uint64_t reported_drops_ = 0;
  std::atomic<std::uint64_t> written_{0};
  std::atomic<std::uint64_t> write_errors_{0};
};

template <class R>
class TlogStream final : public TlogStreamBase {
 public:
  struct Slot {
    RecordPrefix prefix;
    R rec;
  };
  static_assert(sizeof(Slot) == sizeof(RecordPrefix) + sizeof(R));

  explicit TlogStream(std::size_t capacity) : ring_(capacity) {}

  bool push(const R& r) noexcept {
    Slot* s = ring_.reserve();
    if (!s) return false;
    s->prefix.seq = 0;
    s->prefix.drops = ring_.drops();
    s->rec = r;
    ring_.commit();
    return true;
  }
  std::uint64_t drops() const override { return ring_.drops(); }
  std::size_t record_size() const override { return sizeof(Slot); }
  std::size_t capacity() const { return ring_.capacity(); }

 private:
  std::size_t drain(std::vector<unsigned char>& buf, std::size_t max) override {
    return ring_.consume(max, [&](const Slot& s) {
      const std::size_t at = buf.size();
      buf.resize(at + sizeof(Slot));
      std::memcpy(buf.data() + at, &s, sizeof(Slot));
      std::memcpy(buf.data() + at, &next_seq_, sizeof(next_seq_));
      ++next_seq_;
    });
  }
  Spsc<Slot> ring_;
};

struct TlogWriterOptions {
  int poll_ms = 5;
  int fsync_interval_ms = 1000;
  std::size_t flush_bytes = 1 << 20;
  int cpu = -1;
};

class TlogWriter {
 public:
  explicit TlogWriter(std::string dir, TlogWriterOptions opt = {});
  ~TlogWriter();
  TlogWriter(const TlogWriter&) = delete;
  TlogWriter& operator=(const TlogWriter&) = delete;

  template <class R>
  TlogStream<R>* add_stream(std::size_t capacity, const std::string& meta_json = {}) {
    auto s = std::make_unique<TlogStream<R>>(capacity);
    TlogStream<R>* raw = s.get();
    if (!open_stream(*s, R::kStream, schema_json<R>(meta_json), sizeof(typename TlogStream<R>::Slot)))
      return nullptr;
    if constexpr (std::is_same_v<R, EventRecord>) events_ = raw;
    streams_.push_back(std::move(s));
    return raw;
  }

  bool start();

  void stop();
  const std::vector<std::unique_ptr<TlogStreamBase>>& streams() const { return streams_; }
  const std::string& dir() const { return dir_; }

 private:
  bool open_stream(TlogStreamBase& s, const char* name, const std::string& schema, std::size_t rec_size);
  void run();
  void drain_all();
  void flush(TlogStreamBase& s, std::vector<unsigned char>& buf);
  void drain_stream(TlogStreamBase& s, std::vector<unsigned char>& buf);
  void write_logger_event(std::int32_t kind, std::int64_t a, std::int64_t b, std::string_view text);

  std::string dir_;
  TlogWriterOptions opt_;
  std::vector<std::unique_ptr<TlogStreamBase>> streams_;
  std::vector<unsigned char> scratch_;
  TlogStream<EventRecord>* events_ = nullptr;
  std::thread thread_;
  std::atomic<bool> stop_{false};
  bool started_ = false;
};

inline EventRecord make_event(std::int64_t t_ns, std::int32_t kind, std::int32_t code, const char* text) noexcept {
  EventRecord e{};
  e.t_ns = t_ns;
  e.tick = -1;
  e.kind = kind;
  e.code = code;
  if (text) {
    std::size_t n = std::strlen(text);
    if (n > e.text.size()) n = e.text.size();
    std::memcpy(e.text.data(), text, n);
  }
  return e;
}

struct TlogInfo {
  bool ok = false;
  std::string error;
  std::uint32_t version = 0;
  std::string header_json;
  std::uint64_t data_offset = 0;
  std::uint64_t record_size = 0;
  std::uint64_t full_records = 0;
  std::uint64_t valid_records = 0;
  std::uint64_t torn_bytes = 0;
  std::uint64_t last_drops = 0;
};
TlogInfo read_tlog_info(const std::string& path);

}
