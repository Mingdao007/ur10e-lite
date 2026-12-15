#include "kwr_record.hpp"
#include "io/kwr_client.hpp"
#include "io/net.hpp"
#include "kwr_wrench.hpp"
#include "sensor_peer.hpp"

#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using namespace tase;
using namespace tase::io;

void check(bool ok, const std::string& message) {
  if (!ok) throw std::runtime_error(message);
}

struct Loopback {
  KwrConfig cfg;
  KwrClient client;
  int peer = -1;
  MonoNs started;

  Loopback() {
    cfg.host = "127.0.0.1";
    std::string error;
    int listener = tcp_listen(cfg.host, 0, 1, &cfg.port, &error);
    check(listener >= 0, error);
    check(client.open(cfg, &error), error);
    check(wait_readable(listener, 1000) == 1, "no client");
    peer = ::accept(listener, nullptr, nullptr);
    close_fd(listener);
    check(peer >= 0, "accept");
    started = mono_now();
    check(client.start(started), "START");
    kwr_test::begin_kwr(peer);
  }

  ~Loopback() { close_fd(peer); }

  KwrFault send(std::span<const unsigned char> bytes) {
    const auto expected = client.stats().received_bytes + bytes.size();
    kwr_test::sensor_detail::write_all(peer, bytes);
    while (client.stats().received_bytes < expected) {
      check(wait_readable(client.fd(), 1000) == 1, "no KWR bytes");
      if (auto fault = client.on_readable(mono_now()); fault != KwrFault::None) return fault;
    }
    return client.fault();
  }
};

void stream() {
  Loopback s;
  const auto frame = kwr_test::kwr_frame({1.f, -2.f, .5f, .25f, 0.f, -1.f});
  const std::array<unsigned char, 2> noise = {0, 0xaa};
  check(s.send(noise) == KwrFault::None, "noise");
  check(s.send(std::span(frame).first(7)) == KwrFault::None, "prefix");
  check(!s.client.has_frame(), "incomplete frame published");
  check(s.send(std::span(frame).subspan(7)) == KwrFault::None, "suffix");
  const auto f = s.client.latest();
  const auto record=rawRecord(f);
  check(record.wire==frame && (record.flags&tase::log::kKwrWireValid) && record.wrench==f.wrench, "log conversion");
  check(f.wire_valid && f.wire == frame && f.sequence == 1 && f.dropped_bytes_before == noise.size(),
        "framing or raw bytes");
  check(f.wrench[0] == kGravity && f.wrench[1] == -2 * kGravity && f.wrench[5] == -kGravity,
        "sign or SI conversion");
  const auto stamp = f.kernel_rx_ns >= 0 ? f.kernel_rx_ns : f.recv_return_ns;
  const auto age = f.recv_return_ns - stamp + 1;
  check(s.client.fresh(f.recv_return_ns, age), "fresh sample");
  check(!s.client.fresh(f.recv_return_ns + 1, age), "age boundary");
  s.client.drain();
  check(s.client.frames().empty() && s.client.has_frame(), "drain");
  const auto bad = kwr_test::kwr_frame({0, 0, std::numeric_limits<float>::quiet_NaN(), 0, 0, 0});
  check(s.send(bad) == KwrFault::NonFinite, "expected nonfinite fault");
  check(s.client.frames().size() == 1 && s.client.frames()[0].wire == bad &&
        s.client.fault_chunk().length > 0, "lost rejected frame");
  check(s.client.latest().sequence == 1 && !s.client.fresh(f.recv_return_ns, age), "fault not sticky");
  const auto fault=faultRecord(s.client);
  check(fault.length==s.client.fault_chunk().length && fault.source_fault==std::uint32_t(KwrFault::NonFinite), "fault log");
  s.client.stop();
  kwr_test::end_kwr(s.peer);
}

void projection() {
  KwrFrame f;
  f.wrench = {3, 2, 1, 0, 0, .5};
  KwrCalibration c;
  c.tare << 1, 2, 1, 0, 0, 0;
  c.tcp_from_sensor << 0,-1,0, 1,0,0, 0,0,1;
  c.sensor_to_tcp_m << .1,0,0;
  Eigen::Matrix3d base;
  base << -1,0,0, 0,-1,0, 0,0,1;
  KwrCalibration::Wrench expected;
  expected << 0,-2,0, 0,0,.3;
  check(c.at_tcp(f, base).isApprox(expected), "tare, axes or torque shift");

  KwrCalibration load;
  load.signed_mass_kg = 1;
  load.signed_first_moment_kg_m.x() = .1;
  base << 1,0,0, 0,-1,0, 0,0,-1;
  f.wrench = {0,0,2*kGravity, 0,-.2*kGravity,0};
  check(load.at_tcp(f, base).isZero(), "load change");
}
}

int main() try {
  stream();
  projection();
  Loopback idle;
  check(idle.client.service(idle.started + idle.cfg.initial_timeout_ns) == KwrFault::InitialTimeout,
        "silent peer");
  idle.client.stop();
  kwr_test::end_kwr(idle.peer);
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
