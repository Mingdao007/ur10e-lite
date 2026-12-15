#include "controller.hpp"
#include "io/dashboard_client.hpp"
#include "io/net.hpp"
#include "io/reverse_server.hpp"
#include "io/rtde_client.hpp"
#include "wire_peer606.hpp"
#include "wire_rtde_peer.hpp"
#include <future>
#include <iostream>
#include <netinet/in.h>
#include <netinet/tcp.h>

namespace wire_test {
namespace io = tase::io;
namespace tp = tase::wire;
using std::string;
constexpr char loopback[] = "127.0.0.1";

void require(bool passed, const string& error) {
    if (!passed) throw std::runtime_error(error);
}

struct Socket {
    int fd=-1;
    std::uint16_t port=0;
    Socket()=default;
    Socket(const Socket&)=delete;
    ~Socket() {io::close_fd(fd);}
    void listen() {
        string error;
        fd=io::tcp_listen(loopback,0,1,&port,&error);
        require(fd>=0&&port,error);
    }
    void blocking(int peer) {
        fd=peer;
        require(fd>=0&&io::set_nonblocking(fd,false),"peer socket");
        const timeval timeout{3,0};
        const int yes=1;
        for(int opt:{SO_RCVTIMEO,SO_SNDTIMEO})
            require(setsockopt(fd,SOL_SOCKET,opt,&timeout,sizeof(timeout))==0,"socket timeout");
        require(setsockopt(fd,IPPROTO_TCP,TCP_NODELAY,&yes,sizeof(yes))==0,"peer TCP_NODELAY");
    }
    void accept(Socket& listener,bool keep=false) {
        require(io::wait_readable(listener.fd,3000)>0,"no loopback connection");
        blocking(::accept4(listener.fd,nullptr,nullptr,SOCK_CLOEXEC));
        if(!keep) io::close_fd(listener.fd);
    }
};

void dashboard() {
    Socket listener;
    listener.listen();
    io::DashboardConfig cfg;
    cfg.host = loopback;
    cfg.port = listener.port;
    auto peer = std::async(std::launch::async, [&] {
        Socket remote;
        remote.accept(listener);
        auto reply = [&](const string& message) {
            require(io::send_all_timeout(remote.fd, message.data(), message.size(), 2000), "Dashboard send");
        };
        reply("Connected: Universal Robots Dashboard Server\n");
        char c;
        string request;
        while (recv(remote.fd, &c, 1, 0) == 1 && c != '\n') request += c;
        require(request == "programState", "unexpected Dashboard command");
        reply("STOPPED\n");
    });
    io::DashboardClient client;
    string error;
    require(client.connect(cfg, &error), error);
    require(client.command("running\nrunning", {}).status == io::DashStatus::Refused, "embedded newline");
    const auto status = client.program_state();
    require(status.ok() && status.value == io::ProgramState::Stopped, "programState");
    peer.get();
}

tp::TpInbox receivePacket(io::ReverseServer& server, int fd, const tp::Packet& msg, int word) {
    std::array<char, tp::kMaxWire> bytes{};
    const auto n = tp::encode_ascii30(msg, bytes.data(), bytes.size());
    require(n && server.send_packet(bytes.data(), n, io::mono_now()) == io::ReverseStatus::Written, "reverse send");
    bytes.fill(0);
    require(recv(fd, bytes.data(), n, MSG_WAITALL) == static_cast<ssize_t>(n), "reverse receive");
    std::array<double, 30> raw;
    tp::TpInbox in;
    require(tp::parse_ascii30(bytes.data(), n, raw) && raw[24] == word && tp::tp_decode(raw, in), "ASCII30");
    require(std::equal(in.begin(), in.begin()+33, msg.begin()) && in.back() == msg[tp::path_end_ordinal], "606 fields");
    return in;
}

void roundtrip() {
    Socket listener, controller, pendant;
    listener.listen();
    io::RtdeConfig config;
    config.host = loopback;
    config.port = listener.port;
    config.outputs = outputs();
    config.inputs = {"input_double_register_47"};
    auto peer = std::async(std::launch::async, [&] {
        controller.accept(listener);
        return handshake(controller.fd, false);
    });
    io::RtdeClient rtde;
    string error;
    require(rtde.open(config, &error) && rtde.start(&error), error);
    constexpr double lease = 0.031;
    require(rtde.set_input(rtde.input_index(config.inputs.front()), lease), "watchdog index");
    require(rtde.send_inputs() == io::RtdeStatus::Ok && peer.get() == lease, "watchdog handshake");

    io::ReverseServer server;
    require(server.open(loopback, 0, loopback, &error), error);
    pendant.blocking(io::tcp_connect(loopback, server.port(), 2000, &error));
    require(io::wait_readable(server.listen_fd(), 2000) > 0 &&
            server.on_listen_readable(io::mono_now()) == io::AcceptResult::Accepted, "reverse accept");

    Receiver receiver(Q::Zero());
    tase::RobotState state;
    constexpr double dt = 0.002;
    auto step = [&](const tp::Packet& msg, int word) {
        receiver.consume(receivePacket(server, pendant.fd, msg, word), dt, lease, state);
        state.robot_timestamp += dt;
        std::copy_n(receiver.target.data(), 6, state.q.begin());
        auto frame = stateFrame(state);
        auto data = std::span(frame);
        rtde_detail::transfer(controller.fd, data.first(2), true);
        require(io::wait_readable(rtde.fd(), 2000) > 0 && rtde.on_readable(io::mono_now()) == io::RtdeStatus::Ok &&
                rtde.states().empty(), "partial RTDE frame");
        rtde_detail::transfer(controller.fd, data.subspan(2), true);
        const auto deadline = io::mono_now() + 2'000'000'000;
        do {
            require(io::wait_readable(rtde.fd(), io::ms_until(deadline)) > 0 &&
                    rtde.on_readable(io::mono_now()) == io::RtdeStatus::Ok, "missing RTDE frame");
        } while (rtde.states().empty());
        const auto& echo = rtde.latest();
        require(rtde.states().size() == 1 && echo.received_ns > 0 && echo.robot_timestamp == state.robot_timestamp &&
                echo.out_int == state.out_int && echo.q == state.q && echo.out_double24 == state.out_double24, "RTDE echo");
    };
    tp::Packet msg{};
    msg[tp::layout_tag] = tp::kLayoutTag;
    msg[tp::cmd_valid] = msg[tp::packet_sequence] = msg[tp::heartbeat] = 1.;
    msg[tp::session_epoch] = 8;
    step(msg, 0);
    require(rtde.latest().tp_state() == tp::kReadyHomeNext, "ready");
    msg[tp::packet_sequence]++;
    msg[tp::command_mode] = int(tp::CommandMode::Baseline);
    msg[tp::session_command] = int(tp::SessionCommand::Arm);
    msg[tp::attempt_kind] = int(tp::AttemptKind::BatchA);
    msg[tp::attempt_ordinal] = msg[tp::session_sequence] = 1.;
    msg[tp::candidate_token] = 17;
    step(msg, 364);
    require(rtde.latest().tp_state() == tp::kBaseline && rtde.latest().tp_epoch() == 8 &&
            rtde.latest().tp_token() == 17 && rtde.latest().tp_consumed_session_seq() == 1, "arm");
    msg[tp::packet_sequence]++;
    msg[tp::session_command] = int(tp::SessionCommand::Hold);
    const rb::Observation sample{0,rtde.latest().robot_timestamp,
        Eigen::Map<const rb::Q>(rtde.latest().q.data()),Eigen::Map<const rb::Q>(rtde.latest().qd.data())};
    rb::Reference next{sample.q,dt};
    next.q[0] -= .25*dt;
    const auto request=rb::JointTracker{}.step(sample,next);
    for (int i=0;i<6;++i) msg[tp::qdot_0+i]=request.qd[i];
    require(msg[tp::qdot_0]==-.25,"controller velocity");
    step(msg, 324);
    step(msg, 324);
    require(rtde.latest().q[0] == dt * msg[tp::qdot_0] && rtde.latest().out_double24 == 3, "duplicate motion");

    auto mismatched = receiver;
    auto wrongToken = msg;
    wrongToken[tp::packet_sequence]++;
    wrongToken[tp::candidate_token]++;
    auto rejected = state;
    mismatched.consume(receivePacket(server, pendant.fd, wrongToken, 324), dt, lease, rejected);
    require(rejected.tp_state() == tp::kStopped && rejected.tp_reason() == 61 &&
            receiver.target == mismatched.target, "wrong token accepted");

    auto timeout = receiver;
    auto echo = state;
    timeout.idle(lease - 1.5 * dt, echo);
    require(echo.tp_state() == tp::kBaseline, "watchdog early");
    timeout.idle(dt, echo);
    require(echo.tp_state() == tp::kStopped && echo.tp_reason() == 43, "stale packet renewed lease");

    msg[tp::packet_sequence]++;
    msg[tp::session_command] = int(tp::SessionCommand::Stop);
    msg[tp::command_mode] = int(tp::CommandMode::Stop);
    msg[tp::stop_request] = 1.;
    msg[tp::cmd_valid] = msg[tp::qdot_0] = 0.;
    step(msg, 456);
    require(rtde.latest().tp_state() == tp::kStopped && rtde.latest().tp_reason() == 4, "stop");
    require(rtde.stats().data_packages == 5 && server.stats().records == 6, "roundtrip count");
}

void malformed() {
    tp::Packet msg{};
    std::array<char, tp::kMaxWire> bytes{};
    auto size = tp::encode_ascii30(msg, bytes.data(), bytes.size());
    require(size > 0, "valid packet size");
    for (std::size_t cap = 0; cap < size; ++cap)
        require(!tp::encode_ascii30(msg, bytes.data(), cap), "short output buffer");
    msg[tp::qdot_5] = std::numeric_limits<double>::quiet_NaN();
    require(!tp::encode_ascii30(msg, bytes.data(), bytes.size()), "nonfinite request");
}
}

int main() try {
    wire_test::malformed();
    wire_test::dashboard();
    wire_test::roundtrip();
    std::cout << "Loopback only. Dashboard, RTDE v2, 606, watchdog and Stop passed.\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
