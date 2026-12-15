#include "motion.hpp"
#include "io/net.hpp"
#include "io/rtde_client.hpp"
#include "journal.hpp"

namespace rb {
namespace {
J sample(const tase::RobotState& s, int tick) {
    const Eigen::Map<const Q> q(s.q.data()), qd(s.qd.data()), tcp(s.tcp_pose.data());
    require(q.allFinite() && qd.allFinite() && tcp.allFinite() && std::isfinite(s.robot_timestamp),
            "non-finite RTDE observation");
    return fields({{"scope","rtde_capture"}, {"issued",false}, {"tick",tick},
                   {"t",s.robot_timestamp}, {"host_rx_ns",Json::Int64(s.received_ns)},
                   {"kernel_timestamp",s.received_kernel_timestamp},
                   {"actual_q_rad",array(q)}, {"actual_qd_rad_s",array(qd)},
                   {"tcp_m_rad",array(tcp)}});
}
}

J capture(const J& config, const fs::path& dir, const string& mode) {
    using namespace tase::io;
    require(mode=="teach" || mode=="record","expected teach or record");
    require(config["host"].isString() && !config["host"].asString().empty(),
            "set host in a local RTDE configuration");
    require(config["count"].isInt() && config["count"].asInt()>0,"expected positive frame count");
    const int count=config["count"].asInt();
    RtdeConfig cfg;
    cfg.host=config["host"].asString();
    const J port=config.get("port",int(cfg.port));
    require(port.isInt() && port.asInt()>0 && port.asInt()<=65535,"invalid RTDE port");
    cfg.port=static_cast<std::uint16_t>(port.asInt());
    cfg.frequency_hz=number(config.get("frequency_hz",cfg.frequency_hz));
    cfg.outputs={"timestamp","actual_q","actual_qd","actual_TCP_pose"};

    Journal log(dir);
    log.append(log.events,fields({{"scope","rtde_capture"}, {"mode",mode}, {"event","start"},
                                  {"requested_frames",count}, {"requested_hz",cfg.frequency_hz}}));
    RtdeClient peer;
    string error;
    if (!peer.open(cfg,&error) || !peer.start(&error)) throw std::runtime_error(error);
    int tick=0;
    J row;
    auto deadline=mono_now()+cfg.timeout_ms*1000000LL;
    while (tick<count) {
        const auto status=peer.on_readable(mono_now());
        require(!peer.stats().states_overwritten,"RTDE batch overflow during capture");
        for (const auto& state:peer.states()) {
            row=sample(state,tick);
            log.append(log.samples,row);
            if (++tick==count) break;
        }
        if (tick==count) break;
        require(status==RtdeStatus::Ok,string("RTDE capture ended early: ")+to_string(status));
        if (!peer.states().empty()) deadline=mono_now()+cfg.timeout_ms*1000000LL;
        const int wait_ms=ms_until(deadline);
        require(wait_ms>0 && wait_readable(peer.fd(),wait_ms)>0,"no complete RTDE frame before deadline");
    }
    peer.close();
    J summary=fields({{"scope","rtde_capture"}, {"mode",mode}, {"issued",false}, {"frames",tick},
                      {"timestamp_repeats",Json::UInt64(peer.stats().timestamp_repeats)}});
    J completed=summary;
    completed["event"]="end";
    log.append(log.events,completed);
    log.finish();
    save(dir/"snapshot.json",row);
    return summary;
}
}
