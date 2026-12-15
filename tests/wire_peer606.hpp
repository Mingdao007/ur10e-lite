#pragma once
#include <algorithm>
#include <cmath>
#include "core/types.hpp"
#include "wire/packet606.hpp"

namespace wire_test {
using Q=tase::Vec6;
struct Receiver {
    Q target;
    explicit Receiver(const Q& initial) : target(initial) {}

    void idle(double elapsed, tase::RobotState& r) {
        age_ += elapsed;
        if (!stopped_ && age_ >= fresh) stop(r,43);
    }

    void consume(const tase::wire::TpInbox& m, double dt, double input47, tase::RobotState& r) {
        using namespace tase::wire;
        if (stopped_) return;
        if (last_ < 0) {
            r.out_int = {0,0,kReadyHomeNext,0,0,0,0,0,606006,31,kHostPreparationTpCapability};
            r.out_int35 = {};
            r.out_double24 = 0;
            if (!std::isfinite(input47) || input47<=0) return stop(r,61);
            fresh=input47;
        } else {
            idle(dt,r);
            if (stopped_) return;
        }
        const double seq = m[packet_sequence];
        const bool ready = r.tp_state()==kReadyHomeNext;
        if (m[stop_request] > .5 || m[command_mode]==int(CommandMode::Stop)) {
            if (ready) {
                r.out_int[0]=int(m[session_epoch]);
                r.out_int[5]=int(m[session_sequence]);
            }
            r.out_double24=seq;
            return stop(r,4);
        }
        if (seq <= std::max(0.,last_)) return;
        if (m[layout_tag]!=kLayoutTag || m[cmd_valid]!=1 || m[session_epoch]<=0 ||
            (last_>=0 && m[session_epoch]!=epoch_)) return stop(r,61);
        if (ready && m[command_mode]==int(CommandMode::Hold)) {
            if (m[session_command]!=int(SessionCommand::Hold) || m[session_sequence]!=0)
                return stop(r,61);
            epoch_=int(m[session_epoch]);
        } else {
            if (last_<0 || m[command_mode]!=int(CommandMode::Baseline) ||
                m[attempt_kind]!=int(AttemptKind::BatchA) || m[attempt_ordinal]!=1 ||
                m[candidate_token]<=0) return stop(r,61);
            if (ready) {
                if (m[session_command]!=int(SessionCommand::Arm) ||
                    m[session_sequence]<=r.tp_consumed_session_seq()) return stop(r,61);
                r.out_int[0]=epoch_;
                r.out_int[1]=int(m[attempt_ordinal]);
                r.out_int[2]=kBaseline;
                r.out_int[3]=int(m[candidate_token]);
                r.out_int[5]=int(m[session_sequence]);
                r.out_int[6]=int(m[attempt_kind]);
            } else if (m[session_command]!=int(SessionCommand::Hold) ||
                       m[session_sequence]!=r.tp_consumed_session_seq() ||
                       m[candidate_token]!=r.tp_token()) return stop(r,61);
            if (!(m[heartbeat]>0 && m[heartbeat]<=1)) return stop(r,41);
            if (dt<=0 || dt>=fresh) return stop(r,46);
            r.out_int35[3]=int(seq);
            target += dt*m[heartbeat]*Eigen::Map<const Q>(m.data()+kQdot);
        }
        last_=r.out_double24=seq;
        age_=0.;
    }

private:
    double age_=0.,last_=-1.,fresh=0.;
    int epoch_=0;
    bool stopped_=false;
    void stop(tase::RobotState& r,int reason) {
        stopped_=true;
        r.out_int[2]=tase::wire::kStopped;
        r.out_int[4]=reason;
    }
};
}
