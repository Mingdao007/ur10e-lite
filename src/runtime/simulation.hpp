#pragma once
#include "controller.hpp"
#include "journal.hpp"
#include <limits>

namespace rb {
struct Scenario {
    int steps, count;
    double dt, servo;
    Q start, target;
    double x=0, y=0;
    bool eight;

    explicit Scenario(const J& input) {
        const auto& path=input["path"];
        require(path=="joints" || path=="eight","expected path joints or eight");
        eight=path=="eight";
        start=vec<6>(input["start_q_rad"]);
        target=start;
        if(eight) {
            x=number(input["x_amplitude_m"]);
            y=number(input["y_amplitude_m"]);
        } else target=vec<6>(input["target_q_rad"]);
        dt=number(input["dt_s"]);
        servo=number(input["servo_s"]);
        require(dt>0 && servo>0,"dt_s and servo_s must be positive");
        require(input["steps"].isInt() && input["settle_steps"].isInt(),"expected integer step counts");
        steps=input["steps"].asInt();
        const int settle=input["settle_steps"].asInt();
        require(steps>0 && settle>=0 && steps<std::numeric_limits<int>::max()-settle,"invalid step counts");
        count=steps+settle;
        require(dt*count<9e9,"time cannot be represented in nanoseconds");
    }

    Q reference(const Arm& arm,int tick,const Q& seed) const {
        const double u=std::min(1.,double(tick+1)/steps);
        if(!eight) return jointAt(start,target,u);
        return arm.inverse(eightAt(arm.frame(start).tcp,smooth(u),x,y),seed);
    }
};

class ServoModel {
    double dt_, gain_;
    Observation plant_;
public:
    explicit ServoModel(const Scenario& p)
        :dt_(p.dt),gain_(-std::expm1(-p.dt/p.servo)),plant_{0,0.,p.start,Q::Zero()} {}
    const Observation& observe() const { return plant_; }
    void advance(const Q& request) {
        require(request.allFinite(),"nonfinite model request");
        plant_.qd=(gain_/dt_)*(request-plant_.q);
        plant_.q+=plant_.qd*dt_;
        plant_.t=++plant_.tick*dt_;
    }
};
}
