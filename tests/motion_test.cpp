#include "motion.hpp"
#include <iostream>
#include <numbers>
#include <limits>
#include <random>

using namespace rb;

int main(int argc, char** argv) try {
    Arm arm;
    const Q q(0.,-1.5,1.5,-1.5,-1.5,0.);
    const Pose center=arm.frame(q).tcp;
    const Home home(arm,q,1e-4);
    const Frame zero=arm.frame(Q::Zero());
    require((zero.tcp.translation()-V(-1.18425,-.29070,.06085)).norm()<1e-10,
            "nominal zero flange");
    require(home.inspect(arm,q)["inside_joint_tolerance"].asBool(),"Home mismatch");
    Q near=q;
    near[3]+=1e-5;
    require(home.inspect(arm,near)["inside_joint_tolerance"].asBool(),"near Home");
    for(int i=0;i<6;++i) {
        Q turn=q;
        turn[i]+=2*std::numbers::pi;
        const auto result=home.inspect(arm,turn);
        require(!result["inside_joint_tolerance"].asBool()&&result["worst_joint"]==i+1,
                "wrapped to wrong joint branch");
    }
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> shift(-.15,.15);
    for(int i=0;i<100;++i) {
        Q guess=q;
        for(auto& x:guess) x+=shift(rng);
        require(peak(delta(arm.dh(guess),arm.frame(guess).tcp))<1e-9,"kinematic disagreement");
    }
    const Arm extended(Q(0.,0.,.1,0.,0.,0.));
    const auto tip=extended.frame(q);
    require((tip.tcp.translation()-center.translation()-.1*center.linear().col(2)).norm()<1e-12,
            "TCP translation in tool frame");
    for(int i=0;i<6;++i) {
        const Q step=1e-6*Q::Unit(i);
        const auto plus=extended.frame(q+step).tcp,minus=extended.frame(q-step).tcp;
        const Q derivative=delta(plus,minus)/2e-6;
        require(peak(derivative-tip.jac.col(i))<1e-8,"TCP Jacobian");
    }
    bool rejected=false;
    try {arm.inverse(Pose(Eigen::Translation3d(0.,0.,10.)),q);}
    catch(const std::runtime_error&) {rejected=true;}
    require(rejected,"impossible IK goal");
    rejected=false;
    try {home.inspect(arm,Q::Constant(std::numeric_limits<double>::quiet_NaN()));}
    catch(const std::runtime_error&) {rejected=true;}
    require(rejected,"missing joint readback");
    Q end=q+Q::Constant(.1);
    require(peak(jointAt(q,end,0)-q)==0 && peak(jointAt(q,end,1)-end)==0,
            "joint interpolation endpoints");
    require(peak(jointAt(q,end,.5)-.5*(q+end))<1e-12,"joint interpolation midpoint");
    Q seed=q;
    for(int k=0;k<=100;++k) {
        const Pose point=eightAt(center,k/100.,.03,.015);
        if(k==0||k==50||k==100) require(peak(delta(point,center))<1e-12,"eight crossing");
        seed=arm.inverse(point,seed);
        require(peak(delta(point,arm.frame(seed).tcp))<1e-10,"figure eight IK");
    }
    require(peak(seed-q)<1e-9,"eight closed");
    Pose remote=center;
    remote.translation().z()+=10.;
    require(arm.outsideReach(remote),"unreachable");
    if(argc==2) {
        SelfCheck check(argv[1]);
        require(check(arm.frame(q)).empty(),"unexpected nominal collision");
        Q folded=q;
        folded[2]=std::numbers::pi;
        require(!check(arm.frame(folded)).empty(),"missed folded arm");
    }
    std::cout<<"motion OK\n";
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
