#include "motion.hpp"
#include <numbers>

namespace rb {
Home::Home(const Arm& arm,const Q& target,double tolerance_rad)
    :q(target),tcp(arm.frame(q).tcp),tolerance(tolerance_rad) {
    require(std::isfinite(tolerance)&&tolerance>=0,"invalid Home tolerance");
}

J Home::inspect(const Arm& arm,const Q& measured) const {
    require(measured.allFinite(),"invalid six-joint observation");
    Q err=measured-q;
    const Pose dh=arm.dh(measured);
    const Q e=delta(tcp,dh);
    int worst=0;
    const double largest=err.cwiseAbs().maxCoeff(&worst);
    return fields({{"actual_q_rad",array(measured)},{"home_q_rad",array(q)},
        {"error_rad",array(err)},{"max_joint_err_rad",largest},{"worst_joint",worst+1},
        {"tolerance_rad",tolerance},{"inside_joint_tolerance",largest<=tolerance},
        {"dh_tcp_m_rad",array(coordinates(dh))},{"dh_position_err_m",e.head<3>().norm()},
        {"dh_orientation_err_rad",e.tail<3>().norm()}});
}

Q jointAt(const Q& start,const Q& target,double u) {
    require(start.allFinite()&&target.allFinite()&&std::isfinite(u),"invalid trajectory");
    return start+smooth(u)*(target-start);
}

Pose eightAt(const Pose& center,double u,double xAmp_m,double yAmp_m) {
    require(center.matrix().allFinite()&&std::isfinite(xAmp_m)&&std::isfinite(yAmp_m)
            &&std::isfinite(u)&&u>=0&&u<=1,"invalid figure eight");
    const double phase=2.*std::numbers::pi*u;
    Pose sample=center;
    sample.translation().x()+=xAmp_m*std::sin(phase);
    sample.translation().y()+=yAmp_m*std::sin(2.*phase);
    return sample;
}
}
