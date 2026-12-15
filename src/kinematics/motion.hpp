#pragma once
#include "motion_types.hpp"
#include <array>
#include <memory>

namespace rb {
struct Frame {
    Pose tcp;
    Jacobian jac;
    std::array<V,6> origin;
    std::array<Mat,6> orientation;
    Linear pointJac(const V& point,int last=5) const;
};

class Arm {
    std::array<Pose,6> fixed_;
    Pose tool_,base_,tip_;
    struct Dh { double d,a,alpha,theta; };
    std::array<Dh,6> dh_{};
    void deriveDh();
public:
    explicit Arm(const Q& offset=Q::Zero());
    Arm(const string& yaml,const Q& offset);
    Frame frame(const Q& q) const;
    Pose dh(const Q& actual) const;
    bool outsideReach(const Pose& goal) const;
    Q inverse(const Pose& target,Q seed) const;
};
Q delta(const Pose& goal,const Pose& actual);

class SelfCheck {
    struct Links;
    std::shared_ptr<const Links> links_;
public:
    explicit SelfCheck(const fs::path& directory);
    string operator()(const Frame& frame) const;
};

struct Home {
    Q q;
    Pose tcp;
    double tolerance;
    Home(const Arm& arm,const Q& target,double tolerance_rad);
    J inspect(const Arm& arm,const Q& measured) const;
};

Q jointAt(const Q& start,const Q& target,double u);
Pose eightAt(const Pose& center,double u,double xAmp_m,double yAmp_m);
}
