#include "motion.hpp"
#include <yaml-cpp/yaml.h>
#include <Eigen/Cholesky>
#include <numbers>

namespace rb {
using Eigen::AngleAxisd;

void require(bool ok,const string& message) {
    if(!ok) throw std::runtime_error(message);
}
J fields(std::initializer_list<std::pair<string,J>> items) {
    J o(Json::objectValue);
    for(const auto& [k,v]:items) o[k]=v;
    return o;
}
double number(const J& v) {
    require(v.isNumeric() && std::isfinite(v.asDouble()),"expected a finite number");
    return v.asDouble();
}

Arm::Arm(const Q& offset):tool_(pose(offset)) {
    require(offset.allFinite(),"invalid TCP");
    for(auto& t:fixed_) t.setIdentity();
    const double quarter=std::numbers::pi/2;
    fixed_[0].translation().z()=.1807;
    fixed_[1].rotate(AngleAxisd(quarter,V::UnitX()));
    fixed_[2].translation().x()=-.6127;
    fixed_[3].translation()<<-.57155,0.,.17415;
    fixed_[4].translation().y()=-.11985;
    fixed_[4].rotate(AngleAxisd(quarter,V::UnitX()));
    fixed_[5].translation().y()=.11655;
    fixed_[5].rotate(AngleAxisd(-quarter,V::UnitX()));
    deriveDh();
}

Arm::Arm(const string& yaml,const Q& offset):tool_(pose(offset)) {
    require(offset.allFinite(),"invalid TCP");
    auto kin=YAML::Load(yaml)["kinematics"];
    int j=0;
    for(auto name:{"shoulder","upper_arm","forearm","wrist_1","wrist_2","wrist_3"}) {
        auto k=kin[name];
        auto& T=fixed_[j++];
        T.setIdentity();
        T.translate(V(k["x"].as<double>(),k["y"].as<double>(),k["z"].as<double>()));
        T.rotate(AngleAxisd(k["yaw"].as<double>(),V::UnitZ()));
        T.rotate(AngleAxisd(k["pitch"].as<double>(),V::UnitY()));
        T.rotate(AngleAxisd(k["roll"].as<double>(),V::UnitX()));
        require(T.matrix().allFinite(),"invalid kinematic transform");
    }
    deriveDh();
}
Linear Frame::pointJac(const V& p,int last) const {
    require(last>=0 && last<6,"invalid link index");
    Linear out=Linear::Zero();
    for(int i=0;i<=last;++i) out.col(i)=jac.col(i).tail<3>().cross(p-origin[i]);
    return out;
}
Frame Arm::frame(const Q& q) const {
    require(q.allFinite(),"invalid joint angles");
    Frame f;
    Pose T=Pose::Identity();
    for(int i=0;i<6;++i) {
        T=T*fixed_[i];
        f.origin[i]=T.translation();
        f.jac.col(i).tail<3>()=T.linear().col(2);
        T.rotate(AngleAxisd(q[i],V::UnitZ()));
        f.orientation[i]=T.linear();
    }
    f.tcp=T*tool_;
    f.jac.topRows<3>()=f.pointJac(f.tcp.translation());
    return f;
}
void Arm::deriveDh() {
    Pose zero=base_=fixed_[0], F=base_;
    for(int i=0;i<5;++i) {
        zero=zero*fixed_[i+1];
        V z=F.linear().col(2),zn=zero.linear().col(2),w=zero.translation()-F.translation();
        V cross=z.cross(zn);
        const double sn=cross.norm(),cs=z.dot(zn);
        V x=sn>1e-12 ? cross/sn : (w-z*z.dot(w)).normalized();
        if(x.squaredNorm()==0.) x=F.linear().col(0);
        const double d=sn>1e-12?w.cross(zn).dot(x)/sn:w.dot(z);
        const double a=w.dot(x);
        dh_[i]={d,a,std::atan2(sn,cs),std::atan2(x.dot(F.linear().col(1)),x.dot(F.linear().col(0)))};
        F.translation()+=d*z+a*x;
        F.linear().col(0)=x;
        F.linear().col(1)=zn.cross(x);
        F.linear().col(2)=zn;
    }
    tip_=F.inverse()*zero*tool_;
}
Pose Arm::dh(const Q& actual) const {
    require(actual.allFinite(),"invalid joint angles");
    Pose T=base_;
    for(int i=0;i<6;++i) {
        auto [d,a,alpha,theta]=dh_[i];
        double c=std::cos(actual[i]+theta),s=std::sin(actual[i]+theta);
        double k=std::cos(alpha),r=std::sin(alpha);
        Pose L=Pose::Identity();
        L.linear()<<c,-s*k,s*r,s,c*k,-c*r,0.,r,k;
        L.translation()<<a*c,a*s,d;
        T=T*L;
    }
    return T*tip_;
}
Q delta(const Pose& goal,const Pose& actual) {
    Q e;
    e<<goal.translation()-actual.translation(),rotationVector(goal.linear()*actual.linear().transpose());
    return e;
}
bool Arm::outsideReach(const Pose& goal) const {
    const Pose flange=goal*tool_.inverse();
    const V last=fixed_.back().linear().transpose()*fixed_.back().translation();
    const V wrist=flange.translation()-last.z()*flange.linear().col(2);
    double length=last.head<2>().norm();
    for(unsigned i=1;i+1<fixed_.size();++i) length+=fixed_[i].translation().norm();
    return (wrist-fixed_[0].translation()).norm()>length;
}
Q Arm::inverse(const Pose& target,Q q) const {
    require(target.matrix().allFinite(),"invalid IK target");
    for(int k=0;k<60;++k) {
        Frame f=frame(q);
        Q e=delta(target,f.tcp);
        if(peak(e)<1e-11) return q;
        Jacobian gram=f.jac*f.jac.transpose();
        gram.diagonal().array()+=1e-12;
        Q step=f.jac.transpose()*gram.ldlt().solve(e);
        q+=step/std::max(1.,peak(step)/.15);
    }
    throw std::runtime_error("offline inverse kinematics did not converge, residual "+
                              std::to_string(peak(delta(target,frame(q).tcp))));
}
}
