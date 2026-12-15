#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <json/json.h>
#include <filesystem>
#include <algorithm>
#include <cmath>
#include <utility>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <vector>

namespace rb {
namespace fs = std::filesystem;
using J = Json::Value;
using V = Eigen::Vector3d;
using Q = Eigen::Matrix<double,6,1>;
using Mat = Eigen::Matrix3d;
using Jacobian = Eigen::Matrix<double,6,6>;
using Linear = Eigen::Matrix<double,3,6>;
using Pose = Eigen::Isometry3d;
using std::string;

void require(bool ok, const string& message);
J fields(std::initializer_list<std::pair<string,J>> items);
double number(const J& v);
template<int N> Eigen::Matrix<double,N,1> vec(const J& a) {
    require(a.isArray() && a.size()==N,"expected "+std::to_string(N)+" scalars");
    Eigen::Matrix<double,N,1> v;
    for (int i=0;i<N;++i) v[i]=number(a[i]);
    return v;
}
template<class T> J array(const Eigen::MatrixBase<T>& x) {
    J v(Json::arrayValue);
    for (int i=0;i<x.size();++i) v.append(x(i));
    return v;
}
inline double peak(const Q& v){return v.cwiseAbs().maxCoeff();}
inline V rotationVector(const Mat& r) {
    Eigen::AngleAxisd a(r);
    return a.angle()*a.axis();
}
inline Mat rotation(const V& w) {
    if(w.squaredNorm()==0.) return Mat::Identity();
    return Eigen::AngleAxisd(w.norm(),w.normalized()).toRotationMatrix();
}
inline Pose pose(const Q& p) {
    Pose T=Pose::Identity();
    T.linear()=rotation(p.tail<3>());
    T.translation()=p.head<3>();
    return T;
}
inline Q coordinates(const Pose& p) {
    Q v;
    v<<p.translation(),rotationVector(p.linear());
    return v;
}
inline double smooth(double s) {
    s=std::clamp(s,0.,1.);
    return s*s*s*(10.+s*(-15.+6.*s));
}
}
