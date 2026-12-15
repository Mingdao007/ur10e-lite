#include "motion.hpp"
#include <fcl/narrowphase/collision.h>
#include <fcl/geometry/bvh/BVH_model.h>
#include <bit>
#include <fstream>
#include <limits>
#include <numbers>

namespace rb {
using Mesh=fcl::BVHModel<fcl::OBBRSSd>;
struct SelfCheck::Links {
    std::array<Mesh,7> links;
    explicit Links(const fs::path& dir) {
        static_assert(std::endian::native==std::endian::little && sizeof(float)==4);
        const char* names[]{"base","shoulder","upperarm","forearm","wrist1","wrist2","wrist3"};
        const V offsets[]{V::Zero(),V::Zero(),V(0,0,.1762),V(0,0,.0393),
                          V(0,0,-.135),V(0,0,-.12),V(0,-.0005,-.1168)};
        const double quarter=std::numbers::pi/2;
        const Mat x=Eigen::AngleAxisd(quarter,V::UnitX()).toRotationMatrix();
        const Mat z=Eigen::AngleAxisd(-quarter,V::UnitZ()).toRotationMatrix();
        const Mat rotations[]{Mat::Identity(),z*z,z*x,z*x,x,Mat::Identity(),x};
        for(size_t i=0;i<links.size();++i) {
            const auto path=(dir/(string(names[i])+".stl")).string();
            const V& offset=offsets[i];
            const Mat& R=rotations[i];
            std::ifstream f(path,std::ios::binary);
            uint32_t n=0;
            require(f.seekg(80).read(reinterpret_cast<char*>(&n),4)&&n&&
                    n<=std::numeric_limits<int>::max()/3 && fs::file_size(path)==84ULL+50ULL*n,"invalid binary STL "+path);
            auto& mesh=links[i];
            require(mesh.beginModel(n,3*n)==0,"BVH begin");
            for(uint32_t k=0;k<n;++k) {
                float v[12];
                require(bool(f.read(reinterpret_cast<char*>(v),sizeof v).ignore(2)),"short STL "+path);
                V t[3];
                for(int j=0;j<3;++j) {
                    t[j]=R*Eigen::Map<Eigen::Vector3f>(v+3+3*j).cast<double>()+offset;
                    require(t[j].allFinite(),"invalid vertex "+path);
                }
                require(mesh.addTriangle(t[0],t[1],t[2])==0,"BVH triangle");
            }
            require(mesh.endModel()==0,"BVH end");
        }
    }
};

SelfCheck::SelfCheck(const fs::path& dir):links_(std::make_shared<Links>(dir)) {}

string SelfCheck::operator()(const Frame& frame) const {
    const auto& model=*links_;
    std::array<Pose,7> pose;
    pose[0]=Pose::Identity();
    for(int i=1;i<7;++i) {
        pose[i]=Pose::Identity();
        pose[i].linear()=frame.orientation[i-1];
        pose[i].translation()=frame.origin[i-1];
    }
    for(int i=0;i<7;++i) for(int j=i+2;j<7;++j) {
        fcl::CollisionResultd hit;
        fcl::collide(&model.links[i],pose[i],&model.links[j],pose[j],fcl::CollisionRequestd{},hit);
        if(hit.isCollision()) return std::to_string(i)+"-"+std::to_string(j);
    }
    return {};
}
}
