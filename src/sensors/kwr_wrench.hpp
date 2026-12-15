#pragma once

#include "core/types.hpp"
#include <Eigen/Geometry>
#include <stdexcept>

namespace tase::io {

struct KwrCalibration {
  using Wrench = Eigen::Matrix<double, 6, 1>;
  Eigen::Matrix3d tcp_from_sensor = Eigen::Matrix3d::Identity();
  Eigen::Vector3d sensor_to_tcp_m = Eigen::Vector3d::Zero();
  Wrench tare = Wrench::Zero();
  Eigen::Vector3d tare_gravity_tcp = -Eigen::Vector3d::UnitZ();
  double signed_mass_kg = 0.0;
  Eigen::Vector3d signed_first_moment_kg_m = Eigen::Vector3d::Zero();

  Wrench at_tcp(const KwrFrame& frame, const Eigen::Matrix3d& base_from_tcp) const {
    const Eigen::Vector3d dg = kGravity * tcp_from_sensor.transpose()
        * (-base_from_tcp.row(2).transpose() - tare_gravity_tcp);
    Wrench gravity;
    gravity << signed_mass_kg * dg, signed_first_moment_kg_m.cross(dg);
    const Wrench corrected = Eigen::Map<const Wrench>(frame.wrench.data()) - tare - gravity;
    const Eigen::Matrix3d base = base_from_tcp * tcp_from_sensor;
    const Eigen::Vector3d arm = base_from_tcp * sensor_to_tcp_m;
    Wrench tcp;
    tcp.head<3>() = base * corrected.head<3>();
    tcp.tail<3>() = base * corrected.tail<3>() - arm.cross(tcp.head<3>());
    if (!tcp.allFinite()) throw std::domain_error("nonfinite KWR wrench");
    return tcp;
  }
};

}
