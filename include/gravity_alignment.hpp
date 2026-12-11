#pragma once

#include <Eigen/Geometry>

namespace uwfl2
{

// Gravity determines Up but supplies no North reference.
inline Eigen::Quaterniond level_from_up(const Eigen::Vector3d &up)
{
    return Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitZ());
}

}  // namespace uwfl2
