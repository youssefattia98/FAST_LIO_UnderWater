#pragma once

#include <deque>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace uwfl2
{

// Estimate body-frame accelerometer bias from gyro rotation and independent
// DVL velocity increments. Each short fit has its own unknown gravity vector.
class AccelerometerBiasObserver
{
public:
    void add_imu(double time, const Eigen::Vector3d &gyro,
                 const Eigen::Vector3d &acceleration);
    void add_velocity(double time, const Eigen::Vector3d &body_velocity);
    void trim_imu(double time);
    const Eigen::Vector3d &bias() const { return bias_; }

private:
    struct Integral
    {
        double time = 0.0;
        Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
        Eigen::Matrix3d rotation_integral = Eigen::Matrix3d::Zero();
        Eigen::Vector3d force_integral = Eigen::Vector3d::Zero();
    };

    struct Velocity
    {
        Integral integral;
        Eigen::Vector3d value;
    };

    struct Equation
    {
        Eigen::Matrix3d rotation;
        Eigen::Vector3d specific_force;
    };

    void finish_window();
    std::optional<Integral> at(double time) const;

    std::deque<Integral> imu_;
    std::optional<Velocity> previous_velocity_;
    double window_start_ = 0.0;
    std::vector<Equation> window_;
    Eigen::Vector3d previous_gyro_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d previous_force_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d information_ = Eigen::Matrix3d::Zero();
    Eigen::Vector3d rhs_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d bias_ = Eigen::Vector3d::Zero();
};

} // namespace uwfl2
