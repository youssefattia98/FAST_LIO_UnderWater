#pragma once

#include <cmath>
#include <Eigen/Geometry>
#include <stdexcept>
#include <vector>

namespace uwfl2
{

inline constexpr double kSensorMissingAfterPeriods = 2.0;

// Deliberately broad physical bounds. They distinguish ROS SI sensor values
// from the legacy milli-g, milliradian/s, and milligauss numbers without
// imposing a motion or local-field model on the estimator.
inline bool imu_sample_uses_si_units(const Eigen::Vector3d &acceleration_m_s2,
                                     const Eigen::Vector3d &angular_velocity_rad_s)
{
    if (!acceleration_m_s2.allFinite() || !angular_velocity_rad_s.allFinite())
        return false;
    const double acceleration_norm = acceleration_m_s2.norm();
    const double angular_velocity_norm = angular_velocity_rad_s.norm();
    return acceleration_norm >= 0.1 && acceleration_norm <= 100.0 &&
           angular_velocity_norm <= 50.0;
}

inline bool magnetic_field_uses_tesla(const Eigen::Vector3d &magnetic_field_t)
{
    if (!magnetic_field_t.allFinite())
        return false;
    const double norm = magnetic_field_t.norm();
    return norm >= 1.0e-9 && norm <= 1.0e-2;
}

// Apply calibration in sensor coordinates before rotating the free magnetic
// field vector into the FAST-LIO body frame.
inline Eigen::Vector3d calibrate_magnetic_field(
    const Eigen::Vector3d &raw,
    const Eigen::Vector3d &hard_iron_offset,
    const Eigen::Matrix3d &soft_iron_matrix,
    const Eigen::Matrix3d &sensor_to_body)
{
    return sensor_to_body * soft_iron_matrix * (raw - hard_iron_offset);
}

inline Eigen::Matrix3d calibrated_magnetic_covariance(
    double raw_isotropic_variance,
    const Eigen::Matrix3d &soft_iron_matrix,
    const Eigen::Matrix3d &sensor_to_body)
{
    const Eigen::Matrix3d calibration = sensor_to_body * soft_iron_matrix;
    return raw_isotropic_variance * calibration * calibration.transpose();
}

// Sensor-to-body rotation: Rz(yaw) * Ry(pitch) * Rx(roll), FLU axes.
inline Eigen::Matrix3d rotation_from_rpy_degrees(const std::vector<double> &rpy)
{
    if (rpy.size() != 3 || !std::isfinite(rpy[0]) ||
        !std::isfinite(rpy[1]) || !std::isfinite(rpy[2]))
        throw std::invalid_argument("rotation must contain three finite RPY angles in degrees");
    constexpr double radians_per_degree = 0.017453292519943295;
    return (Eigen::AngleAxisd(rpy[2] * radians_per_degree, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(rpy[1] * radians_per_degree, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(rpy[0] * radians_per_degree, Eigen::Vector3d::UnitX()))
        .toRotationMatrix();
}

inline double timeout_from_frequency(double frequency_hz,
                                     double fallback_frequency_hz)
{
    const double valid_fallback =
        std::isfinite(fallback_frequency_hz) && fallback_frequency_hz > 0.0
            ? fallback_frequency_hz
            : 1.0;
    const double frequency =
        std::isfinite(frequency_hz) && frequency_hz > 0.0
            ? frequency_hz
            : valid_fallback;
    return 1.0 / frequency;
}

// A measurement can be timestamped at acquisition but delivered later (for
// example, the NTNU DVL records reach rosbag 0.9--1.7 s after their header
// stamp). Keep the estimator behind that transport window plus the existing
// missing-sensor allowance; this preserves chronological EKF updates without
// changing the measurement timestamp itself.
inline double reorder_hold_time(double sample_period,
                                double maximum_transport_delay)
{
    const double period = std::isfinite(sample_period)
        ? std::max(0.0, sample_period) : 0.0;
    const double delay = std::isfinite(maximum_transport_delay)
        ? std::max(0.0, maximum_transport_delay) : 0.0;
    return delay + kSensorMissingAfterPeriods * period;
}

}  // namespace uwfl2
