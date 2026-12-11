#include "accelerometer_bias_observer.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

#include <Eigen/Eigenvalues>

namespace uwfl2
{
namespace
{

constexpr double kMaximumImuGap = 0.1;
constexpr double kVelocityInterval = 1.0;
constexpr double kFitWindow = 20.0;
constexpr double kForceResidualScale = 0.05;

} // namespace

void AccelerometerBiasObserver::add_imu(
    double time, const Eigen::Vector3d &gyro, const Eigen::Vector3d &acceleration)
{
    if (!imu_.empty() && time <= imu_.back().time)
        return;

    Integral current;
    current.time = time;
    if (!imu_.empty())
    {
        const auto &last = imu_.back();
        const double dt = time - last.time;
        if (dt <= kMaximumImuGap)
        {
            const Eigen::Vector3d step = (previous_gyro_ + gyro) * (0.5 * dt);
            const double angle = step.norm();
            current.rotation = last.rotation;
            if (angle > 0.0)
                current.rotation = (last.rotation * Eigen::AngleAxisd(angle, step / angle)).normalized();
            const Eigen::Matrix3d last_rotation = last.rotation.toRotationMatrix();
            const Eigen::Matrix3d rotation = current.rotation.toRotationMatrix();
            current.rotation_integral = last.rotation_integral +
                (last_rotation + rotation) * (0.5 * dt);
            current.force_integral = last.force_integral +
                (last_rotation * previous_force_ + rotation * acceleration) * (0.5 * dt);
        }
        else
        {
            // A discontinuity invalidates velocity increments across the gap.
            imu_.clear();
            window_.clear();
            previous_velocity_.reset();
        }
    }
    imu_.push_back(current);
    previous_gyro_ = gyro;
    previous_force_ = acceleration;
}

void AccelerometerBiasObserver::trim_imu(double time)
{
    while (imu_.size() > 2 && imu_[1].time < time)
        imu_.pop_front();
}

std::optional<AccelerometerBiasObserver::Integral>
AccelerometerBiasObserver::at(double time) const
{
    if (imu_.empty() || time < imu_.front().time || time > imu_.back().time)
        return std::nullopt;
    const auto right = std::lower_bound(imu_.begin(), imu_.end(), time,
        [](const Integral &sample, double stamp) { return sample.time < stamp; });
    if (right->time == time)
        return *right;
    const auto &left = *std::prev(right);
    const double weight = (time - left.time) / (right->time - left.time);
    Integral out;
    out.time = time;
    out.rotation = left.rotation.slerp(weight, right->rotation);
    out.rotation_integral = (1.0 - weight) * left.rotation_integral +
        weight * right->rotation_integral;
    out.force_integral = (1.0 - weight) * left.force_integral +
        weight * right->force_integral;
    return out;
}

void AccelerometerBiasObserver::add_velocity(
    double time, const Eigen::Vector3d &body_velocity)
{
    const auto integral = at(time);
    if (!integral || !body_velocity.allFinite())
        return;

    Velocity current{*integral, integral->rotation * body_velocity};
    if (!previous_velocity_)
    {
        previous_velocity_ = current;
        window_start_ = time;
        return;
    }

    const Velocity &previous = *previous_velocity_;
    const double duration = time - previous.integral.time;
    if (duration < kVelocityInterval)
        return;
    if (duration <= 2.0 * kVelocityInterval)
    {
        // R rotates from the instantaneous body into the gyro integration
        // frame. Integrating R*f - dv/dt over the same interval gives
        // g_up + mean(R)*b, where g_up is constant over the fit window.
        window_.push_back({
            (integral->rotation_integral - previous.integral.rotation_integral) / duration,
            (integral->force_integral - previous.integral.force_integral -
             (current.value - previous.value)) / duration});
    }
    previous_velocity_ = current;
    if (time - window_start_ >= kFitWindow)
    {
        finish_window();
        window_.clear();
        window_start_ = time;
    }
}

void AccelerometerBiasObserver::finish_window()
{
    if (window_.size() < 6)
        return;

    // Fit the common gravity term and then eliminate it by weighted centering.
    // Using residual weights limits the effect of velocity outliers.
    Eigen::Matrix3d mean_rotation = Eigen::Matrix3d::Zero();
    Eigen::Vector3d mean_force = Eigen::Vector3d::Zero();
    for (const auto &sample : window_)
    {
        mean_rotation += sample.rotation;
        mean_force += sample.specific_force;
    }
    mean_rotation /= static_cast<double>(window_.size());
    mean_force /= static_cast<double>(window_.size());

    Eigen::Matrix3d rotation_sum = Eigen::Matrix3d::Zero();
    Eigen::Vector3d force_sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d gram = Eigen::Matrix3d::Zero();
    Eigen::Vector3d cross = Eigen::Vector3d::Zero();
    double weight_sum = 0.0;
    for (const auto &sample : window_)
    {
        const Eigen::Vector3d residual = sample.specific_force - mean_force -
            (sample.rotation - mean_rotation) * bias_;
        const double weight = kForceResidualScale /
            std::max(kForceResidualScale, residual.norm());
        rotation_sum += weight * sample.rotation;
        force_sum += weight * sample.specific_force;
        gram += weight * sample.rotation.transpose() * sample.rotation;
        cross += weight * sample.rotation.transpose() * sample.specific_force;
        weight_sum += weight;
    }
    information_ += gram - rotation_sum.transpose() * rotation_sum / weight_sum;
    rhs_ += cross - rotation_sum.transpose() * force_sum / weight_sum;

    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> spectrum(information_);
    if (spectrum.info() != Eigen::Success)
        return;

    // Relative turns identify the bias perpendicular to the turn axis.
    // Require measurable excitation in both directions and leave weak
    // directions uncorrected, including vertical bias in planar motion.
    const Eigen::Vector3d eigenvalues = spectrum.eigenvalues();
    if (eigenvalues.y() < 0.5)
        return;
    Eigen::Vector3d estimate = Eigen::Vector3d::Zero();
    for (int axis = 0; axis < 3; ++axis)
    {
        if (eigenvalues[axis] >= std::max(0.5, 0.15 * eigenvalues.z()))
        {
            const Eigen::Vector3d direction = spectrum.eigenvectors().col(axis);
            estimate += direction * (direction.dot(rhs_) / eigenvalues[axis]);
        }
    }
    if (estimate.allFinite())
        bias_ = estimate;
}

} // namespace uwfl2
