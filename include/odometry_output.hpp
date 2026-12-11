#pragma once

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "odometry_covariance.hpp"

namespace uwfl2
{

template <typename State, typename Covariance>
nav_msgs::msg::Odometry make_odometry(
    const State &state, const Covariance &covariance,
    const builtin_interfaces::msg::Time &stamp,
    const geometry_msgs::msg::Quaternion &orientation)
{
    nav_msgs::msg::Odometry output;
    output.header.frame_id = "camera_init";
    output.child_frame_id = "body";
    output.header.stamp = stamp;
    output.pose.pose.position.x = state.pos.x();
    output.pose.pose.position.y = state.pos.y();
    output.pose.pose.position.z = state.pos.z();
    output.pose.pose.orientation = orientation;
    output.pose.covariance = make_ros_pose_covariance(
        covariance, state.rot.toRotationMatrix()).values;
    return output;
}

inline geometry_msgs::msg::TransformStamped make_odometry_transform(
    const nav_msgs::msg::Odometry &odometry)
{
    geometry_msgs::msg::TransformStamped transform;
    transform.header = odometry.header;
    transform.child_frame_id = odometry.child_frame_id;
    transform.transform.translation.x = odometry.pose.pose.position.x;
    transform.transform.translation.y = odometry.pose.pose.position.y;
    transform.transform.translation.z = odometry.pose.pose.position.z;
    transform.transform.rotation = odometry.pose.pose.orientation;
    return transform;
}

inline nav_msgs::msg::Odometry in_world_frame(
    nav_msgs::msg::Odometry odometry,
    const geometry_msgs::msg::TransformStamped &world_from_local)
{
    const auto &t = world_from_local.transform.translation;
    const auto &q = world_from_local.transform.rotation;
    const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    auto &pose = odometry.pose.pose;
    const Eigen::Vector3d position = rotation * Eigen::Vector3d(
        pose.position.x, pose.position.y, pose.position.z) +
        Eigen::Vector3d(t.x, t.y, t.z);
    const auto &r = pose.orientation;
    const Eigen::Quaterniond orientation =
        (rotation * Eigen::Quaterniond(r.w, r.x, r.y, r.z)).normalized();
    pose.position.x = position.x();
    pose.position.y = position.y();
    pose.position.z = position.z();
    pose.orientation.x = orientation.x();
    pose.orientation.y = orientation.y();
    pose.orientation.z = orientation.z();
    pose.orientation.w = orientation.w();
    odometry.header.frame_id = world_from_local.header.frame_id;

    using PoseCovariance = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
    PoseCovariance axes = PoseCovariance::Zero();
    axes.topLeftCorner<3, 3>() = rotation.toRotationMatrix();
    axes.bottomRightCorner<3, 3>() = axes.topLeftCorner<3, 3>();
    Eigen::Map<PoseCovariance> covariance(odometry.pose.covariance.data());
    covariance = (axes * covariance * axes.transpose()).eval();
    return odometry;
}

}  // namespace uwfl2
