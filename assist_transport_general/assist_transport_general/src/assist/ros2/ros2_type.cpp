#include <std_msgs/msg/float64_multi_array.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

#include <assist/core/type/Vec.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/ros2/Ros2Transport.h>
#include <assist/ros2/Ros2Factory.h>
#include <assist/ros2/Ros2ParameterConversion.h>

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

namespace assist::ros2::transport {
namespace {

static void fromPoint(Vec3d & target, const geometry_msgs::msg::Point & source)
{
    target[0] = source.x;
    target[1] = source.y;
    target[2] = source.z;
}

static void toPoint(const Vec3d & source, geometry_msgs::msg::Point & target)
{
    target.set__x(source[0]).set__y(source[1]).set__z(source[2]);
}

static void fromPosePosition(Vec3d & target, const geometry_msgs::msg::Pose & source)
{
    target[0] = source.position.x;
    target[1] = source.position.y;
    target[2] = source.position.z;
}

static void toPosePosition(const Vec3d & source, geometry_msgs::msg::Pose & target)
{
    target.position.set__x(source[0]).set__y(source[1]).set__z(source[2]);
}

static void fromPose(Rigid3dTypes & target, const geometry_msgs::msg::Pose & source)
{
    target.getCenter() = Vector3(source.position.x, source.position.y, source.position.z);
    target.getOrientation() = Quat(
        source.orientation.x,
        source.orientation.y,
        source.orientation.z,
        source.orientation.w);
}

static void toPose(const Rigid3dTypes & source, geometry_msgs::msg::Pose & target)
{
    target.position
        .set__x(source.getCenter().x())
        .set__y(source.getCenter().y())
        .set__z(source.getCenter().z());
    target.orientation
        .set__x(source.getOrientation().at(0))
        .set__y(source.getOrientation().at(1))
        .set__z(source.getOrientation().at(2))
        .set__w(source.getOrientation().at(3));
}

static void fromPoseStamped(Rigid3dTypes & target, const geometry_msgs::msg::PoseStamped & source)
{
    fromPose(target, source.pose);
}

static void toPoseStamped(const Rigid3dTypes & source, geometry_msgs::msg::PoseStamped & target)
{
    toPose(source, target.pose);
}

static void fromJointState(Vec<6, double> & target, const sensor_msgs::msg::JointState & source)
{
    target.clear();
    const std::size_t count = std::min<std::size_t>(6, source.position.size());
    for (std::size_t i = 0; i < count; ++i) {
        target[i] = source.position[i];
    }
}

static void toJointState(const Vec<6, double> & source, sensor_msgs::msg::JointState & target)
{
    target.position.resize(6);
    for (std::size_t i = 0; i < 6; ++i) {
        target.position[i] = source[i];
    }
}

static void fromJointStateVector(std::vector<double> & target, const sensor_msgs::msg::JointState & source)
{
    target.assign(source.position.begin(), source.position.end());
}

static void toJointStateVector(const std::vector<double> & source, sensor_msgs::msg::JointState & target)
{
    target.position.assign(source.begin(), source.end());
}

static void fromFloat64Array(Vec<6, double> & target, const std_msgs::msg::Float64MultiArray & source)
{
    target.clear();
    const std::size_t count = std::min<std::size_t>(6, source.data.size());
    for (std::size_t i = 0; i < count; ++i) {
        target[i] = source.data[i];
    }
}

static void toFloat64Array(const Vec<6, double> & source, std_msgs::msg::Float64MultiArray & target)
{
    target.data.resize(6);
    for (std::size_t i = 0; i < 6; ++i) {
        target.data[i] = source[i];
    }
}

static void fromJointTrajectory(Vec<6, double> & target, const trajectory_msgs::msg::JointTrajectory & source)
{
    target.clear();
    if (source.points.empty()) {
        return;
    }

    const auto & positions = source.points.front().positions;
    const std::size_t count = std::min<std::size_t>(6, positions.size());
    for (std::size_t i = 0; i < count; ++i) {
        target[i] = positions[i];
    }
}

static void toJointTrajectory(const Vec<6, double> & source, trajectory_msgs::msg::JointTrajectory & target)
{
    target.points.resize(1);
    auto & positions = target.points.front().positions;
    positions.resize(6);
    for (std::size_t i = 0; i < 6; ++i) {
        positions[i] = source[i];
    }
}

static bool toVec3Parameter(const Vec3d & source, rclcpp::ParameterValue & target, std::string &)
{
    target = rclcpp::ParameterValue(std::vector<double>{source[0], source[1], source[2]});
    return true;
}

static bool fromVec3Parameter(const rclcpp::ParameterValue & source, Vec3d & target, std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY>();
        if (values.size() != 3) {
            error = "Assist Vec3d ROS2 parameter requires exactly 3 doubles";
            return false;
        }
        for (std::size_t i = 0; i < 3; ++i) target[i] = values[i];
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

static bool toVec6Parameter(const Vec<6, double> & source, rclcpp::ParameterValue & target, std::string &)
{
    std::vector<double> values(6);
    for (std::size_t i = 0; i < 6; ++i) values[i] = source[i];
    target = rclcpp::ParameterValue(values);
    return true;
}

static bool fromVec6Parameter(const rclcpp::ParameterValue & source, Vec<6, double> & target, std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY>();
        if (values.size() != 6) {
            error = "Assist Vec6d ROS2 parameter requires exactly 6 doubles";
            return false;
        }
        for (std::size_t i = 0; i < 6; ++i) target[i] = values[i];
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

static bool toRigidParameter(const Rigid3dTypes & source, rclcpp::ParameterValue & target, std::string &)
{
    target = rclcpp::ParameterValue(std::vector<double>{
        source.getCenter().x(), source.getCenter().y(), source.getCenter().z(),
        source.getOrientation().at(0), source.getOrientation().at(1),
        source.getOrientation().at(2), source.getOrientation().at(3)});
    return true;
}

static bool fromRigidParameter(const rclcpp::ParameterValue & source, Rigid3dTypes & target, std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY>();
        if (values.size() != 7) {
            error = "Assist Rigid3dTypes ROS2 parameter requires 7 doubles (xyz + quaternion xyzw)";
            return false;
        }
        target.getCenter() = Vector3(values[0], values[1], values[2]);
        target.getOrientation() = Quat(values[3], values[4], values[5], values[6]);
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

} // namespace

int regClassGeometryTypesRos2 = FactoryRos2::RegisterClass()
    .add_publisher<Vec3d, geometry_msgs::msg::Point>(&toPoint)
    .add_suscriber<Vec3d, geometry_msgs::msg::Point>(&fromPoint)
    .add_publisher<Vec3d, geometry_msgs::msg::Pose>(&toPosePosition)
    .add_suscriber<Vec3d, geometry_msgs::msg::Pose>(&fromPosePosition)
    .add_publisher<Rigid3dTypes, geometry_msgs::msg::Pose>(&toPose)
    .add_suscriber<Rigid3dTypes, geometry_msgs::msg::Pose>(&fromPose)
    .add_publisher<Rigid3dTypes, geometry_msgs::msg::PoseStamped>(&toPoseStamped)
    .add_suscriber<Rigid3dTypes, geometry_msgs::msg::PoseStamped>(&fromPoseStamped);

int regClassJointTypesRos2 = FactoryRos2::RegisterClass()
    .add_publisher<Vec<6, double>, sensor_msgs::msg::JointState>(&toJointState)
    .add_suscriber<Vec<6, double>, sensor_msgs::msg::JointState>(&fromJointState)
    .add_publisher<std::vector<double>, sensor_msgs::msg::JointState>(&toJointStateVector)
    .add_suscriber<std::vector<double>, sensor_msgs::msg::JointState>(&fromJointStateVector)
    .add_publisher<Vec<6, double>, std_msgs::msg::Float64MultiArray>(&toFloat64Array)
    .add_suscriber<Vec<6, double>, std_msgs::msg::Float64MultiArray>(&fromFloat64Array)
    .add_publisher<Vec<6, double>, trajectory_msgs::msg::JointTrajectory>(&toJointTrajectory)
    .add_suscriber<Vec<6, double>, trajectory_msgs::msg::JointTrajectory>(&fromJointTrajectory);

int regClassAssistTypeParameters = []() {
    auto & registry = Ros2ParameterConversions::instance();
    registry.registerConversion<Vec3d>(&toVec3Parameter, &fromVec3Parameter);
    registry.registerConversion<Vec<6, double>>(&toVec6Parameter, &fromVec6Parameter);
    registry.registerConversion<Rigid3dTypes>(&toRigidParameter, &fromRigidParameter);
    return 0;
}();

} // namespace assist::ros2::transport
