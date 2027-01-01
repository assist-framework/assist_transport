#include <std_msgs/msg/float64_multi_array.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <assist_transport_general_msgs/srv/pose.hpp>

#include <assist/core/type/Vec.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/robot/trajectory/JointTrajectory.h>
#include <assist/ros2/Ros2Transport.h>
#include <assist/ros2/Ros2Factory.h>
#include <assist/ros2/Ros2ParameterConversion.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>
#include <map>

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

static void toPoseServiceResponse(
    const Rigid3dTypes & source,
    assist_transport_general_msgs::srv::Pose::Response & target)
{
    toPose(source, target.pose);
}

static void fromPoseServiceResponse(
    Rigid3dTypes & target,
    const assist_transport_general_msgs::srv::Pose::Response & source)
{
    fromPose(target, source.pose);
}

static void fromPoseStamped(Rigid3dTypes & target, const geometry_msgs::msg::PoseStamped & source)
{
    fromPose(target, source.pose);
}

static void toPoseStamped(const Rigid3dTypes & source, geometry_msgs::msg::PoseStamped & target)
{
    toPose(source, target.pose);
}

static void toSystemStampedPose(const Rigid3dTypes & source, geometry_msgs::msg::PoseStamped & target)
{
    toPose(source, target.pose);
    target.header.stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
}

// Explicit variants retain the contract of scenes whose joint vector was
// ordered by joint name, without changing ordinary position/velocity bridges.
static void fromNameOrderedJointPositions(std::vector<double> & target, const sensor_msgs::msg::JointState & source)
{
    if (source.name.size() != source.position.size()) return;
    std::map<std::string,double> ordered;
    for (std::size_t i=0;i<source.position.size();++i) ordered[source.name[i]]=source.position[i];
    target.clear();
    for (const auto& entry : ordered) target.push_back(entry.second);
}

static void toNamedJointPositions(const std::vector<double> & source, sensor_msgs::msg::JointState & target)
{
    target.name.resize(source.size());
    target.position = source;
    target.velocity.clear();
    target.effort.clear();
    target.header.stamp = rclcpp::Time();
    for (std::size_t i=0;i<source.size();++i) target.name[i]="joint_a"+std::to_string(i);
}

static void fromWrenchStamped(Vec<6,double> & target, const geometry_msgs::msg::WrenchStamped & source)
{
    target[0]=source.wrench.force.x; target[1]=source.wrench.force.y; target[2]=source.wrench.force.z;
    target[3]=source.wrench.torque.x; target[4]=source.wrench.torque.y; target[5]=source.wrench.torque.z;
}

static void toWrenchStamped(const Vec<6,double> & source, geometry_msgs::msg::WrenchStamped & target)
{
    target.wrench.force.x=source[0]; target.wrench.force.y=source[1]; target.wrench.force.z=source[2];
    target.wrench.torque.x=source[3]; target.wrench.torque.y=source[4]; target.wrench.torque.z=source[5];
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

static void toFullJointTrajectory(const assist::robot::JointTrajectory & source,
                                  trajectory_msgs::msg::JointTrajectory & target)
{
    target.points.clear();
    target.points.reserve(source.points.size());
    for (const auto & point : source.points) {
        auto & converted = target.points.emplace_back();
        converted.positions = point.positions;
        converted.velocities = point.velocities;
        converted.accelerations = point.accelerations;
        converted.effort = point.effort;
        const double seconds = std::floor(point.time_from_start);
        converted.time_from_start.sec = static_cast<std::int32_t>(seconds);
        converted.time_from_start.nanosec = static_cast<std::uint32_t>(
            (point.time_from_start - seconds) * 1.0e9);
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
    .add_publisher<Vec3d, geometry_msgs::msg::Point>(&toPoint, "geometry_msgs/msg/Point")
    .add_suscriber<Vec3d, geometry_msgs::msg::Point>(&fromPoint, "geometry_msgs/msg/Point")
    .add_publisher<Vec3d, geometry_msgs::msg::Pose>(&toPosePosition)
    .add_suscriber<Vec3d, geometry_msgs::msg::Pose>(&fromPosePosition)
    .add_publisher<Rigid3dTypes, geometry_msgs::msg::Pose>(&toPose)
    .add_suscriber<Rigid3dTypes, geometry_msgs::msg::Pose>(&fromPose)
    .add_publisher<Rigid3dTypes, geometry_msgs::msg::Pose>(&toPose, "geometry_msgs/msg/Pose")
    .add_suscriber<Rigid3dTypes, geometry_msgs::msg::Pose>(&fromPose, "geometry_msgs/msg/Pose")
    .add_publisher<Rigid3dTypes, geometry_msgs::msg::PoseStamped>(&toPoseStamped)
    .add_publisher<Rigid3dTypes, geometry_msgs::msg::PoseStamped>(&toSystemStampedPose,"geometry_msgs/msg/PoseStamped:system_time")
    .add_suscriber<Rigid3dTypes, geometry_msgs::msg::PoseStamped>(&fromPoseStamped);

int regClassPoseServiceRos2 = FactoryRos2::RegisterClass()
    .add_service_server<Rigid3dTypes, assist_transport_general_msgs::srv::Pose>(
        &toPoseServiceResponse)
    .add_service_client<Rigid3dTypes, assist_transport_general_msgs::srv::Pose>(
        &fromPoseServiceResponse);

int regClassJointTypesRos2 = FactoryRos2::RegisterClass()
    .add_publisher<Vec<6, double>, sensor_msgs::msg::JointState>(&toJointState)
    .add_suscriber<Vec<6, double>, sensor_msgs::msg::JointState>(&fromJointState)
    .add_publisher<std::vector<double>, sensor_msgs::msg::JointState>(&toJointStateVector)
    .add_suscriber<std::vector<double>, sensor_msgs::msg::JointState>(&fromJointStateVector)
    .add_publisher<std::vector<double>, sensor_msgs::msg::JointState>(&toNamedJointPositions,"sensor_msgs/msg/JointState:name_ordered_positions")
    .add_suscriber<std::vector<double>, sensor_msgs::msg::JointState>(&fromNameOrderedJointPositions,"sensor_msgs/msg/JointState:name_ordered_positions")
    .add_publisher<Vec<6, double>, std_msgs::msg::Float64MultiArray>(&toFloat64Array)
    .add_suscriber<Vec<6, double>, std_msgs::msg::Float64MultiArray>(&fromFloat64Array)
    .add_publisher<Vec<6, double>, trajectory_msgs::msg::JointTrajectory>(&toJointTrajectory)
    .add_suscriber<Vec<6, double>, trajectory_msgs::msg::JointTrajectory>(&fromJointTrajectory)
    .add_publisher<assist::robot::JointTrajectory, trajectory_msgs::msg::JointTrajectory>(
        &toFullJointTrajectory, "trajectory_msgs/msg/JointTrajectory");

int regClassWrenchTypesRos2 = FactoryRos2::RegisterClass()
    .add_publisher<Vec<6,double>,geometry_msgs::msg::WrenchStamped>(&toWrenchStamped,"geometry_msgs::msg::WrenchStamped_<std::allocator<void>>")
    .add_suscriber<Vec<6,double>,geometry_msgs::msg::WrenchStamped>(&fromWrenchStamped,"geometry_msgs::msg::WrenchStamped_<std::allocator<void>>");

int regClassAssistTypeParameters = []() {
    auto & registry = Ros2ParameterConversions::instance();
    registry.registerConversion<Vec3d>(&toVec3Parameter, &fromVec3Parameter);
    registry.registerConversion<Vec<6, double>>(&toVec6Parameter, &fromVec6Parameter);
    registry.registerConversion<Rigid3dTypes>(&toRigidParameter, &fromRigidParameter);
    return 0;
}();

} // namespace assist::ros2::transport
