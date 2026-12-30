#include <assist/ros2/Ros2Factory.h>
#include <assist/ros2/Ros2ParameterConversion.h>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/u_int64_multi_array.hpp>

#include <sofa/defaulttype/RigidTypes.h>
#include <sofa/type/Quat.h>
#include <sofa/type/Vec.h>
#include <sofa/type/vector.h>

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

// SOFA headers can expose the Win32 RegisterClass macro.
#undef RegisterClass

namespace assist::ros2::transport {
namespace {

using SofaVec3d = sofa::type::Vec<3, double>;
using SofaVec6d = sofa::type::Vec<6, double>;
using SofaRigidCoord3d = sofa::defaulttype::RigidCoord<3, double>;
using SofaRigidDeriv3d = sofa::defaulttype::RigidDeriv<3, double>;
using SofaIndexVector = sofa::type::vector<sofa::Index>;

void fromPoint(SofaVec3d & target, const geometry_msgs::msg::Point & source)
{
    target[0] = source.x;
    target[1] = source.y;
    target[2] = source.z;
}

void toPoint(const SofaVec3d & source, geometry_msgs::msg::Point & target)
{
    target.x = source[0];
    target.y = source[1];
    target.z = source[2];
}

void fromPointCloud(
    sofa::type::vector<SofaVec3d> & target,
    const sensor_msgs::msg::PointCloud & source)
{
    target.resize(source.points.size());
    for (std::size_t i = 0; i < source.points.size(); ++i) {
        target[i][0] = source.points[i].x;
        target[i][1] = source.points[i].y;
        target[i][2] = source.points[i].z;
    }
}

void toPointCloud(
    const sofa::type::vector<SofaVec3d> & source,
    sensor_msgs::msg::PointCloud & target)
{
    target.points.resize(source.size());
    for (std::size_t i = 0; i < source.size(); ++i) {
        target.points[i].x = static_cast<float>(source[i][0]);
        target.points[i].y = static_cast<float>(source[i][1]);
        target.points[i].z = static_cast<float>(source[i][2]);
    }
}

void fromPose(SofaRigidCoord3d & target, const geometry_msgs::msg::Pose & source)
{
    target.getCenter() = SofaVec3d(source.position.x, source.position.y, source.position.z);
    target.getOrientation() = sofa::type::Quat<double>(
        source.orientation.x,
        source.orientation.y,
        source.orientation.z,
        source.orientation.w);
}

void toPose(const SofaRigidCoord3d & source, geometry_msgs::msg::Pose & target)
{
    target.position.x = source.getCenter()[0];
    target.position.y = source.getCenter()[1];
    target.position.z = source.getCenter()[2];
    target.orientation.x = source.getOrientation()[0];
    target.orientation.y = source.getOrientation()[1];
    target.orientation.z = source.getOrientation()[2];
    target.orientation.w = source.getOrientation()[3];
}

void fromPoseStamped(SofaRigidCoord3d & target, const geometry_msgs::msg::PoseStamped & source)
{
    fromPose(target, source.pose);
}

void toPoseStamped(const SofaRigidCoord3d & source, geometry_msgs::msg::PoseStamped & target)
{
    toPose(source, target.pose);
}

void fromPoseArray(
    sofa::type::vector<SofaRigidCoord3d> & target,
    const geometry_msgs::msg::PoseArray & source)
{
    target.resize(source.poses.size());
    for (std::size_t i = 0; i < source.poses.size(); ++i) {
        fromPose(target[i], source.poses[i]);
    }
}

void toPoseArray(
    const sofa::type::vector<SofaRigidCoord3d> & source,
    geometry_msgs::msg::PoseArray & target)
{
    target.poses.resize(source.size());
    for (std::size_t i = 0; i < source.size(); ++i) {
        toPose(source[i], target.poses[i]);
    }
}

void fromTwist(SofaRigidDeriv3d & target, const geometry_msgs::msg::Twist & source)
{
    target.getVCenter()[0] = source.linear.x;
    target.getVCenter()[1] = source.linear.y;
    target.getVCenter()[2] = source.linear.z;
    target.getVOrientation()[0] = source.angular.x;
    target.getVOrientation()[1] = source.angular.y;
    target.getVOrientation()[2] = source.angular.z;
}

void toTwist(const SofaRigidDeriv3d & source, geometry_msgs::msg::Twist & target)
{
    target.linear.x = source.getVCenter()[0];
    target.linear.y = source.getVCenter()[1];
    target.linear.z = source.getVCenter()[2];
    target.angular.x = source.getVOrientation()[0];
    target.angular.y = source.getVOrientation()[1];
    target.angular.z = source.getVOrientation()[2];
}

void fromTwistVector(SofaVec6d & target, const geometry_msgs::msg::Twist & source)
{
    target[0] = source.linear.x;
    target[1] = source.linear.y;
    target[2] = source.linear.z;
    target[3] = source.angular.x;
    target[4] = source.angular.y;
    target[5] = source.angular.z;
}

void toTwistVector(const SofaVec6d & source, geometry_msgs::msg::Twist & target)
{
    target.linear.x = source[0];
    target.linear.y = source[1];
    target.linear.z = source[2];
    target.angular.x = source[3];
    target.angular.y = source[4];
    target.angular.z = source[5];
}

void fromFloat64Array(
    sofa::type::vector<double> & target,
    const std_msgs::msg::Float64MultiArray & source)
{
    target.assign(source.data.begin(), source.data.end());
}

void toFloat64Array(
    const sofa::type::vector<double> & source,
    std_msgs::msg::Float64MultiArray & target)
{
    target.data.assign(source.begin(), source.end());
}

void fromJointState(
    sofa::type::vector<double> & target,
    const sensor_msgs::msg::JointState & source)
{
    target.assign(source.velocity.begin(), source.velocity.end());
}

void toJointState(
    const sofa::type::vector<double> & source,
    sensor_msgs::msg::JointState & target)
{
    target.velocity.assign(source.begin(), source.end());
}

void fromJointStateArray(
    sofa::type::vector<sofa::type::vector<double>> & target,
    const sensor_msgs::msg::JointState & source)
{
    target.resize(1);
    target.front().assign(source.velocity.begin(), source.velocity.end());
}

void toJointStateArray(
    const sofa::type::vector<sofa::type::vector<double>> & source,
    sensor_msgs::msg::JointState & target)
{
    target.velocity.clear();
    if (!source.empty()) {
        target.velocity.assign(source.front().begin(), source.front().end());
    }
}

void fromInt32Array(
    sofa::type::vector<int> & target,
    const std_msgs::msg::Int32MultiArray & source)
{
    target.assign(source.data.begin(), source.data.end());
}

void toInt32Array(
    const sofa::type::vector<int> & source,
    std_msgs::msg::Int32MultiArray & target)
{
    target.data.assign(source.begin(), source.end());
}

void fromIndexArray(
    SofaIndexVector & target,
    const std_msgs::msg::UInt64MultiArray & source)
{
    target.resize(source.data.size());
    for (std::size_t i = 0; i < source.data.size(); ++i) {
        target[i] = static_cast<sofa::Index>(source.data[i]);
    }
}

void toIndexArray(
    const SofaIndexVector & source,
    std_msgs::msg::UInt64MultiArray & target)
{
    target.data.resize(source.size());
    for (std::size_t i = 0; i < source.size(); ++i) {
        target.data[i] = static_cast<std::uint64_t>(source[i]);
    }
}

void fromVec6Array(SofaVec6d & target, const std_msgs::msg::Float64MultiArray & source)
{
    target.clear();
    const std::size_t count = source.data.size() < 6 ? source.data.size() : 6;
    for (std::size_t i = 0; i < count; ++i) {
        target[i] = source.data[i];
    }
}

void toVec6Array(const SofaVec6d & source, std_msgs::msg::Float64MultiArray & target)
{
    target.data.resize(6);
    for (std::size_t i = 0; i < 6; ++i) {
        target.data[i] = source[i];
    }
}

bool toVec3Parameter(const SofaVec3d & source, rclcpp::ParameterValue & target, std::string &)
{
    target = rclcpp::ParameterValue(std::vector<double>{source[0], source[1], source[2]});
    return true;
}

bool fromVec3Parameter(const rclcpp::ParameterValue & source, SofaVec3d & target, std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY>();
        if (values.size() != 3) {
            error = "SOFA Vec3d ROS2 parameter requires exactly 3 doubles";
            return false;
        }
        for (std::size_t i = 0; i < 3; ++i) target[i] = values[i];
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

bool toVec6Parameter(const SofaVec6d & source, rclcpp::ParameterValue & target, std::string &)
{
    std::vector<double> values(6);
    for (std::size_t i = 0; i < 6; ++i) values[i] = source[i];
    target = rclcpp::ParameterValue(values);
    return true;
}

bool fromVec6Parameter(const rclcpp::ParameterValue & source, SofaVec6d & target, std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY>();
        if (values.size() != 6) {
            error = "SOFA Vec6d ROS2 parameter requires exactly 6 doubles";
            return false;
        }
        for (std::size_t i = 0; i < 6; ++i) target[i] = values[i];
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

bool toRigidParameter(const SofaRigidCoord3d & source, rclcpp::ParameterValue & target, std::string &)
{
    target = rclcpp::ParameterValue(std::vector<double>{
        source.getCenter()[0], source.getCenter()[1], source.getCenter()[2],
        source.getOrientation()[0], source.getOrientation()[1],
        source.getOrientation()[2], source.getOrientation()[3]});
    return true;
}

bool fromRigidParameter(const rclcpp::ParameterValue & source, SofaRigidCoord3d & target, std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY>();
        if (values.size() != 7) {
            error = "SOFA RigidCoord3d ROS2 parameter requires 7 doubles (xyz + quaternion xyzw)";
            return false;
        }
        target.getCenter() = SofaVec3d(values[0], values[1], values[2]);
        target.getOrientation() = sofa::type::Quat<double>(values[3], values[4], values[5], values[6]);
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

bool toRigidDerivParameter(const SofaRigidDeriv3d & source, rclcpp::ParameterValue & target, std::string &)
{
    target = rclcpp::ParameterValue(std::vector<double>{
        source.getVCenter()[0], source.getVCenter()[1], source.getVCenter()[2],
        source.getVOrientation()[0], source.getVOrientation()[1], source.getVOrientation()[2]});
    return true;
}

bool fromRigidDerivParameter(const rclcpp::ParameterValue & source, SofaRigidDeriv3d & target, std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY>();
        if (values.size() != 6) {
            error = "SOFA RigidDeriv3d ROS2 parameter requires 6 doubles (linear + angular)";
            return false;
        }
        for (std::size_t i = 0; i < 3; ++i) {
            target.getVCenter()[i] = values[i];
            target.getVOrientation()[i] = values[i + 3];
        }
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

bool toSofaDoubleVectorParameter(
    const sofa::type::vector<double> & source,
    rclcpp::ParameterValue & target,
    std::string &)
{
    target = rclcpp::ParameterValue(std::vector<double>(source.begin(), source.end()));
    return true;
}

bool fromSofaDoubleVectorParameter(
    const rclcpp::ParameterValue & source,
    sofa::type::vector<double> & target,
    std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY>();
        target.assign(values.begin(), values.end());
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

bool toSofaIntVectorParameter(
    const sofa::type::vector<int> & source,
    rclcpp::ParameterValue & target,
    std::string &)
{
    std::vector<std::int64_t> values;
    values.reserve(source.size());
    for (const int value : source) values.push_back(static_cast<std::int64_t>(value));
    target = rclcpp::ParameterValue(values);
    return true;
}

bool fromSofaIntVectorParameter(
    const rclcpp::ParameterValue & source,
    sofa::type::vector<int> & target,
    std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY>();
        target.clear();
        target.reserve(values.size());
        for (const std::int64_t value : values) {
            if (value < std::numeric_limits<int>::lowest() || value > std::numeric_limits<int>::max()) {
                error = "ROS2 integer parameter is outside the SOFA int range";
                return false;
            }
            target.push_back(static_cast<int>(value));
        }
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

bool toSofaIndexVectorParameter(
    const SofaIndexVector & source,
    rclcpp::ParameterValue & target,
    std::string & error)
{
    std::vector<std::int64_t> values;
    values.reserve(source.size());
    for (const sofa::Index value : source) {
        if (static_cast<std::uint64_t>(value) > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
            error = "SOFA Index exceeds the ROS2 signed integer parameter range";
            return false;
        }
        values.push_back(static_cast<std::int64_t>(value));
    }
    target = rclcpp::ParameterValue(values);
    return true;
}

bool fromSofaIndexVectorParameter(
    const rclcpp::ParameterValue & source,
    SofaIndexVector & target,
    std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY>();
        target.clear();
        target.reserve(values.size());
        for (const std::int64_t value : values) {
            if (value < 0 || static_cast<std::uint64_t>(value) > static_cast<std::uint64_t>(std::numeric_limits<sofa::Index>::max())) {
                error = "ROS2 integer parameter is outside the SOFA Index range";
                return false;
            }
            target.push_back(static_cast<sofa::Index>(value));
        }
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

} // namespace

int regClassSofaRos2 = []() {
    FactoryRos2::RegisterClass()
        .add_publisher<SofaVec3d, geometry_msgs::msg::Point>(&toPoint)
        .add_suscriber<SofaVec3d, geometry_msgs::msg::Point>(&fromPoint)
        .add_publisher<sofa::type::vector<SofaVec3d>, sensor_msgs::msg::PointCloud>(&toPointCloud)
        .add_suscriber<sofa::type::vector<SofaVec3d>, sensor_msgs::msg::PointCloud>(&fromPointCloud)
        .add_publisher<SofaRigidCoord3d, geometry_msgs::msg::Pose>(&toPose)
        .add_suscriber<SofaRigidCoord3d, geometry_msgs::msg::Pose>(&fromPose)
        .add_publisher<SofaRigidCoord3d, geometry_msgs::msg::PoseStamped>(&toPoseStamped)
        .add_suscriber<SofaRigidCoord3d, geometry_msgs::msg::PoseStamped>(&fromPoseStamped)
        .add_publisher<sofa::type::vector<SofaRigidCoord3d>, geometry_msgs::msg::PoseArray>(&toPoseArray)
        .add_suscriber<sofa::type::vector<SofaRigidCoord3d>, geometry_msgs::msg::PoseArray>(&fromPoseArray)
        .add_publisher<SofaRigidDeriv3d, geometry_msgs::msg::Twist>(&toTwist)
        .add_suscriber<SofaRigidDeriv3d, geometry_msgs::msg::Twist>(&fromTwist)
        .add_publisher<SofaVec6d, geometry_msgs::msg::Twist>(&toTwistVector)
        .add_suscriber<SofaVec6d, geometry_msgs::msg::Twist>(&fromTwistVector)
        .add_publisher<sofa::type::vector<double>, std_msgs::msg::Float64MultiArray>(&toFloat64Array)
        .add_suscriber<sofa::type::vector<double>, std_msgs::msg::Float64MultiArray>(&fromFloat64Array)
        .add_publisher<sofa::type::vector<double>, sensor_msgs::msg::JointState>(&toJointState)
        .add_suscriber<sofa::type::vector<double>, sensor_msgs::msg::JointState>(&fromJointState)
        .add_publisher<sofa::type::vector<sofa::type::vector<double>>, sensor_msgs::msg::JointState>(&toJointStateArray)
        .add_suscriber<sofa::type::vector<sofa::type::vector<double>>, sensor_msgs::msg::JointState>(&fromJointStateArray)
        .add_publisher<sofa::type::vector<int>, std_msgs::msg::Int32MultiArray>(&toInt32Array)
        .add_suscriber<sofa::type::vector<int>, std_msgs::msg::Int32MultiArray>(&fromInt32Array)
        .add_publisher<SofaIndexVector, std_msgs::msg::UInt64MultiArray>(&toIndexArray)
        .add_suscriber<SofaIndexVector, std_msgs::msg::UInt64MultiArray>(&fromIndexArray)
        .add_publisher<SofaVec6d, std_msgs::msg::Float64MultiArray>(&toVec6Array)
        .add_suscriber<SofaVec6d, std_msgs::msg::Float64MultiArray>(&fromVec6Array);

    return 0;
}();

int regClassSofaRos2Parameters = []() {
    auto & registry = Ros2ParameterConversions::instance();
    registry.registerConversion<SofaVec3d>(&toVec3Parameter, &fromVec3Parameter);
    registry.registerConversion<SofaVec6d>(&toVec6Parameter, &fromVec6Parameter);
    registry.registerConversion<SofaRigidCoord3d>(&toRigidParameter, &fromRigidParameter);
    registry.registerConversion<SofaRigidDeriv3d>(&toRigidDerivParameter, &fromRigidDerivParameter);
    registry.registerConversion<sofa::type::vector<double>>(
        &toSofaDoubleVectorParameter, &fromSofaDoubleVectorParameter);
    registry.registerConversion<sofa::type::vector<int>>(
        &toSofaIntVectorParameter, &fromSofaIntVectorParameter);
    registry.registerConversion<SofaIndexVector>(
        &toSofaIndexVectorParameter, &fromSofaIndexVectorParameter);
    return 0;
}();

} // namespace assist::ros2::transport
