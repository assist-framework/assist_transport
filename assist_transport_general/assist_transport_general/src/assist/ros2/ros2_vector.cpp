#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/int64_multi_array.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <std_msgs/msg/u_int32_multi_array.hpp>
#include <std_msgs/msg/u_int64_multi_array.hpp>

#include <geometry_msgs/msg/point32.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>

#include <assist/core/type/Vec.h>
#include <assist/core/type/vector.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/ros2/Ros2Transport.h>
#include <assist/ros2/Ros2Factory.h>

#include <cstdint>
#include <vector>

namespace assist::ros2::transport {
namespace {

template<class ASSIST_T, class ROS_MSG_T>
static void fromMultiArray(std::vector<ASSIST_T> & target, const ROS_MSG_T & source)
{
    target.clear();
    target.reserve(source.data.size());
    for (const auto & value : source.data) {
        target.push_back(static_cast<ASSIST_T>(value));
    }
}

template<class ASSIST_T, class ROS_MSG_T>
static void toMultiArray(const std::vector<ASSIST_T> & source, ROS_MSG_T & target)
{
    target.data.clear();
    target.data.reserve(source.size());
    for (const auto & value : source) {
        target.data.push_back(static_cast<typename ROS_MSG_T::_data_type::value_type>(value));
    }
}

template<class ASSIST_T, class ROS_MSG_T>
static FactoryRos2::RegisterClass registerMultiArray(FactoryRos2::RegisterClass registration)
{
    return registration
        .add_publisher<std::vector<ASSIST_T>, ROS_MSG_T>(&toMultiArray<ASSIST_T, ROS_MSG_T>)
        .template add_suscriber<std::vector<ASSIST_T>, ROS_MSG_T>(&fromMultiArray<ASSIST_T, ROS_MSG_T>);
}

static void fromRigidArray(std::vector<Rigid> & target, const geometry_msgs::msg::PoseArray & source)
{
    target.clear();
    target.reserve(source.poses.size());
    for (const auto & pose : source.poses) {
        Rigid value;
        value.getCenter() = Vec3d(pose.position.x, pose.position.y, pose.position.z);
        value.getOrientation() = Quat(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w);
        target.push_back(value);
    }
}

static void toRigidArray(const std::vector<Rigid> & source, geometry_msgs::msg::PoseArray & target)
{
    target.poses.clear();
    target.poses.reserve(source.size());
    for (const auto & value : source) {
        geometry_msgs::msg::Pose pose;
        pose.position.set__x(value[0]).set__y(value[1]).set__z(value[2]);
        pose.orientation
            .set__x(value[3])
            .set__y(value[4])
            .set__z(value[5])
            .set__w(value[6]);
        target.poses.push_back(pose);
    }
}

static void fromPointCloud(std::vector<Vec3d> & target, const sensor_msgs::msg::PointCloud & source)
{
    target.resize(source.points.size());
    for (std::size_t i = 0; i < source.points.size(); ++i) {
        target[i] = Vec3d(source.points[i].x, source.points[i].y, source.points[i].z);
    }
}

static void toPointCloud(const std::vector<Vec3d> & source, sensor_msgs::msg::PointCloud & target)
{
    target.points.clear();
    target.points.reserve(source.size());
    for (const auto & value : source) {
        geometry_msgs::msg::Point32 point;
        point.set__x(value[0]).set__y(value[1]).set__z(value[2]);
        target.points.push_back(point);
    }
}

static void fromPointPoseArray(std::vector<Vec3d> & target, const geometry_msgs::msg::PoseArray & source)
{
    target.resize(source.poses.size());
    for (std::size_t i = 0; i < source.poses.size(); ++i) {
        const auto & position = source.poses[i].position;
        target[i] = Vec3d(position.x, position.y, position.z);
    }
}

static void toPointPoseArray(const std::vector<Vec3d> & source, geometry_msgs::msg::PoseArray & target)
{
    target.poses.clear();
    target.poses.reserve(source.size());
    for (const auto & value : source) {
        geometry_msgs::msg::Pose pose;
        pose.position.set__x(value[0]).set__y(value[1]).set__z(value[2]);
        pose.orientation.set__x(0.0).set__y(0.0).set__z(0.0).set__w(1.0);
        target.poses.push_back(pose);
    }
}

// The historical RosSphereArray publisher sent one ROI sphere.  The archived
// custom message is not part of the current ROS interface set, so preserve
// all four values in a standard message with the explicit layout
// [center_x, center_y, center_z, radius].
static void toRoiSphereArray(const Vec4d & source, std_msgs::msg::Float64MultiArray & target)
{
    target.data = {source[0], source[1], source[2], source[3]};
}

static void fromVec2iArray(std::vector<Vec2i> & target, const std_msgs::msg::Int32MultiArray & source)
{
    if ((source.data.size() % 2) != 0) {
        return;
    }

    target.resize(source.data.size() / 2);
    for (std::size_t i = 0; i < target.size(); ++i) {
        target[i] = Vec2i(source.data[2 * i], source.data[2 * i + 1]);
    }
}

static void toVec2iArray(const std::vector<Vec2i> & source, std_msgs::msg::Int32MultiArray & target)
{
    target.data.clear();
    target.data.reserve(source.size() * 2);
    for (const auto & value : source) {
        target.data.push_back(value[0]);
        target.data.push_back(value[1]);
    }
}

} // namespace

// Numeric STL containers mirror the native ROS2 parameter array types whenever
// ROS std_msgs exposes a matching MultiArray transport message.  bool and
// std::string intentionally remain parameter-only here because std_msgs has no
// BoolMultiArray or StringMultiArray message.
int regClassNumericVectorRos2 = []() {
    FactoryRos2::RegisterClass registration;

    registration = registerMultiArray<std::uint8_t, std_msgs::msg::UInt8MultiArray>(registration);
    registration = registerMultiArray<int, std_msgs::msg::Int32MultiArray>(registration);
    registration = registerMultiArray<unsigned int, std_msgs::msg::UInt32MultiArray>(registration);
    registration = registerMultiArray<long, std_msgs::msg::Int64MultiArray>(registration);
    registration = registerMultiArray<unsigned long, std_msgs::msg::UInt64MultiArray>(registration);
    registration = registerMultiArray<long long, std_msgs::msg::Int64MultiArray>(registration);
    registration = registerMultiArray<unsigned long long, std_msgs::msg::UInt64MultiArray>(registration);
    registration = registerMultiArray<float, std_msgs::msg::Float32MultiArray>(registration);
    registration = registerMultiArray<double, std_msgs::msg::Float64MultiArray>(registration);

    return 0;
}();

int regClassStructuredVectorRos2 = FactoryRos2::RegisterClass()
    .add_publisher<std::vector<Vec3d>, sensor_msgs::msg::PointCloud>(&toPointCloud)
    .add_suscriber<std::vector<Vec3d>, sensor_msgs::msg::PointCloud>(&fromPointCloud)
    .add_publisher<std::vector<Vec3d>, sensor_msgs::msg::PointCloud>(&toPointCloud, "sensor_msgs/msg/PointCloud")
    .add_suscriber<std::vector<Vec3d>, sensor_msgs::msg::PointCloud>(&fromPointCloud, "sensor_msgs/msg/PointCloud")
    .add_publisher<std::vector<Vec3d>, geometry_msgs::msg::PoseArray>(&toPointPoseArray)
    .add_suscriber<std::vector<Vec3d>, geometry_msgs::msg::PoseArray>(&fromPointPoseArray)
    .add_publisher<std::vector<Vec2i>, std_msgs::msg::Int32MultiArray>(&toVec2iArray)
    .add_suscriber<std::vector<Vec2i>, std_msgs::msg::Int32MultiArray>(&fromVec2iArray)
    .add_publisher<std::vector<Rigid>, geometry_msgs::msg::PoseArray>(&toRigidArray)
    .add_suscriber<std::vector<Rigid>, geometry_msgs::msg::PoseArray>(&fromRigidArray);

int regClassRoiSphereRos2 = FactoryRos2::RegisterClass()
    .add_publisher<Vec4d, std_msgs::msg::Float64MultiArray>(
        &toRoiSphereArray, "std_msgs/msg/Float64MultiArray");

} // namespace assist::ros2::transport
