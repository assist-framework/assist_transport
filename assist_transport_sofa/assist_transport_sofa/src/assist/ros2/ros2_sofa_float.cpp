#include <assist/ros2/Ros2Factory.h>
#include <assist/ros2/Ros2ParameterConversion.h>

#include <geometry_msgs/msg/point.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>

#include <sofa/type/Vec.h>
#include <sofa/type/vector.h>

#include <cmath>
#include <cstddef>
#include <exception>
#include <limits>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

// SOFA headers can expose the Win32 RegisterClass macro.
#undef RegisterClass

namespace assist::ros2::transport {
namespace {

using SofaVec3f = sofa::type::Vec<3, float>;
using SofaVec3d = sofa::type::Vec<3, double>;
template<class T>
using SofaVector = sofa::type::vector<T>;

void toPoint(const SofaVec3f & source, geometry_msgs::msg::Point & target)
{
    target.x = source[0];
    target.y = source[1];
    target.z = source[2];
}

void fromPoint(SofaVec3f & target, const geometry_msgs::msg::Point & source)
{
    target[0] = static_cast<float>(source.x);
    target[1] = static_cast<float>(source.y);
    target[2] = static_cast<float>(source.z);
}

void toPointCloud(const SofaVector<SofaVec3f> & source, sensor_msgs::msg::PointCloud & target)
{
    target.points.resize(source.size());
    for (std::size_t i = 0; i < source.size(); ++i) {
        target.points[i].x = source[i][0];
        target.points[i].y = source[i][1];
        target.points[i].z = source[i][2];
    }
}

void fromPointCloud(SofaVector<SofaVec3f> & target, const sensor_msgs::msg::PointCloud & source)
{
    target.resize(source.points.size());
    for (std::size_t i = 0; i < source.points.size(); ++i) {
        target[i] = SofaVec3f(source.points[i].x, source.points[i].y, source.points[i].z);
    }
}

template<class VEC>
bool toTripleParameter(const VEC & source, rclcpp::ParameterValue & target, std::string &)
{
    target = rclcpp::ParameterValue(std::vector<double>{source[0], source[1], source[2]});
    return true;
}

template<class VEC>
bool fromTripleParameter(const rclcpp::ParameterValue & source, VEC & target, std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY>();
        if (values.size() != 3) {
            error = "SOFA Vec3 ROS2 parameter requires exactly 3 doubles";
            return false;
        }
        if constexpr (std::is_same_v<typename VEC::value_type, float>) {
            constexpr double limit = static_cast<double>(std::numeric_limits<float>::max());
            for (const double v : values) {
                if (std::isfinite(v) && (v < -limit || v > limit)) {
                    error = "SOFA Vec3f ROS2 parameter exceeds the float range";
                    return false;
                }
            }
        }
        for (std::size_t i = 0; i < 3; ++i)
            target[i] = static_cast<typename VEC::value_type>(values[i]);
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

template<class VEC>
bool toTripleVectorParameter(
    const SofaVector<VEC> & source,
    rclcpp::ParameterValue & target,
    std::string &)
{
    std::vector<double> values;
    values.reserve(source.size() * 3);
    for (const auto & triple : source)
        for (std::size_t j = 0; j < 3; ++j)
            values.push_back(static_cast<double>(triple[j]));
    target = rclcpp::ParameterValue(values);
    return true;
}

template<class VEC>
bool fromTripleVectorParameter(
    const rclcpp::ParameterValue & source,
    SofaVector<VEC> & target,
    std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY>();
        if (values.size() % 3 != 0) {
            error = "SOFA Vec3 vector ROS2 parameter must contain a multiple of 3 doubles";
            return false;
        }
        if constexpr (std::is_same_v<typename VEC::value_type, float>) {
            constexpr double limit = static_cast<double>(std::numeric_limits<float>::max());
            for (const double v : values) {
                if (std::isfinite(v) && (v < -limit || v > limit)) {
                    error = "SOFA Vec3f vector ROS2 parameter exceeds the float range";
                    return false;
                }
            }
        }
        SofaVector<VEC> checked(values.size() / 3);
        for (std::size_t i = 0; i < checked.size(); ++i)
            for (std::size_t j = 0; j < 3; ++j)
                checked[i][j] = static_cast<typename VEC::value_type>(values[i * 3 + j]);
        target = std::move(checked);
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

} // namespace

int regClassSofaFloatRos2 = []() {
    FactoryRos2::RegisterClass()
        .add_publisher<SofaVec3f, geometry_msgs::msg::Point>(&toPoint)
        .add_suscriber<SofaVec3f, geometry_msgs::msg::Point>(&fromPoint)
        .add_publisher<SofaVector<SofaVec3f>, sensor_msgs::msg::PointCloud>(&toPointCloud)
        .add_suscriber<SofaVector<SofaVec3f>, sensor_msgs::msg::PointCloud>(&fromPointCloud);

    auto & parameters = Ros2ParameterConversions::instance();
    parameters.registerConversion<SofaVec3f>(
        &toTripleParameter<SofaVec3f>, &fromTripleParameter<SofaVec3f>);
    parameters.registerConversion<SofaVector<SofaVec3f>>(
        &toTripleVectorParameter<SofaVec3f>, &fromTripleVectorParameter<SofaVec3f>);
    // Double precision Vec3d already has a scalar converter in ros2_sofa.cpp,
    // but its vector counterpart was not registered as a ROS2 parameter.
    parameters.registerConversion<SofaVector<SofaVec3d>>(
        &toTripleVectorParameter<SofaVec3d>, &fromTripleVectorParameter<SofaVec3d>);
    return 0;
}();

} // namespace assist::ros2::transport
