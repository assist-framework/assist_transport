#include <assist/ros2/Ros2Factory.h>
#include <assist/ros2/Ros2ParameterConversion.h>

#include <sensor_msgs/msg/point_cloud.hpp>
#include <sofa/gpu/cuda/CudaTypes.h>
#include <sofa/type/Vec.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace assist::ros2::transport {
namespace {

// The regular SOFA types (Vec3d, rigid coordinates/derivatives and their
// vectors) are owned by assist_transport_sofa. Register only GPU data here:
// otherwise loading both plugins overwrites CPU registrations nondeterministically.
using CudaVec3fVector = sofa::gpu::cuda::CudaVector<sofa::type::Vec3f>;

void fromPointCloud(CudaVec3fVector & target, const sensor_msgs::msg::PointCloud & message)
{
    target.resize(message.points.size());
    for (std::size_t i = 0; i < message.points.size(); ++i) {
        target[i] = sofa::type::Vec3f(
            message.points[i].x, message.points[i].y, message.points[i].z);
    }
}

void toPointCloud(const CudaVec3fVector & source, sensor_msgs::msg::PointCloud & message)
{
    message.points.resize(source.size());
    for (std::size_t i = 0; i < source.size(); ++i) {
        message.points[i].x = source[i][0];
        message.points[i].y = source[i][1];
        message.points[i].z = source[i][2];
    }
}

// ROS2 parameters have no GPU storage. An explicit host-side array is needed
// for serialization; this does not change the simulation's CUDA data type.
// Encoding: [x0,y0,z0,x1,y1,z1,...] as PARAMETER_DOUBLE_ARRAY.
bool toCudaVec3fParameter(
    const CudaVec3fVector & source,
    rclcpp::ParameterValue & value,
    std::string &)
{
    std::vector<double> coordinates;
    coordinates.reserve(source.size() * 3);
    for (std::size_t i = 0; i < source.size(); ++i) {
        for (std::size_t axis = 0; axis < 3; ++axis)
            coordinates.push_back(static_cast<double>(source[i][axis]));
    }
    value = rclcpp::ParameterValue(coordinates);
    return true;
}

bool fromCudaVec3fParameter(
    const rclcpp::ParameterValue & value,
    CudaVec3fVector & target,
    std::string & error)
{
    try {
        const auto & coordinates = value.get<rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY>();
        if (coordinates.size() % 3 != 0) {
            error = "CUDA Vec3f parameter must contain a multiple of 3 doubles";
            return false;
        }

        // Validate the whole array before mutating GPU-backed simulation data.
        constexpr double limit = static_cast<double>(std::numeric_limits<float>::max());
        std::vector<sofa::type::Vec3f> checked(coordinates.size() / 3);
        for (std::size_t i = 0; i < checked.size(); ++i) {
            for (std::size_t axis = 0; axis < 3; ++axis) {
                const double coordinate = coordinates[i * 3 + axis];
                if (std::isfinite(coordinate) && (coordinate < -limit || coordinate > limit)) {
                    error = "CUDA Vec3f ROS2 parameter coordinate exceeds the float range";
                    return false;
                }
                checked[i][axis] = static_cast<float>(coordinate);
            }
        }

        target.resize(checked.size());
        for (std::size_t i = 0; i < checked.size(); ++i)
            target[i] = checked[i];
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

} // namespace

int regClassCudaRos2 = []() {
    FactoryRos2::RegisterClass registration;
    registration
        .add_publisher<CudaVec3fVector, sensor_msgs::msg::PointCloud>(&toPointCloud)
        .add_suscriber<CudaVec3fVector, sensor_msgs::msg::PointCloud>(&fromPointCloud);

    Ros2ParameterConversions::instance().registerConversion<CudaVec3fVector>(
        &toCudaVec3fParameter, &fromCudaVec3fParameter);
    return 0;
}();

} // namespace assist::ros2::transport
