#include <assist/ros2/Ros2Factory.h>
#include <assist/ros2/Ros2ParameterConversion.h>
#include <assist/ros2/Ros2Transport.h>

#include <assist_eigen_msgs/srv/eigen_xd.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <Eigen/Core>

#include <cstddef>
#include <string>
#include <vector>

namespace assist::ros2::transport {
namespace {

static void fromFloat64Array(Eigen::VectorXd & target, const std_msgs::msg::Float64MultiArray & source)
{
    target.resize(static_cast<Eigen::Index>(source.data.size()));
    for (std::size_t i = 0; i < source.data.size(); ++i) {
        target[static_cast<Eigen::Index>(i)] = source.data[i];
    }
}

static void toFloat64Array(const Eigen::VectorXd & source, std_msgs::msg::Float64MultiArray & target)
{
    target.data.resize(static_cast<std::size_t>(source.size()));
    for (Eigen::Index i = 0; i < source.size(); ++i) {
        target.data[static_cast<std::size_t>(i)] = source[i];
    }
}

static void fromEigenService(
    Eigen::VectorXd & target,
    const assist_eigen_msgs::srv::EigenXd::Response & source)
{
    fromFloat64Array(target, source.val);
}

static void toEigenService(
    const Eigen::VectorXd & source,
    assist_eigen_msgs::srv::EigenXd::Response & target)
{
    toFloat64Array(source, target.val);
}

static bool toParameter(
    const Eigen::VectorXd & source,
    rclcpp::ParameterValue & target,
    std::string &)
{
    std::vector<double> values(static_cast<std::size_t>(source.size()));
    for (Eigen::Index i = 0; i < source.size(); ++i) {
        values[static_cast<std::size_t>(i)] = source[i];
    }
    target = rclcpp::ParameterValue(values);
    return true;
}

static bool fromParameter(
    const rclcpp::ParameterValue & source,
    Eigen::VectorXd & target,
    std::string & error)
{
    try {
        const auto & values = source.get<rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY>();
        target.resize(static_cast<Eigen::Index>(values.size()));
        for (std::size_t i = 0; i < values.size(); ++i) {
            target[static_cast<Eigen::Index>(i)] = values[i];
        }
        return true;
    } catch (const std::exception & ex) {
        error = ex.what();
        return false;
    }
}

} // namespace

int regClassEigenRos2 = FactoryRos2::RegisterClass()
    .add_publisher<Eigen::VectorXd, std_msgs::msg::Float64MultiArray>(&toFloat64Array)
    .add_suscriber<Eigen::VectorXd, std_msgs::msg::Float64MultiArray>(&fromFloat64Array)
    .add_service_server<Eigen::VectorXd, assist_eigen_msgs::srv::EigenXd>(&toEigenService)
    .add_service_client<Eigen::VectorXd, assist_eigen_msgs::srv::EigenXd>(&fromEigenService);

int regClassEigenRos2Parameter = []() {
    Ros2ParameterConversions::instance().registerConversion<Eigen::VectorXd>(
        &toParameter,
        &fromParameter);
    return 0;
}();

} // namespace assist::ros2::transport
