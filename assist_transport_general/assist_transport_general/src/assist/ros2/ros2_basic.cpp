#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/u_int64.hpp>

#include <assist_transport_general_msgs/srv/int.hpp>

#include <assist/ros2/Ros2Transport.h>
#include <assist/ros2/Ros2Factory.h>

#include <string>

namespace assist::ros2::transport {
namespace {

// Keep the conversion routines in the transport plugin.  Publishers and
// subscribers use the exact same functions, and service adapters below follow
// the same pattern.  Parameter conversion for these native C++ types is
// provided by Ros2ParameterConversions in assist_ros2plugin.
template<class ASSIST_T, class ROS_MSG_T>
static void fromDataMessage(ASSIST_T & target, const ROS_MSG_T & source)
{
    target = static_cast<ASSIST_T>(source.data);
}

template<>
void fromDataMessage<std::string, std_msgs::msg::String>(
    std::string & target, const std_msgs::msg::String & source)
{
    target = source.data;
}

template<class ASSIST_T, class ROS_MSG_T>
static void toDataMessage(const ASSIST_T & source, ROS_MSG_T & target)
{
    target.data = source;
}

template<class ASSIST_T, class ROS_SERVICE_T>
static void fromValueResponse(
    ASSIST_T & target, const typename ROS_SERVICE_T::Response & source)
{
    target = static_cast<ASSIST_T>(source.val);
}

template<class ASSIST_T, class ROS_SERVICE_T>
static void toValueResponse(
    const ASSIST_T & source, typename ROS_SERVICE_T::Response & target)
{
    target.val = source;
}

template<class ASSIST_T, class ROS_MSG_T>
static FactoryRos2::RegisterClass registerDataMessage(
    FactoryRos2::RegisterClass registration)
{
    return registration
        .add_publisher<ASSIST_T, ROS_MSG_T>(&toDataMessage<ASSIST_T, ROS_MSG_T>)
        .template add_suscriber<ASSIST_T, ROS_MSG_T>(&fromDataMessage<ASSIST_T, ROS_MSG_T>);
}

} // namespace

// Primitive Assist/C++ values.  The corresponding parameter conversions are
// deliberately the same native types supported by Ros2ParameterConversions:
// bool, signed/unsigned integers, float/double and std::string.
int regClassBasicTypesRos2 = []() {
    FactoryRos2::RegisterClass registration;

    registration = registerDataMessage<bool, std_msgs::msg::Bool>(registration);
    registration = registration
        .add_publisher<bool, std_msgs::msg::Bool>(&toDataMessage<bool, std_msgs::msg::Bool>, "std_msgs/msg/Bool")
        .add_suscriber<bool, std_msgs::msg::Bool>(&fromDataMessage<bool, std_msgs::msg::Bool>, "std_msgs/msg/Bool");
    registration = registerDataMessage<int, std_msgs::msg::Int32>(registration);
    registration = registerDataMessage<unsigned int, std_msgs::msg::UInt32>(registration);

    // long is platform-sized but Int64/UInt64 is a safe ROS wire type on both
    // LP64 and LLP64 platforms; on 32-bit long the representable C++ range is
    // simply a subset of the ROS message range.
    registration = registerDataMessage<long, std_msgs::msg::Int64>(registration);
    registration = registerDataMessage<unsigned long, std_msgs::msg::UInt64>(registration);
    registration = registerDataMessage<long long, std_msgs::msg::Int64>(registration);
    registration = registerDataMessage<unsigned long long, std_msgs::msg::UInt64>(registration);

    registration = registerDataMessage<float, std_msgs::msg::Float32>(registration);
    registration = registerDataMessage<double, std_msgs::msg::Float64>(registration);
    registration = registerDataMessage<std::string, std_msgs::msg::String>(registration);

    return 0;
}();

// Existing general Int service, now using the same static conversion style as
// the topic transport instead of dedicated template specializations.
int regClassServiceRos2 = FactoryRos2::RegisterClass()
    .add_service_server<int, assist_transport_general_msgs::srv::Int>(
        &toValueResponse<int, assist_transport_general_msgs::srv::Int>)
    .add_service_client<int, assist_transport_general_msgs::srv::Int>(
        &fromValueResponse<int, assist_transport_general_msgs::srv::Int>);

} // namespace assist::ros2::transport
