#include <assist/ros2/Ros2Transport.h>
#include <assist/robot/ToolBox.h>
#include <geometry_msgs/msg/transform.hpp>
#include <assist/core/factory/TypeConvFactory.h>


namespace assist::ros2::transport
{

//RobotTransform
template<>
void fromRos2(assist::robot::transform::RobotTransform & d, const geometry_msgs::msg::Transform  & msg) {
    Vec3d translation;
    translation[0] = msg.translation.x;
    translation[1] = msg.translation.y;
    translation[2] = msg.translation.z;
    Quat rotation;
    rotation[0] = msg.rotation.x;
    rotation[1] = msg.rotation.y;
    rotation[2] = msg.rotation.z;
    rotation[3] = msg.rotation.w;
    d.setPosition(translation);
    d.setOrientation(rotation);

}

template<>
void toRos2(const assist::robot::transform::RobotTransform & d, geometry_msgs::msg::Transform  & msg) {
    Vec3d translation = d.getPosition();
    msg.translation.x = translation[0];
    msg.translation.y = translation[1];
    msg.translation.z = translation[2];
    Quat rotation = d.getOrientation();
    msg.rotation.x = rotation[0];
    msg.rotation.y = rotation[1];
    msg.rotation.z = rotation[2];
    msg.rotation.w = rotation[3];
}


int regClassBasicTypesRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
.add<assist::robot::transform::RobotTransform,geometry_msgs::msg::Transform>("geometry_msgs/msg/Transform")
;



}
