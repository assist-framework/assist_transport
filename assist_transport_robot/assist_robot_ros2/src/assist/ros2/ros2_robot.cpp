#include <assist/ros2/Ros2Transport.h>
#include <assist/robot/ToolBox.h>
#include <geometry_msgs/msg/transform.hpp>
#include <assist_robot_msgs/msg/transform_scaled.hpp>
#include <assist/core/factory/TypeConvFactory.h>


namespace assist::ros2::transport
{

//RobotTransform
template<>
void fromRos2(assist::robot::transform::RobotTransform & d, const assist_robot_msgs::msg::TransformScaled  & msg) {
    Vec3d translation;
    translation[0] = msg.transform.translation.x;
    translation[1] = msg.transform.translation.y;
    translation[2] = msg.transform.translation.z;
    Quat rotation;
    rotation[0] = msg.transform.rotation.x;
    rotation[1] = msg.transform.rotation.y;
    rotation[2] = msg.transform.rotation.z;
    rotation[3] = msg.transform.rotation.w;
    d.setPosition(translation);
    d.setOrientation(rotation);
    d.setScale(msg.scale);

}

template<>
void toRos2(const assist::robot::transform::RobotTransform & d, assist_robot_msgs::msg::TransformScaled  & msg) {
    Vec3d translation = d.getPosition();
    msg.transform.translation.x = translation[0];
    msg.transform.translation.y = translation[1];
    msg.transform.translation.z = translation[2];
    Quat rotation = d.getOrientation();
    msg.transform.rotation.x = rotation[0];
    msg.transform.rotation.y = rotation[1];
    msg.transform.rotation.z = rotation[2];
    msg.transform.rotation.w = rotation[3];
    msg.scale = d.getScale();
}


int regClassBasicTypesRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
.add<assist::robot::transform::RobotTransform,assist_robot_msgs::msg::TransformScaled>("assist_robot_msgs/msg/TransformScaled")
;



}
