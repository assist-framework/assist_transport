#include <assist/ros2/Ros2Transport.h>
#include <assist/robot/ToolBox.h>
#include <geometry_msgs/msg/transform.hpp>
#include <assist_robot_msgs/msg/transform_scaled.hpp>
#include <sensor_msgs//msg/joint_state.hpp>
#include <assist/core/factory/TypeConvFactory.h>
#include <assist/ros2/Ros2Factory.h>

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

template<>
void fromRos2(assist::robot::RobotJoints & d_flow, const sensor_msgs::msg::JointState & d_ros) {
    //the joint order in ur_driver is strange
    d_flow.resize(d_ros.position.size());
    if(d_ros.position.size()>1)
    {
        d_flow[0] = d_ros.position[d_ros.position.size()-1];
        for (unsigned i=1; i < d_ros.position.size(); i++)
            d_flow[i] = d_ros.position[i-1];
    }
}

template<>
void toRos2(const assist::robot::RobotJoints & d_flow, sensor_msgs::msg::JointState & d_ros) {
    //the joint order in ur_driver is strange
    d_ros.position.clear();
    d_ros.name.clear();
    if(d_flow.size()>1)
    {
        for (unsigned i=1;i<d_flow.size();i++){
            d_ros.name.push_back("joint_a" + std::to_string(i));
            d_ros.position.push_back(d_flow[i]);
        }
        d_ros.name.push_back("joint_a0");
        d_ros.position.push_back(d_flow[0]);
    }

}

//template<>
//void fromRos2(assist::robot::RobotJoints & d_flow, const sensor_msgs::msg::JointState & d_ros) {
//    d_flow.resize(d_ros.position.size());
//    for (unsigned i=0; i < d_ros.position.size(); i++)
//        d_flow[i] = d_ros.position[i];
//}

//template<>
//void toRos2(const assist::robot::RobotJoints & d_flow, sensor_msgs::msg::JointState & d_ros) {
//    d_ros.position.clear();
//    for (unsigned i=0;i<d_flow.size();i++){
//        d_ros.position.push_back(d_flow[i]);
//    }

//}

int regClassBasicTypesRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
.add<assist::robot::transform::RobotTransform,assist_robot_msgs::msg::TransformScaled>("assist_robot_msgs/msg/TransformScaled")
.add<assist::robot::RobotJoints, sensor_msgs::msg::JointState>("sensor_msgs/msg/JointState")
;



}
