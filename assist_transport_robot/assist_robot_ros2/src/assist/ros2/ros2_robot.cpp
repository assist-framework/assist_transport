#include <assist/ros2/Ros2Transport.h>
#include <assist/robot/ToolBox.h>
#include <geometry_msgs/msg/transform.hpp>
#include <assist_robot_msgs/msg/transform_scaled.hpp>
#include <sensor_msgs//msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <assist/core/type/Vec.h>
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

// Joint names of Universal Robots, in the kinematic order of the Assist models (base to flange).
// The names published by ur_robot_driver may carry a tf_prefix, so they are matched by suffix.
static const char * UR_JOINT_NAMES[6] = {
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"
};

static bool endsWith(const std::string & s, const std::string & suffix) {
    return s.size() >= suffix.size() && s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

// Fills d_flow in the UR kinematic order using the joint names, whatever the order of the message.
// Returns false if the message does not contain the 6 UR joints.
static bool fromRos2_URByName(assist::robot::RobotJoints & d_flow, const sensor_msgs::msg::JointState & d_ros) {
    if (d_ros.name.size() != d_ros.position.size()) return false;

    int index[6];
    for (unsigned j = 0; j < 6; j++) {
        index[j] = -1;
        for (unsigned i = 0; i < d_ros.name.size(); i++) {
            if (endsWith(d_ros.name[i], UR_JOINT_NAMES[j])) {
                index[j] = i;
                break;
            }
        }
        if (index[j] < 0) return false;
    }

    d_flow.resize(6);
    for (unsigned j = 0; j < 6; j++) d_flow[j] = d_ros.position[index[j]];
    return true;
}

template<>
void fromRos2(assist::robot::RobotJoints & d_flow, const sensor_msgs::msg::JointState & d_ros) {
    // Universal Robots: the order of /joint_states depends on the driver version
    // (alphabetical with ur_robot_driver 6.x), so the joints are matched by name
    if (fromRos2_URByName(d_flow, d_ros)) return;

    // legacy behavior for the other robots: the last joint is moved first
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

// ---------------------------------------------------------------------------
// Commands for the controllers of ur_robot_driver (Assist -> ROS only)
// ---------------------------------------------------------------------------

// forward_position_controller: the 6 joint positions (rad), in the kinematic order of the
// Assist models, which is also the order of the "joints" parameter of the controller
static void toUrJointPositions(const assist::robot::RobotJoints & d_flow, std_msgs::msg::Float64MultiArray & d_ros) {
    d_ros.data.resize(d_flow.size());
    for (unsigned i = 0; i < d_flow.size(); i++) d_ros.data[i] = d_flow[i];
}

// joint_trajectory_controller: a single target point reached in UR_TRAJECTORY_DURATION seconds,
// the controller interpolates the motion and applies the speed slider of the teach pendant
static constexpr double UR_TRAJECTORY_DURATION = 5.0;

static void toUrJointTrajectory(const assist::robot::RobotJoints & d_flow, trajectory_msgs::msg::JointTrajectory & d_ros) {
    d_ros.joint_names.clear();
    for (unsigned j = 0; j < 6; j++) d_ros.joint_names.push_back(UR_JOINT_NAMES[j]);

    d_ros.points.resize(1);
    auto & point = d_ros.points.front();
    point.positions.resize(6);
    for (unsigned j = 0; j < 6; j++) point.positions[j] = j < d_flow.size() ? d_flow[j] : 0.0;
    point.time_from_start.sec = static_cast<int32_t>(UR_TRAJECTORY_DURATION);
    point.time_from_start.nanosec = static_cast<uint32_t>((UR_TRAJECTORY_DURATION - point.time_from_start.sec) * 1e9);
}

// twist_controller: tool velocity [vx vy vz wx wy wz] expressed in the robot base frame,
// linear part in mm/s in Assist (converted to m/s for ROS), angular part in rad/s
static void toUrTwist(const Vec6d & d_flow, geometry_msgs::msg::TwistStamped & d_ros) {
    d_ros.header.frame_id = "base";
    d_ros.twist.linear.x = d_flow[0] * 0.001;
    d_ros.twist.linear.y = d_flow[1] * 0.001;
    d_ros.twist.linear.z = d_flow[2] * 0.001;
    d_ros.twist.angular.x = d_flow[3];
    d_ros.twist.angular.y = d_flow[4];
    d_ros.twist.angular.z = d_flow[5];
}

int regClassBasicTypesRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
.add<assist::robot::transform::RobotTransform,assist_robot_msgs::msg::TransformScaled>("assist_robot_msgs/msg/TransformScaled")
.add<assist::robot::RobotJoints, sensor_msgs::msg::JointState>("sensor_msgs/msg/JointState")
.add_publisher<assist::robot::RobotJoints, std_msgs::msg::Float64MultiArray>(&toUrJointPositions)
.add_publisher<assist::robot::RobotJoints, trajectory_msgs::msg::JointTrajectory>(&toUrJointTrajectory)
.add_publisher<Vec6d, geometry_msgs::msg::TwistStamped>(&toUrTwist)
;



}
