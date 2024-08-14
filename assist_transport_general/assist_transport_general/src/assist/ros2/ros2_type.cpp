//#include <std_msgs/msg/int32.hpp>
//#include <std_msgs/msg/int32_multi_array.hpp>
//#include <std_msgs/msg/u_int32.hpp>
//#include <std_msgs/msg/float64.hpp>
//#include <std_msgs/msg/float64_multi_array.hpp>
//#include <std_msgs/msg/string.hpp>
//#include <geometry_msgs/msg/point.hpp>
//#include <geometry_msgs/msg/pose.hpp>
//#include <geometry_msgs/msg/twist_stamped.hpp>
//#include <geometry_msgs/msg/transform.hpp>
//#include <geometry_msgs/msg/transform_stamped.hpp>
//#include <geometry_msgs/msg/pose_array.hpp>
//#include <geometry_msgs/msg/pose_stamped.hpp>
//#include <geometry_msgs/msg/wrench_stamped.hpp>
//#include <sensor_msgs/msg/camera_info.hpp>
//#include <sensor_msgs//msg/joint_state.hpp>
//#include <trajectory_msgs/msg/joint_trajectory.hpp>
//#include <assist/core/type/Vec.h>
//#include <assist/core/type/RigidTypes.h>
//#include <assist/ros2/Ros2Transport.h>
//#include <assist/core/factory/TypeConvFactory.h>

//namespace assist::ros2::transport {

//template<>
//void fromRos2(Vec3d & d,const geometry_msgs::msg::Point & msg) {
//    d.clear();
//    d[0] = msg.x;
//    d[1] = msg.y;
//    d[2] = msg.z;
//}

//template<>
//void toRos2(const Vec3d & d, geometry_msgs::msg::Point & msg) {
//     msg.set__x(d[0]).set__y(d[1]).set__z(d[2]);
//}



//template<>
//void fromRos2(Vec3d & d,const geometry_msgs::msg::Pose & msg) {
//    d.clear();
//    d[0] = msg.position.x;
//    d[1] = msg.position.y;
//    d[2] = msg.position.z;
//}
//template<>
//void toRos2(const Vec3d & d, geometry_msgs::msg::Pose & msg) {
//    msg.position.x = d[0];
//    msg.position.y = d[1];
//    msg.position.z = d[2];
//}

//template<>
//void fromRos2(Vec<6,double> & vec, const sensor_msgs::msg::JointState & msg) {
//    sensor_msgs::msg::JointState msg_tmp = msg; //needed to resize, crashing otherwise, how to do cleaner?
//    msg_tmp.position.resize(6);
//    for (unsigned i=0;i<6;i++) {
//        vec[i] = msg_tmp.position[i];//msg.position[i];
//    }
//}

////template<>
////void toRos2(const Vec<6,double> & vec, sensor_msgs::msg::JointState & msg) {
////    msg.position.resize(6);
////    for (unsigned i=0;i<6;i++) {
////        msg.position[i] = vec[i];
////    }
////}


////template<>
////void fromRos2(Rigid3dTypes & rigid,const geometry_msgs::msg::Pose & msg) {
////    Vector3 center(msg.position.x, msg.position.y, msg.position.z);
////    Quat orientation(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w);
////    rigid.getCenter() = center;
////    rigid.getOrientation() = orientation;

////}

////template<>
////void toRos2(const Rigid3dTypes & rigid, geometry_msgs::msg::Pose & msg) {

////    msg.position.set__x(rigid.getCenter().x());
////    msg.position.set__y(rigid.getCenter().y());
////    msg.position.set__z(rigid.getCenter().z());
////    msg.orientation.set__x(rigid.getOrientation().at(0));
////    msg.orientation.set__y(rigid.getOrientation().at(1));
////    msg.orientation.set__z(rigid.getOrientation().at(2));
////    msg.orientation.set__w(rigid.getOrientation().at(3));
////}

//template<>
//void fromRos2(Rigid3dTypes & rigid,const geometry_msgs::msg::PoseStamped & msg) {
//    Vector3 center(msg.pose.position.x, msg.pose.position.y, msg.pose.position.z);
//    Quat orientation(msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w);
//    rigid.getCenter() = center;
//    rigid.getOrientation() = orientation;

//}

//template<>
//void toRos2(const Rigid3dTypes & rigid, geometry_msgs::msg::PoseStamped & msg) {
//    msg.header.set__frame_id("base_link");
//    msg.pose.position.set__x(rigid.getCenter().x());
//    msg.pose.position.set__y(rigid.getCenter().y());
//    msg.pose.position.set__z(rigid.getCenter().z());
//    msg.pose.orientation.set__x(rigid.getOrientation().at(0));
//    msg.pose.orientation.set__y(rigid.getOrientation().at(1));
//    msg.pose.orientation.set__z(rigid.getOrientation().at(2));
//    msg.pose.orientation.set__w(rigid.getOrientation().at(3));
//}

////template<>
////void toRos2(const Vec<6,double> & vec, trajectory_msgs::msg::JointTrajectory & msg) {
////    trajectory_msgs::msg::JointTrajectoryPoint point;
////    for (unsigned i=0;i<6;i++) {
////        point.positions[i] = vec[i];
////    }
////}



//int regClassTypesRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
//.add<Vec3d, geometry_msgs::msg::Point>("geometry_msgs/msg/Point")
//.add<Vec3d, geometry_msgs::msg::Pose>("geometry_msgs/msg/Pose")
////.add<Vec<6,double>, sensor_msgs::msg::JointState>("sensor_msgs/msg/JointState")
////.add<Vec<6,double>, trajectory_msgs::msg::JointTrajectory>("trajectory_msgs/msg/JointTrajectory")
////.add<Rigid3dTypes, geometry_msgs::msg::Pose>("geometry_msgs/msg/Pose_Rigid3d")
//.add<Rigid3dTypes, geometry_msgs::msg::PoseStamped>("geometry_msgs/msg/PoseStamped_Rigid3d")
//;

//}


