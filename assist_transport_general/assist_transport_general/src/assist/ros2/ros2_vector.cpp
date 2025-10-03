#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sensor_msgs//msg/joint_state.hpp>
#include <assist/core/type/Vec.h>
#include <assist/core/type/vector.h>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <assist/core/type/RigidTypes.h>
#include <assist/ros2/Ros2Transport.h>
#include <assist/core/factory/TypeConvFactory.h>

namespace assist::ros2::transport {

typedef int32_t Index;

template<>
void fromRos2(std::vector<Rigid> & d,const geometry_msgs::msg::PoseArray & msg) {
    d.clear();
    for (unsigned i = 0; i < msg.poses.size(); i++) {
        Rigid d_element ;
        d_element.getCenter() = Vec3d(msg.poses[i].position.x,msg.poses[i].position.y,msg.poses[i].position.z);
        d_element.getOrientation() = Quat(msg.poses[i].orientation.x, msg.poses[i].orientation.y,
                                          msg.poses[i].orientation.z, msg.poses[i].orientation.w);
        d.push_back(d_element);
    }
}

template<>
void toRos2(const std::vector<Rigid> & d,geometry_msgs::msg::PoseArray & msg) {
    msg.poses.clear();
    for (unsigned i = 0; i < d.size(); i++) {
        geometry_msgs::msg::PoseArray::_poses_type::value_type P;
        P.position.set__x(d[i][0]).set__y(d[i][1]).set__z(d[i][2]);
        P.orientation.set__x(d[i][3]).set__y(d[i][4]).set__z(d[i][5]).set__w(d[i][6]);
        msg.poses.push_back(P);
    }
}

//template<>
//void fromRos2(std::vector<double> & d_flow, const sensor_msgs::msg::JointState & d_ros) {
//    d_flow.clear();
//    for (unsigned i=0; i < d_ros.position.size(); i++)
//        d_flow.push_back(d_ros.position[i]);
//}

//template<>
//void toRos2(const std::vector<double> & d_flow, sensor_msgs::msg::JointState & d_ros) {

//    for (unsigned i=0;i<d_flow.size();i++){
//        d_ros.name.push_back("joint_a" + std::to_string(i));
//        d_ros.position.push_back(d_flow[i]);
//    }
//}

template<>
void fromRos2(std::vector<double> & d_flow, const std_msgs::msg::Float64MultiArray & d_ros) {
    d_flow.clear();
    for (unsigned i=0; i < d_ros.data.size(); i++)
        d_flow.push_back(d_ros.data[i]);
}

template<>
void toRos2(const std::vector<double> & d_flow, std_msgs::msg::Float64MultiArray & d_ros) {
    d_ros.data.clear();
    for (unsigned i=0;i<d_flow.size();i++){
        //d_ros.name.push_back("joint_a" + std::to_string(i));
        d_ros.data.push_back(d_flow[i]);
    }
}

template<>
void fromRos2(std::vector<Index> & d_flow, const std_msgs::msg::Int32MultiArray & d_ros) {
    d_flow.clear();
    for (unsigned i=0; i < d_ros.data.size(); i++)
        d_flow.push_back(d_ros.data[i]);
}

template<>
void toRos2(const std::vector<Index> & d_flow, std_msgs::msg::Int32MultiArray & d_ros) {
//    d_ros
    for (unsigned i=0;i<d_flow.size();i++){
        d_ros.data.push_back(d_flow[i]);
    }
}


template<>
void fromRos2(std::vector<unsigned> & d_flow, const std_msgs::msg::Int32MultiArray & d_ros) {
    d_flow.clear();
    for (unsigned i=0; i < d_ros.data.size(); i++)
        d_flow.push_back(d_ros.data[i]);
}

template<>
void toRos2(const std::vector<unsigned> & d_flow, std_msgs::msg::Int32MultiArray & d_ros) {
//    d_ros
    for (unsigned i=0;i<d_flow.size();i++){
        d_ros.data.push_back(d_flow[i]);
    }
}

template<>
void toRos2(const Vec<6,double> & vec, std_msgs::msg::Float64MultiArray & d_ros) {
    d_ros.data.clear();
    for (unsigned i=0;i<6;i++){
        d_ros.data.push_back(vec[i]);
    }
}


//template<>
//void fromRos2(core::vector<Vec3d> & d,const geometry_msgs::msg::PoseArray & msg) {
//    fromRos2<std::vector<Vec3d>,geometry_msgs::msg::PoseArray>(d,msg);
//}
//
//template<>
//void toRos2(const core::vector<Vec3d> & d,geometry_msgs::msg::PoseArray & msg) {
//    toRos2<std::vector<Vec3d>,geometry_msgs::msg::PoseArray>(d,msg);

//}

//template<>
//void fromRos2(std::vector<Rigid> & d,const geometry_msgs::msg::PoseArray & msg) {
//    fromRos2<std::vector<Rigid>,geometry_msgs::msg::PoseArray>(d,msg);

//}

//template<>
//void toRos2(const std::vector<Rigid> & d,geometry_msgs::msg::PoseArray & msg) {
//    toRos2<std::vector<Rigid>,geometry_msgs::msg::PoseArray>(d,msg);
//}

template<>
void fromRos2(std::vector<Vec3d> & d,const sensor_msgs::msg::PointCloud & msg) {

    d.resize(msg.points.size());
    for (unsigned i = 0; i < msg.points.size(); i++)
        d[i] = Vec3d(msg.points[i].x, msg.points[i].y, msg.points[i].z) ;
}

template<>
void toRos2(const std::vector<Vec3d> & d,sensor_msgs::msg::PointCloud & msg) {

    msg.points.clear();
    for (unsigned i = 0; i < d.size(); i++)
    {
        sensor_msgs::msg::PointCloud::_points_type::value_type P;
        P.set__x(d[i][0] ).set__y(d[i][1] ).set__z(d[i][2] );
        msg.points.push_back(P);
    }
}

template<>
void fromRos2(std::vector<Vec2i> & d,const std_msgs::msg::Int32MultiArray & msg) {
    if(msg.data.size()%2 == 0)
    {
        d.resize(msg.data.size()/2);
        for (unsigned i = 0; i < msg.data.size()/2; i++)
        d[i] = Vec2i(msg.data[2*i], msg.data[2*i+1]);
    }

}

template<>
void toRos2(const std::vector<Vec2i> & d,std_msgs::msg::Int32MultiArray & msg) {

    msg.data.clear();
    for (unsigned i = 0; i < d.size(); i++)
    {
        msg.data.push_back(d[i][0]);
        msg.data.push_back(d[i][1]);
    }
}

int regClassVectorRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
.add<std::vector<Vec3d>, sensor_msgs::msg::PointCloud>("sensor_msgs/msg/PointCloud")
.add<std::vector<Vec2i>, std_msgs::msg::Int32MultiArray>("std_msgs::msg::Int32MultiArray")
.add<std::vector<Rigid3dTypes>, geometry_msgs::msg::PoseArray>("geometry_msgs/msg/PoseArray")
//.add<std::vector<double>, sensor_msgs::msg::JointState>("sensor_msgs/msg/JointState")
.add<std::vector<double>, std_msgs::msg::Float64MultiArray>("std_msgs/msg/Float64MultiArray")
.add<std::vector<Index>, std_msgs::msg::Int32MultiArray>("std_msgs/msg/Int32MultiArray")
.add<std::vector<unsigned>, std_msgs::msg::Int32MultiArray>("std_msgs/msg/Int32MultiArray")
//.add<Vec<6,double>, std_msgs::msg::Float64MultiArray>("std_msgs/msg/Float64MultiArray")

;

}


