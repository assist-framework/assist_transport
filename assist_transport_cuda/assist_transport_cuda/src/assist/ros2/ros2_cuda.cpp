#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <assist_transport_cuda_msgs/srv/int.hpp>
#include <assist/ros2/Ros2Transport.h>
#include <geometry_msgs/msg/point.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>

//#include <assist/sofa/fromRos2Data.h>
#include <assist/core/model/TaskPolicy.h>
#include <assist/core/ObjectFactory.h>
#include <assist/core/type/RigidTypes.h>
//#include <sofa/core/topology/BaseTopology.h>
#include <assist/core/type/vector.h>
#include <sofa/defaulttype/RigidTypes.h>
#include <sofa/type/vector.h>
#include <sofa/type/Vec.h>
#include <sofa/type/Quat.h>
#include <sofa/gpu/cuda/CudaTypes.h>

namespace assist::ros2::transport {

//Vec3
template<>
void fromRos2(sofa::type::Vec3 & d, const geometry_msgs::msg::Point  & msg) {
    d.clear();
    d[0] = msg.x;
    d[1] = msg.y;
    d[2] = msg.z;
}

template<>
void toRos2(const sofa::type::Vec3 & d, geometry_msgs::msg::Point  & msg) {
    msg.set__x(d[0]).set__y(d[1]).set__z(d[2]);
}

//Vec3 vectors
template<>
void fromRos2(sofa::type::vector<sofa::type::Vec3> & d, const sensor_msgs::msg::PointCloud & msg) {
    d.resize(msg.points.size());
    for (unsigned i = 0; i < msg.points.size(); i++)
        d[i] = sofa::type::Vec3(msg.points[i].x, msg.points[i].y, msg.points[i].z) ;
}

template<>
void toRos2(const sofa::type::vector<sofa::type::Vec3> & d, sensor_msgs::msg::PointCloud & msg) {
    msg.points.clear();
    for (unsigned i = 0; i < d.size(); i++)
    {
        sensor_msgs::msg::PointCloud::_points_type::value_type P;
        P.set__x(d[i][0] ).set__y(d[i][1] ).set__z(d[i][2] );
        msg.points.push_back(P);
    }
}

//Vec3 cuda vectors
template<>
void fromRos2(sofa::gpu::cuda::CudaVector<sofa::type::Vec3f> & d, const sensor_msgs::msg::PointCloud & msg) {
    d.resize(msg.points.size());
    for (unsigned i = 0; i < msg.points.size(); i++)
        d[i] = sofa::type::Vec3f(msg.points[i].x, msg.points[i].y, msg.points[i].z) ;
}

template<>
void toRos2(const sofa::gpu::cuda::CudaVector<sofa::type::Vec3f> & d, sensor_msgs::msg::PointCloud & msg) {
    msg.points.clear();
    for (unsigned i = 0; i < d.size(); i++)
    {
        sensor_msgs::msg::PointCloud::_points_type::value_type P;
        P.set__x(d[i][0] ).set__y(d[i][1] ).set__z(d[i][2] );
        msg.points.push_back(P);
    }
}

//RigidDeriv
typedef sofa::defaulttype::RigidDeriv<3,double> RigidDeriv3d;
typedef core::Rigid<3,double> Rigid3dTypes;
template<>
void fromRos2(RigidDeriv3d & rigid, const geometry_msgs::msg::Pose & msg) {
    //not sure about the orientation since msg.orientation is a quaternion and RigidDeriv orientation
    //is a vec3, but it was handled like this previously
    sofa::type::Vec3 center(msg.position.x, msg.position.y, msg.position.z);
    sofa::type::Vec3 orientation(msg.orientation.x, msg.orientation.y, msg.orientation.z);
    rigid.getVCenter() = center;
    rigid.getVOrientation() = orientation;
}

template<>
void toRos2(const RigidDeriv3d & d_sofa, geometry_msgs::msg::PoseArray & msg) {
    Rigid3dTypes d_flow;

    d_flow[0] = d_sofa[0];
    d_flow[1] = d_sofa[1];
    d_flow[2] = d_sofa[2];
    d_flow[3] = d_sofa[3];
    d_flow[4] = d_sofa[4];
    d_flow[5] = d_sofa[5];

    fromRos2(d_flow,msg);

}

//RigidDeriv vectors

void fromRos2(sofa::type::vector<RigidDeriv3d> & d_sofa, const geometry_msgs::msg::PoseArray & msg) {
    std::vector<Rigid3dTypes> d_flow;
    fromRos2(d_flow,msg);

    d_sofa.resize(d_flow.size());
    for (unsigned i=0;i<d_flow.size();i++)
    {
        d_sofa[i][0] = d_flow[i][0];
        d_sofa[i][1] = d_flow[i][1];
        d_sofa[i][2] = d_flow[i][2];
        d_sofa[i][3] = d_flow[i][3];
        d_sofa[i][4] = d_flow[i][4];
        d_sofa[i][5] = d_flow[i][5];
    }
}

template<>
void toRos2(const sofa::type::vector<RigidDeriv3d> & d_sofa, geometry_msgs::msg::Pose & msg) {
    std::vector<Rigid3dTypes> d_flow;

    d_flow.resize(d_sofa.size());
    for (unsigned i=0;i<d_sofa.size();i++)
    {
        d_flow[i][0] = d_sofa[i][0];
        d_flow[i][1] = d_sofa[i][1];
        d_flow[i][2] = d_sofa[i][2];
        d_flow[i][3] = d_sofa[i][3];
        d_flow[i][4] = d_sofa[i][4];
        d_flow[i][5] = d_sofa[i][5];
    }

    fromRos2(d_flow,msg);

}

//RigidCoord
typedef sofa::defaulttype::RigidCoord<3,double> RigidCoord3d;
template<>
void fromRos2(RigidCoord3d & rigid, const geometry_msgs::msg::Pose & msg) {
    sofa::type::Vec3 center(msg.position.x, msg.position.y, msg.position.z);
    sofa::type::Quat<double> orientation(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w);
    rigid.getCenter() = center;
    rigid.getOrientation() = orientation;
}

template<>
void toRos2(const RigidCoord3d & rigid, geometry_msgs::msg::Pose & msg) {
    msg.position.set__x(rigid.getCenter().x());
    msg.position.set__y(rigid.getCenter().y());
    msg.position.set__z(rigid.getCenter().z());
    msg.orientation.set__x(rigid.getOrientation()[0]);
    msg.orientation.set__y(rigid.getOrientation()[1]);
    msg.orientation.set__z(rigid.getOrientation()[2]);
    msg.orientation.set__w(rigid.getOrientation()[3]);

}

//RigidCoord vectors

void fromRos2(sofa::type::vector<RigidCoord3d> & d, const geometry_msgs::msg::PoseArray & msg) {
    d.clear();
    for (unsigned i = 0; i < msg.poses.size(); i++) {
        RigidCoord3d d_element ;
        d_element.getCenter() = sofa::type::Vec3(msg.poses[i].position.x,msg.poses[i].position.y,msg.poses[i].position.z);
        d_element.getOrientation() = sofa::type::Quat<double>(msg.poses[i].orientation.x, msg.poses[i].orientation.y,
                                          msg.poses[i].orientation.z, msg.poses[i].orientation.w);
        d.push_back(d_element);
    }
}

template<>
void toRos2(const sofa::type::vector<RigidCoord3d> & d, geometry_msgs::msg::PoseArray & msg) {
    msg.poses.clear();
    for (unsigned i = 0; i < d.size(); i++) {
        geometry_msgs::msg::PoseArray::_poses_type::value_type P;
        P.position.set__x(d[i][0]).set__y(d[i][1]).set__z(d[i][2]);
        P.orientation.set__x(d[i][3]).set__y(d[i][4]).set__z(d[i][5]).set__w(d[i][6]);
        msg.poses.push_back(P);
    }

}

////Vec3 cuda vectors
//template<>
//void fromRos2(sofa::gpu::cuda::CudaVector<sofa::type::Vec3f> & d, const sensor_msgs::msg::PointCloud & msg) {
//    d.resize(msg.points.size());
//    for (unsigned i = 0; i < msg.points.size(); i++)
//        d[i] = sofa::type::Vec3f(msg.points[i].x, msg.points[i].y, msg.points[i].z) ;
//}

//template<>
//void toRos2(const sofa::gpu::cuda::CudaVector<sofa::type::Vec3f> & d, sensor_msgs::msg::PointCloud & msg) {
//    msg.points.clear();
//    for (unsigned i = 0; i < d.size(); i++)
//    {
//        sensor_msgs::msg::PointCloud::_points_type::value_type P;
//        P.set__x(d[i][0] ).set__y(d[i][1] ).set__z(d[i][2] );
//        msg.points.push_back(P);
//    }
//}


int regClassSofaRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
.add<sofa::type::Vec3, geometry_msgs::msg::Point>("geometry_msgs/msg/Point")
.add<sofa::type::vector<sofa::type::Vec3>, sensor_msgs::msg::PointCloud>("sensor_msgs/msg/PointCloud")
.add<RigidDeriv3d, geometry_msgs::msg::Pose>("geometry_msgs/msg/Pose_RigidDeriv3d")
.add<sofa::type::vector<RigidDeriv3d>, geometry_msgs::msg::PoseArray>("geometry_msgs/msg/PoseArray")
.add<RigidCoord3d, geometry_msgs::msg::Pose>("geometry_msgs/msg/Pose_RigidCoord3d")
.add<sofa::type::vector<RigidCoord3d>, geometry_msgs::msg::PoseArray>("geometry_msgs/msg/Pose_RigidCoord3d_Array")
.add<sofa::gpu::cuda::CudaVector<sofa::type::Vec3f>, sensor_msgs::msg::PointCloud>("sensor_msgs/msg/PointCloud")
//.add<sofa::gpu::cuda::CudaVector<sofa::type::Vec3f>, sensor_msgs::msg::PointCloud>("sensor_msgs/msg/PointCloud")

;
}

