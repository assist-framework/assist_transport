#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <assist_transport_sofa_msgs/srv/int.hpp>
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

namespace assist::ros2::transport {

//Vec3
template<>
void fromRos2(sofa::type::Vec3 & d_sofa, const geometry_msgs::msg::Point  & msg) {
    Vec3d d_flow;
    fromRos2(d_flow,msg);

    d_sofa.clear();
    d_sofa = sofa::type::Vector3(d_flow.data());
}

template<>
void toRos2(const sofa::type::Vec3 & d_sofa, geometry_msgs::msg::Point  & msg) {
    Vec3d d_flow;

    d_flow.clear();
    d_flow = Vec3d(d_sofa.data());

    toRos2(d_flow,msg);
}

//Vec3 vectors
template<>
void fromRos2(sofa::type::vector<sofa::type::Vec3> & d_sofa, const sensor_msgs::msg::PointCloud & msg) {
    std::vector<Vec3d> d_flow;
    fromRos2(d_flow,msg);
    d_sofa.clear();
    for (unsigned i=0;i<d_flow.size();i++)
        d_sofa.push_back(sofa::type::Vector3(d_flow[i].data()));
}

template<>
void toRos2(const sofa::type::vector<sofa::type::Vec3> & d_sofa, sensor_msgs::msg::PointCloud & msg) {
    std::vector<Vec3d> d_flow;
    for (unsigned i=0;i<d_sofa.size();i++)
        d_flow.push_back(Vec3d(d_sofa[i].data()));
    toRos2(d_flow,msg);
}

//Rigid
typedef sofa::defaulttype::RigidDeriv<3,double> RigidDeriv3d;
typedef core::Rigid<3,double> Rigid3dTypes;
template<>
void fromRos2(RigidDeriv3d & d_sofa, const geometry_msgs::msg::Pose & msg) {
    Rigid3dTypes d_flow;
    fromRos2(d_flow,msg);

    d_sofa[0] = d_flow[0];
    d_sofa[1] = d_flow[1];
    d_sofa[2] = d_flow[2];
    d_sofa[3] = d_flow[3];
    d_sofa[4] = d_flow[4];
    d_sofa[5] = d_flow[5];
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

//Rigid vectors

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
int regClassSofaRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
.add<sofa::type::Vec3, geometry_msgs::msg::Point>("geometry_msgs/msg/Point")
.add<sofa::type::vector<sofa::type::Vec3>, sensor_msgs::msg::PointCloud>("sensor_msgs/msg/PointCloud")
.add<RigidDeriv3d, geometry_msgs::msg::Pose>("geometry_msgs/msg/Pose_Rigid3d")
.add<sofa::type::vector<RigidDeriv3d>, geometry_msgs::msg::PoseArray>("geometry_msgs/msg/PoseArray")

;
}

