#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <assist_transport_sofa_msgs/srv/int.hpp>
#include <assist/ros2/Ros2Transport.h>
#include <sensor_msgs/msg/point_cloud.hpp>

//#include <assist/sofa/fromRos2Data.h>
#include <assist/core/model/TaskPolicy.h>
#include <assist/core/ObjectFactory.h>
#include <assist/core/type/RigidTypes.h>
//#include <sofa/core/topology/BaseTopology.h>
#include <assist/core/type/vector.h>
#include <sofa/type/vector.h>
#include <sofa/type/Vec.h>

namespace assist::ros2::transport {

template<>
void fromRos2(sofa::type::vector<sofa::type::Vec3> & d_sofa, const sensor_msgs::msg::PointCloud & msg) {
    std::vector<Vec3d> d_flow;
    fromRos2(d_flow,msg);
    d_sofa.clear();
    for (unsigned i=0;i<d_flow.size();i++)
        d_sofa.push_back(sofa::type::Vector3(d_flow[i].data()));

    d_flow.clear();
    for (unsigned i=0;i<d_sofa.size();i++)
    {
        d_flow.push_back(Vec3d(d_sofa[i].data()));
    }

}

template<>
void toRos2(const sofa::type::vector<sofa::type::Vec3> & d_sofa, sensor_msgs::msg::PointCloud & msg) {
    std::vector<Vec3d> d_flow;
    for (unsigned i=0;i<d_sofa.size();i++)
    {
        d_flow.push_back(Vec3d(d_sofa[i].data()));
    }
    toRos2(d_flow,msg);
}

int regClassSofaRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
.add<sofa::type::vector<sofa::type::Vec3>, sensor_msgs::msg::PointCloud>("sensor_msgs/msg/PointCloud")
;
}

