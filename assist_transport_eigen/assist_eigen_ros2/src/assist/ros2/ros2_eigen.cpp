#include <assist/ros2/Ros2Transport.h>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <opencv2/opencv.hpp>
#include <Eigen/Core>
//#include <assist_eigen_msgs/srv/eigenxd.hpp>
#include <assist_eigen_msgs/srv/eigen_xd.hpp>
#include <image_transport/image_transport.hpp>
#include <assist/core/factory/TypeConvFactory.h>
#include <sensor_msgs/msg/image.hpp>


namespace assist::ros2::transport
{


//template<>
//void fromRos2(Eigen::VectorXd &vector, const std_msgs::msg::Float64MultiArray &msg)
//{
//	vector.resize(msg.data.size());
//	for(unsigned i =0; i<vector.size(); ++i)
//	{
//		vector[i] = msg.data[i];
//	}
//}


//template<>
//void toRos2(const Eigen::VectorXd  &vector, std_msgs::msg::Float64MultiArray &msg)
//{
//	msg.data.resize(vector.size());
//	for(unsigned i =0; i<vector.size(); ++i)
//	{
//		msg.data[i] = vector[i];
//	}


//}


//int regClassEigenRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
//    .add<Eigen::VectorXd, std_msgs::msg::Float64MultiArray>("Eigen::VectorXd");




//template<>
//void fromRos2(Eigen::VectorXd  &vector,const assist_eigen_msgs::srv::EigenXd::Response & msg) {

//	vector.resize(msg.val.data.size());
//	for(unsigned i =0; i<vector.size(); ++i)
//	{
//		vector[i] = msg.val.data[i];
//	}
//}

//template<>
//void toRos2(const Eigen::VectorXd  &vector,assist_eigen_msgs::srv::EigenXd::Response & msg) {
//	msg.val.data.resize(vector.size());
//	for(unsigned i =0; i<vector.size(); ++i)
//	{
//		msg.val.data[i]  = vector[i];
//	}

//}

//int assist_eigen_msgs_service = assist::ros2::FactoryServiceRos2::RegisterClass()
//		.add< Eigen::VectorXd ,assist_eigen_msgs::srv::EigenXd>("assist_eigen_msgs/srv/VectorXd");



}
