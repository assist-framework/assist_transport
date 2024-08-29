//#include <std_msgs/msg/int32.hpp>
//#include <std_msgs/msg/int32_multi_array.hpp>
//#include <std_msgs/msg/u_int32.hpp>
//#include <std_msgs/msg/float64.hpp>
//#include <std_msgs/msg/float64_multi_array.hpp>
//#include <std_msgs/msg/string.hpp>
//#include <std_msgs/msg/bool.hpp>
//#include <assist_transport_general_msgs/srv/int.hpp>
//#include <assist/ros2/Ros2Transport.h>

//namespace assist::ros2::transport {

//template<>
//void fromRos2(int & d,const std_msgs::msg::Int32 & msg) { d = msg.data; }

//template<>
//void toRos2(const int & d,std_msgs::msg::Int32 & msg) { msg.data = d;}


//template<>
//void fromRos2(bool & d,const std_msgs::msg::Bool & msg) { d = msg.data; }

//template<>
//void toRos2(const bool & d,std_msgs::msg::Bool & msg) { msg.data = d;}


//template<>
//void fromRos2(unsigned int & d,const std_msgs::msg::UInt32 & msg) { d = msg.data; }

//template<>
//void toRos2(const unsigned int & d,std_msgs::msg::UInt32 & msg) { msg.data = d;}


//template<>
//void fromRos2(double & d,const std_msgs::msg::Float64 & msg) { d = msg.data; }

//template<>
//void toRos2(const double & d,std_msgs::msg::Float64 & msg) { msg.data = d;}

//template<>
//void fromRos2(std::string & d,const std_msgs::msg::String & msg) { d = msg.data; }

//template<>
//void toRos2(const std::string & d,std_msgs::msg::String & msg) { msg.data = d; }




//template<>
//void fromRos2(int & d,const std_msgs::msg::Bool & msg) { d = msg.data; }

//template<>
//void toRos2(const int & d,std_msgs::msg::Bool & msg) { msg.data = d;}




//template<>
//void fromRos2(int & d,const assist_transport_general_msgs::srv::Int::Response & msg) {
//    d = msg.val;
//}

//template<>
//void toRos2(const int & d,assist_transport_general_msgs::srv::Int::Response & msg) {
//    msg.val = d;
//}



//int regClassBasicTypesRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
//.add<int,std_msgs::msg::Int32>("std_msgs/msg/Int32")
//.add<unsigned,std_msgs::msg::UInt32>("std_msgs/msg/UInt32")
//.add<double,std_msgs::msg::Float64>("std_msgs/msg/Float64")
//.add<std::string, std_msgs::msg::String>("std_msgs/msg/String")
//.add<bool,std_msgs::msg::Bool>("std_msgs/msg/Bool");

//int regClassServiceRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
//.add_service<int,assist_transport_general_msgs::srv::Int>("assist_transport_general_msgs::srv::Int")
//;

////int regClassBasicTypesRos2_service = assist::ros2::FactoryServiceRos2::RegisterClass()
////.add<int,assist_transport_general_msgs::srv::Int>("assist_transport_general_msgs/srv/Int32");


////int reg_ros2 = core::TypeConvFactory::RegisterConversion("Ros2 general")
////.add<int,AssistPublisher>([](const int * in,AssistPublisher * out) {
////    std_msgs::msg::Int32 & msg = out->getMessage<std_msgs::msg::Int32>();
////    msg.data = *in;
////})

////.add<AssistSuscriber,int>([](const AssistSuscriber * in,int * out) {
////    const std_msgs::msg::Int32 & msg = in->getMessage<std_msgs::msg::Int32>();
////    *out = msg.data;
////})

////;


//}


