#include <rclcpp/rclcpp.hpp>
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <assist/ros2/Ros2Transport.h>
#include <assist/core/factory/TypeConvFactory.h>
#include <assist/image/data/ProjectionTypes.h>
#include <assist/opencv/data/OpenCVImageData.h>
#include <assist/ros2/Ros2Factory.h>

namespace cv {

/// Read from an input stream
    inline std::istream& operator >> ( std::istream& in, cv::Mat & /*v*/ ) { return in; }
}

namespace assist::ros2::transport {


template<>
void fromRos2(assist::opencv::OpenCVImageData &img, const sensor_msgs::msg::Image &msg)
{
    cv_bridge::CvImagePtr cv_ptr;
    try
    {
        cv_ptr = cv_bridge::toCvCopy(msg);
    } catch (cv_bridge::Exception &e)
    {
        std::cerr << "cv_bridge exception: " << e.what() << std::endl;
        std::cout << cv_ptr << std::endl;
    }
    if (not(msg.encoding.empty())){
        img.asCVMat() = cv_ptr->image;
    }
}


template<>
void toRos2(const assist::opencv::OpenCVImageData &img, sensor_msgs::msg::Image &msg)
{
    if (img.empty()) return;

    //    static unsigned framid=0;
    //    rclcpp::Clock clock;
    //    msg.header.frame_id=framid++;
    //    msg.header.stamp = clock.now();
    cv::Mat image = img.asCVMat();
    cv::Mat imgRGB;
    if (image.channels() == 1){
        cv_bridge::CvImage img_bridge = cv_bridge::CvImage(std_msgs::msg::Header(), "mono8", image);

        img_bridge.toImageMsg(msg);
    }
    else if (image.channels() == 3){
        cv_bridge::CvImage img_bridge = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", image);

        img_bridge.toImageMsg(msg);
    }
    else if (image.channels() == 4){
        cv::cvtColor(image, imgRGB, cv::COLOR_RGBA2RGB);

        cv_bridge::CvImage img_bridge = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", imgRGB);

        img_bridge.toImageMsg(msg);
    }
}

template<>
void fromRos2(assist::image::ProjectionMatrixData &projMat, const sensor_msgs::msg::CameraInfo &msg)
{
    assist::Mat3x4 P;
    for (unsigned i = 0; i < 3; i++)
    {
        for (unsigned j = 0; j < 4; j++)
        {
            P[i][j] = msg.p[i * 4 + j];
        }
    }
    projMat = assist::image::ProjectionMatrixData(P);
}

template<>
void toRos2(const assist::image::ProjectionMatrixData &projMat, sensor_msgs::msg::CameraInfo &msg)
{
    for (unsigned i = 0; i < 3; i++)
    {
        for (unsigned j = 0; j < 4; j++)
        {
            msg.p[i * 4 + j] = projMat.getMatrix()[i][j];
        }
    }

}

template<>
void fromRos2(Vec2u & d,const sensor_msgs::msg::CameraInfo & msg) {
    d[0] = msg.width;
    d[1] = msg.height;

}

template<>
void toRos2(const Vec2u & d,sensor_msgs::msg::CameraInfo & msg) {

     msg.width = d[0];
     msg.height = d[1];
}

template<>
void toRos2(const assist::image::BufferImageData &img, sensor_msgs::msg::Image &msg)
{
    if (img.empty()) return;

    msg.width=static_cast<unsigned int>(img.width());
    msg.height=static_cast<unsigned int>(img.height());
    msg.step=static_cast<unsigned int>(img.width()*img.channels());

//    std::vector<unsigned char> tabmsg;
//    const char* cstr = reinterpret_cast<const char*>(img.data());
//    std::cout<<img.width()*img.channels()*img.height() << std::endl;
//    for (size_t i=0; i<img.width()*img.channels()*img.height();i++)

//    {
        //value = std::strtoul(str, nullptr, 10); // base 10
//        tabmsg.push_back(cstr[i]);
//    }
    msg.data=img.dataVector(); //conversion d'un vec en unsigned int* je sais pas si ca passe
    //msg.data=img.data();

    if (img.channels()==3){
        msg.encoding="rgb8";
        //msg.encoding="brg8";

    }
    if (img.channels()==1){
        msg.encoding="mono8";
    }
}



int regClassCVRos2 = assist::ros2::transport::FactoryRos2::RegisterClass()
.add<assist::opencv::OpenCVImageData, sensor_msgs::msg::Image>("sensor_msgs/msg/Image")
.add<assist::image::ProjectionMatrixData, sensor_msgs::msg::CameraInfo>("sensor_msgs/msg/CameraInfo")
.add<Vec2u, sensor_msgs::msg::CameraInfo>("sensor_msgs/msg/CameraInfo")
.add<assist::image::BufferImageData, sensor_msgs::msg::Image>("sensor_msgs/msg/Image");


}
