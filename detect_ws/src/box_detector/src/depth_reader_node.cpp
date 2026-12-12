#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <opencv2/highgui/highgui.hpp>

using namespace cv;
using namespace std;

// 相机内参
float fx = 0, fy = 0, cx = 0, cy = 0;
bool got_camera_info = false;

// 接收相机内参
void cameraInfoCb(const sensor_msgs::CameraInfoConstPtr& msg)
{
    fx = msg->K[0];
    fy = msg->K[4];
    cx = msg->K[2];
    cy = msg->K[5];
    got_camera_info = true;
    ROS_INFO("get_the_cam_info:fx=%.1f, fy=%.1f, cx=%.1f, cy=%.1f", fx, fy, cx, cy);
}

// 接收深度图
void depthCb(const sensor_msgs::ImageConstPtr& msg)
{
    // 深度图格式：16UC1，单位毫米
    Mat depth = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::TYPE_16UC1)->image;
    
    // 取画面中心点深度
    int u = depth.cols / 2;
    int v = depth.rows / 2;
    uint16_t d_mm = depth.at<uint16_t>(v, u);
    float d_m = d_mm / 1000.0f;  // 转米

    if(d_mm > 0)
        ROS_INFO("center_dep:%.2f meter", d_m);
    else
        ROS_INFO("no deep");
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "depth_reader_node");
    ros::NodeHandle nh;

    image_transport::ImageTransport it(nh);
    image_transport::Subscriber sub_depth = it.subscribe(
        "/camera/aligned_depth_to_color/image_raw", 1, depthCb);

    ros::Subscriber sub_info = nh.subscribe(
        "/camera/color/camera_info", 1, cameraInfoCb);

    ros::spin();
    return 0;
}

