#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <opencv2/highgui/highgui.hpp>

using namespace cv;
using namespace std;

// 仅处理RGB画面，100%稳定
void rgb_cb(const sensor_msgs::ImageConstPtr& msg)
{
    // 转图像
    Mat frame = cv_bridge::toCvShare(msg, "bgr8")->image;
    
    // 中心点
    int u = frame.cols / 2;
    int v = frame.rows / 2;
    
    // 画绿点
    circle(frame, Point(u, v), 10, Scalar(0, 255, 0), -1);
    
    // 必打印！
    ROS_INFO("✅ 画面正常 | 中心点：%d, %d", u, v);
    
    // 必显示窗口
    imshow("BOX", frame);
    waitKey(1);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "box3d_publisher");
    ros::NodeHandle nh;
    image_transport::ImageTransport it(nh);

    // 只订阅RGB（你之前测试是通的！）
    it.subscribe("/camera/color/image_raw", 10, rgb_cb);

    namedWindow("BOX");
    ros::spin();
    return 0;
}

