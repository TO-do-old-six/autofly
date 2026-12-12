#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Int32MultiArray.h>
#include <vector>
#include <algorithm>
#include <cmath>

using namespace cv;
using namespace std;

Mat g_depth;
ros::Publisher goal_pub;
ros::Publisher transformed_pub;

// 存储纸盒数据：u中心, v中心, x1, y1, x2, y2
int box_data[6] = {0};

// 相机内参
const float fx = 610.0f;
const float fy = 610.0f;
const float cx = 320.0f;
const float cy = 240.0f;

// ===================== 配置参数 =====================
const int FILTER_WINDOW = 5;          // 坐标滤波窗口
const int COLLECT_NUM = 5;             // 收集5条数据
const float STABLE_THRESHOLD = 0.05;   // 变化小于5cm算稳定
const float MIN_DEPTH = 0.05f;         // 最小有效深度
const float MAX_DEPTH = 5.0f;          // 最大有效深度

// ===================== 全局变量 =====================
vector<float> x_history, y_history, z_history;
vector<Point3f> stable_buffer;         // 稳定数据缓存
bool is_publish_stable = false;        // 发布标记


// 坐标系转换：相机系 → 机器人基坐标系（支持旋转+平移）
Point3f transformCameraToRobot(float cam_x, float cam_y, float cam_z)
{
    // ======================== 你只需要改这里 ========================
    // 相机 安装偏移（机器人坐标系下：前X，左Y，上Z）
    float Tx = 0.0f;   // 相机 向前 偏移
    float Ty = 0.0f;   // 相机 向左 偏移
    float Tz = 0.0f;  // 相机 高度（离地/底盘高度）

    // 相机 安装旋转（绕机器人轴旋转，单位：度）
    float roll  = 0.0f;   // 横滚：左右倾斜
    float pitch = 0.0f;  // 俯仰：相机朝下多少度（最常用！）
    float yaw   = 0.0f;   // 偏航：相机左右转头
    // ==============================================================

    // 角度转弧度（不用改）
    float r = roll  * M_PI / 180.0f;
    float p = pitch * M_PI / 180.0f;
    float y = yaw   * M_PI / 180.0f;

    float cr = cos(r); float sr = sin(r);
    float cp = cos(p); float sp = sin(p);
    float cy = cos(y); float sy = sin(y);

    // 旋转矩阵（相机 → 机器人）
    float x = cam_x * (cp*cy)                    + cam_y * (sr*sp*cy - cr*sy) + cam_z * (cr*sp*cy + sr*sy);
    float y = cam_x * (cp*sy)                    + cam_y * (sr*sp*sy + cr*cy) + cam_z * (cr*sp*sy - sr*cy);
    float z = cam_x * (-sp)                      + cam_y * (sr*cp)            + cam_z * (cr*cp);

    // 最终坐标 = 旋转后 + 平移
    float robot_x = x + Tx;
    float robot_y = y + Ty;
    float robot_z = z + Tz;

    return Point3f(robot_x, robot_y, robot_z);
}


// ===================== 深度中值计算 =====================
float getBoxDepthMedian(const Mat& depth_img, int x1, int y1, int x2, int y2) {
    Rect roi(x1, y1, x2 - x1, y2 - y1);
    roi = roi & Rect(0, 0, depth_img.cols, depth_img.rows);
    Mat depth_roi = depth_img(roi);

    vector<uint16_t> valid_depth;
    for (int i = 0; i < depth_roi.rows; i++) {
        for (int j = 0; j < depth_roi.cols; j++) {
            uint16_t d = depth_roi.at<uint16_t>(i, j);
            if (d > 50 && d < 5000) {
                valid_depth.push_back(d);
            }
        }
    }

    if (valid_depth.empty()) return 0.0f;
    sort(valid_depth.begin(), valid_depth.end());
    return valid_depth[valid_depth.size() / 2] / 1000.0f;
}

// ===================== 滑动平均滤波 =====================
float slidingAvg(float value, vector<float>& history) {
    history.push_back(value);
    if (history.size() > FILTER_WINDOW) {
        history.erase(history.begin());
    }
    float sum = 0.0f;
    for (float v : history) sum += v;
    return sum / history.size();
}

// ===================== 判断5条数据是否稳定 =====================
bool isDataStable(const vector<Point3f>& buffer) {
    if(buffer.size() != COLLECT_NUM) return false;

    vector<float> xs, ys, zs;
    for(auto p : buffer) {
        xs.push_back(p.x);
        ys.push_back(p.y);
        zs.push_back(p.z);
    }

    float dx = *max_element(xs.begin(), xs.end()) - *min_element(xs.begin(), xs.end());
    float dy = *max_element(ys.begin(), ys.end()) - *min_element(ys.begin(), ys.end());
    float dz = *max_element(zs.begin(), zs.end()) - *min_element(zs.begin(), zs.end());

    return (dx < STABLE_THRESHOLD) && (dy < STABLE_THRESHOLD) && (dz < STABLE_THRESHOLD);
}

void depthCallback(const sensor_msgs::ImageConstPtr& msg) {
    try { g_depth = cv_bridge::toCvShare(msg, "16UC1")->image; } catch (...) {}
}

void boxDataCallback(const std_msgs::Int32MultiArray::ConstPtr& msg) {
    // 防御：不足 6 个元素时直接忽略，避免越界读取
    if (msg->data.size() < 6) {
        ROS_WARN_THROTTLE(5.0, "/box_data 元素不足 6 个，忽略本帧");
        return;
    }
    for(int i=0; i<6; i++) box_data[i] = msg->data[i];
}

void imageCallback(const sensor_msgs::ImageConstPtr& msg) {
    try {
        Mat frame = cv_bridge::toCvShare(msg, "bgr8")->image;
        is_publish_stable = false;

        int u = box_data[0];
        int v = box_data[1];
        int x1 = box_data[2];
        int y1 = box_data[3];
        int x2 = box_data[4];
        int y2 = box_data[5];

        // 本帧没有检测结果：清空缓存，防止用陈旧坐标发布目标点
        if (u <= 0 || v <= 0) {
            stable_buffer.clear();
        }

        // 正常绘制框体（保证识别永远可见，不消失）
        if (u > 0 && v > 0 && !g_depth.empty()) {
            float z = getBoxDepthMedian(g_depth, x1, y1, x2, y2);
            
            if (z > MIN_DEPTH && z < MAX_DEPTH) {
                // 计算滤波坐标
                float x = (u - cx) * z / fx;
                float y = (v - cy) * z / fy;
                float x_smooth = slidingAvg(x, x_history);
                float y_smooth = slidingAvg(y, y_history);
                float z_smooth = slidingAvg(z, z_history);

                // 收集数据
                stable_buffer.push_back(Point3f(x_smooth, y_smooth, z_smooth));
                if(stable_buffer.size() > COLLECT_NUM){
                    stable_buffer.erase(stable_buffer.begin());
                }

                // 满5条判断稳定
                if(stable_buffer.size() == COLLECT_NUM && isDataStable(stable_buffer)){
                    // 稳定 → 发布1次
                    is_publish_stable = true;
                    ROS_INFO("[稳定✅] 发布3D坐标: x=%.2f y=%.2f z=%.2f", x_smooth, y_smooth, z_smooth);
                    
                    geometry_msgs::PoseStamped goal;
                    goal.header.frame_id = "map";
                    goal.header.stamp = ros::Time::now();
                    goal.pose.position.x = z_smooth;
                    goal.pose.position.y = -x_smooth;
                    goal.pose.position.z = 0.0;
                    goal.pose.orientation.w = 1.0;
                    goal_pub.publish(goal);
                    
                    Point3f robot_p = transformCameraToRobot(x_smooth, y_smooth, z_smooth);
			ROS_INFO("[转换✅] 机器人坐标: X=%.2f Y=%.2f Z=%.2f", robot_p.x, robot_p.y, robot_p.z);

			geometry_msgs::PoseStamped trans_pose;
			trans_pose.header.frame_id = "base_footprint";
			trans_pose.header.stamp = ros::Time::now();
			trans_pose.pose.position.x = robot_p.x;
			trans_pose.pose.position.y = robot_p.y;
			trans_pose.pose.position.z = robot_p.z;
			trans_pose.pose.orientation.w = 1.0;
			transformed_pub.publish(trans_pose);
                    // 发布后清空，重新收集
                    stable_buffer.clear();
                }

                // 实时打印坐标
                if(!is_publish_stable){
                    ROS_INFO("[收集%d/5] 坐标: x=%.2f y=%.2f z=%.2f", (int)stable_buffer.size(), x_smooth, y_smooth, z_smooth);
                }
            }
        }

        // 绘制框体：稳定发布=红框红点，平时=黄框绿点
        if (u > 0 && v > 0) {
            Scalar box_color = is_publish_stable ? Scalar(0, 0, 255) : Scalar(0, 255, 255);
            Scalar center_color = is_publish_stable ? Scalar(0, 0, 255) : Scalar(0, 255, 0);
            rectangle(frame, Point(x1, y1), Point(x2, y2), box_color, 2);
            circle(frame, Point(u, v), 10, center_color, -1);
        }

        imshow("camera", frame);
        waitKey(1);
    } catch (...) {}
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "display_image_node");
    ros::NodeHandle nh;
    image_transport::ImageTransport it(nh);

    goal_pub = nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal", 10);
    transformed_pub = nh.advertise<geometry_msgs::PoseStamped>("/transformed_pose", 10);
    
    image_transport::Subscriber sub_rgb = it.subscribe("/camera/color/image_raw", 1, imageCallback);
    // 【修复1】恢复你原本的正确深度话题！！！
    image_transport::Subscriber sub_depth = it.subscribe("/camera/aligned_depth_to_color/image_raw", 1, depthCallback);
    ros::Subscriber sub_box = nh.subscribe("/box_data", 10, boxDataCallback);

    ros::spin();
    return 0;
}
