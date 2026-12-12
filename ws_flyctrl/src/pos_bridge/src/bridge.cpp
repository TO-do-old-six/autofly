#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

ros::Publisher pose_pub;

void cmdCallback(const quadrotor_msgs::PositionCommand::ConstPtr& msg)
{
    geometry_msgs::PoseStamped pose;
    pose.header.stamp = ros::Time::now();
    pose.header.frame_id = "map";

    // 位置转发
    pose.pose.position.x = msg->position.x;
    pose.pose.position.y = msg->position.y;
    pose.pose.position.z = msg->position.z;

    // 偏航角转四元数
    tf2::Quaternion q;
    q.setRPY(0, 0, msg->yaw);
    pose.pose.orientation = tf2::toMsg(q);

    pose_pub.publish(pose);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "pose_bridge");
    ros::NodeHandle nh;

    pose_pub = nh.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 10);
    ros::Subscriber sub = nh.subscribe("/planning/pos_cmd", 10, cmdCallback);

    ROS_INFO("✅ C++ 桥接启动成功：/planning/pos_cmd → 飞控");
    ros::spin();

    return 0;
}

