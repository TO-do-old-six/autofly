#include <ros/ros.h>
#include <quadrotor_msgs/PositionCommand.h>

// 【关键修复 1】从编译源头彻底掐断 V2 协议，强制走 V1
#define MAVLINK_NO_V2  
#include <mavlink.h> 

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <errno.h>

std::string SERIAL_PORT = "/dev/ttyUSB0";
int BAUD_RATE = 57600;
std::string EGO_TOPIC = "/planning/pos_cmd";

class EgoToPx4Bridge {
public:
    EgoToPx4Bridge(ros::NodeHandle& nh) {
        fd_ = open_port(SERIAL_PORT.c_str(), BAUD_RATE);
        if (fd_ < 0) {
            ROS_ERROR("Cannot open serial port: %s", SERIAL_PORT.c_str());
            ros::shutdown();
            return;
        }
        ROS_INFO("Serial port opened successfully in BLOCKING mode!");
        
        sub_ = nh.subscribe(EGO_TOPIC, 10, &EgoToPx4Bridge::cmd_callback, this);
        has_data_ = false;
    }

    ~EgoToPx4Bridge() { if (fd_ >= 0) close(fd_); }

    void run() {
        ros::Rate rate(10); 
        uint8_t buf[MAVLINK_MAX_PACKET_LEN];
        int heartbeat_counter = 0;

        while (ros::ok()) {
            
            // --- 发送心跳包 ---
            heartbeat_counter++;
            if (heartbeat_counter >= 10) {
                heartbeat_counter = 0;
                mavlink_message_t hb_msg;
                
                mavlink_msg_heartbeat_pack(
                    1, 1, &hb_msg,
                    MAV_TYPE_ONBOARD_CONTROLLER,
                    MAV_AUTOPILOT_INVALID,
                    MAV_MODE_PREFLIGHT,
                    0,
                    MAV_STATE_ACTIVE
                );
                
                uint16_t hb_len = mavlink_msg_to_send_buffer(buf, &hb_msg);
                safe_write(buf, hb_len); // 使用安全写入
            }

            // --- 发送位置控制指令 ---
            if (has_data_) {
                float px = cmd_.position.x;
                float py = -cmd_.position.y;  
                float pz = -cmd_.position.z;  

                float vx = cmd_.velocity.x;
                float vy = -cmd_.velocity.y;  
                float vz = -cmd_.velocity.z;  

                // 掩码：使能位置、速度；忽略加速度、力和偏航
                uint16_t type_mask = 4032; 

                mavlink_message_t msg;
                mavlink_msg_set_position_target_local_ned_pack(
                    1, 1, &msg, 0, 1, 1, MAV_FRAME_LOCAL_NED, type_mask,
                    px, py, pz, 
                    vx, vy, vz, 
                    0, 0, 0, 0, 0
                );

                uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
                safe_write(buf, len); // 使用安全写入
            }
            
            ros::spinOnce();
            rate.sleep();
        }
    }

private:
    void cmd_callback(const quadrotor_msgs::PositionCommand::ConstPtr& msg) {
        cmd_ = *msg;
        has_data_ = true;
    }

    // 【关键修复 2】安全的阻塞写入函数
    void safe_write(uint8_t* buf, uint16_t len) {
        int bytes_written = 0;
        int total_written = 0;
        // 死循环，直到所有字节都真正发出去才返回！
        while (total_written < len) {
            bytes_written = write(fd_, buf + total_written, len - total_written);
            
            if (bytes_written < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    // 如果提示资源不可用，稍微等一下继续写
                    usleep(1000); 
                    continue;
                } else {
                    // 真正的硬件错误才报错退出
                    ROS_ERROR("Serial write error!");
                    break;
                }
            }
            total_written += bytes_written;
        }
    }

    int open_port(const char* port, int baud) {
        // 用 O_NDELAY 防止 open 卡死
        int fd = open(port, O_RDWR | O_NOCTTY | O_NDELAY);
        if (fd < 0) return -1;
        
        struct termios opt;
        tcgetattr(fd, &opt);
        cfsetispeed(&opt, baud == 115200 ? B115200 : B57600);
        cfsetospeed(&opt, baud == 115200 ? B115200 : B57600);
        opt.c_cflag |= (CLOCAL | CREAD | CS8);
        opt.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
        opt.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
        opt.c_oflag &= ~OPOST;
        tcsetattr(fd, TCSANOW, &opt);

        // 【关键修复 3】配置完 termios 后，立刻用 fcntl 撤销 O_NDELAY，强行改为阻塞模式！
        int flags = fcntl(fd, F_GETFL, 0);
        flags &= ~O_NONBLOCK; // 剥离非阻塞标志
        fcntl(fd, F_SETFL, flags);

        return fd;
    }

    int fd_;
    ros::Subscriber sub_;
    quadrotor_msgs::PositionCommand cmd_;
    bool has_data_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "ego2px4_offboard_cpp");
    ros::NodeHandle nh("~");
    nh.param<std::string>("serial_port", SERIAL_PORT, SERIAL_PORT);
    nh.param<int>("baud_rate", BAUD_RATE, BAUD_RATE);
    nh.param<std::string>("ego_topic", EGO_TOPIC, EGO_TOPIC);
    EgoToPx4Bridge bridge(nh);
    bridge.run();
    return 0;
}
