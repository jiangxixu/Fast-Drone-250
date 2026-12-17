
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <cmath>

class SwarmFrameAdapter
{
public:
    SwarmFrameAdapter()
        : nh_(), pnh_("~"), y_offset_(0.0)
    {
    }

    // 初始化节点
    bool init()
    {
        // 读取本机相对于共享坐标系的 Y 偏移量
        // 使用必需参数，避免侧机忘记设置偏移量而错误使用 0
        if (!pnh_.getParam("y_offset", y_offset_))
        {
            ROS_FATAL("Missing required parameter: ~y_offset");
            return false;
        }

        if (!std::isfinite(y_offset_))
        {
            ROS_FATAL("Invalid y_offset: %f", y_offset_);
            return false;
        }

        // 1. 订阅本机 VINS 里程计
        odom_sub_ = nh_.subscribe<nav_msgs::Odometry>(
            "/vins_fusion/imu_propagate",
            100,
            &SwarmFrameAdapter::odomCallback,
            this,
            ros::TransportHints().tcpNoDelay()
        );

        // 2. 发布共享坐标系里程计
        swarm_odom_pub_ =
            nh_.advertise<nav_msgs::Odometry>(
                "/swarm/odom", 100
            );

        // 3. 订阅规划器输出的共享坐标指令
        swarm_cmd_sub_ =
            nh_.subscribe<quadrotor_msgs::PositionCommand>(
                "/swarm/position_cmd",
                100,
                &SwarmFrameAdapter::cmdCallback,
                this,
                ros::TransportHints().tcpNoDelay()
            );

        // 4. 发布转换回本机坐标系的控制指令
        local_cmd_pub_ =
            nh_.advertise<quadrotor_msgs::PositionCommand>(
                "/position_cmd", 100
            );

        ROS_INFO("Swarm Frame Adapter started.");
        ROS_INFO("y_offset = %.3f m", y_offset_);

        return true;
    }

private:

    // 回调一：本机坐标 -> 共享坐标
    void odomCallback(
        const nav_msgs::OdometryConstPtr& msg)
    {
        // 复制原始消息，保留其他数据
        nav_msgs::Odometry odom = *msg;

        // Y 方向增加固定偏移量
        odom.pose.pose.position.y += y_offset_;

        // 发布共享坐标系下的里程计
        swarm_odom_pub_.publish(odom);
    }

    // 回调二：共享坐标 -> 本机坐标
    void cmdCallback(
        const quadrotor_msgs::PositionCommandConstPtr& msg)
    {
        // 复制规划器的原始指令
        quadrotor_msgs::PositionCommand cmd = *msg;

        // Y 方向减去固定偏移量
        cmd.position.y -= y_offset_;

        // 发布本机坐标系下的控制指令
        local_cmd_pub_.publish(cmd);
    }

private:

    // ROS 节点句柄
    ros::NodeHandle nh_;

    // 私有节点句柄，用于读取 y_offset
    ros::NodeHandle pnh_;

    // 本机到共享坐标系的 Y 偏移量
    double y_offset_;

    // 订阅器
    ros::Subscriber odom_sub_;
    ros::Subscriber swarm_cmd_sub_;

    // 发布器
    ros::Publisher swarm_odom_pub_;
    ros::Publisher local_cmd_pub_;
};


int main(int argc, char** argv)
{
    ros::init(argc, argv, "swarm_frame_adapter");

    SwarmFrameAdapter adapter;

    if (!adapter.init())
    {
        return 1;
    }

    ros::spin();

    return 0;
}