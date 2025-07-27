#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>

//说明: 在rviz中通过2D Nav Goal按键获取三维点坐标(z默认为0),每点击一次则获取一个geometry_msgs/PoseStamped类型的pos坐标, 在rviz中以marker显示出该点pos,然后将这些坐标依次存储到一个nav_msgs/Path类型对象 waypts中,当键盘检测到Ctrl + F按键时, 停止记录点,并将waypts通过话题发布出来;

class WaypointRecorder
{
public:
    WaypointRecorder(ros::NodeHandle &nh)
        : nh_(nh), marker_id_(0), recording_enabled_(true)
    {
        // 订阅 2D Nav Goal
        sub_goal_ = nh_.subscribe("/move_base_simple/goal", 10, &WaypointRecorder::goalCallback, this);

        // 发布存储的路径点
        pub_waypoints_ = nh_.advertise<nav_msgs::Path>("manual_input_waypoints", 10);

        // 发布 Marker 用于在 RViz 中显示
        marker_pub_ = nh_.advertise<visualization_msgs::Marker>("input_waypts", 10);

        // 初始化路径消息的 frame_id 和其他属性
        waypts_.header.frame_id = "world";
    }

    void goalCallback(const geometry_msgs::PoseStamped::ConstPtr &msg)
    {
        if (!recording_enabled_) return; // 如果录制已禁用，则返回

        geometry_msgs::PoseStamped pos = *msg;

        // 添加点到路径
        waypts_.poses.push_back(pos);

        ROS_INFO("Recorded Point: [%f, %f, %f]", pos.pose.position.x, pos.pose.position.y, pos.pose.position.z);

        // 在 RViz 中显示点
        publishMarker(pos);
    }

    void publishWaypoints()
    {
        // 更新路径的时间戳
        waypts_.header.stamp = ros::Time::now();

        // 发布路径
        pub_waypoints_.publish(waypts_);
        ROS_INFO("Published waypoints with %lu points", waypts_.poses.size());
    }

    bool detectKeyboardInput()
    {
        struct termios oldt, newt;
        int ch;
        int oldf;

        tcgetattr(STDIN_FILENO, &oldt);
        newt = oldt;
        newt.c_lflag &= ~(ICANON | ECHO);
        tcsetattr(STDIN_FILENO, TCSANOW, &newt);
        oldf = fcntl(STDIN_FILENO, F_GETFL, 0);
        fcntl(STDIN_FILENO, F_SETFL, oldf | O_NONBLOCK);

        ch = getchar();

        tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
        fcntl(STDIN_FILENO, F_SETFL, oldf);

        if (ch != EOF)
        {
            if (ch == 6) // Ctrl + F is represented by ASCII 6
            {
                return true;
            }
            else
            {
                ungetc(ch, stdin);
            }
        }

        return false;
    }

    void disableRecording()
    {
        recording_enabled_ = false;
        ROS_INFO("Recording disabled. Publishing waypoints...");
        publishWaypoints();
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber sub_goal_;
    ros::Publisher pub_waypoints_,
                   marker_pub_;
    nav_msgs::Path waypts_;
    int marker_id_; // 用于唯一标识每个 Marker
    bool recording_enabled_; // 标志是否启用录制

    void publishMarker(const geometry_msgs::PoseStamped &pos)
    {
        visualization_msgs::Marker marker;

        // 设置 Marker 的基本属性
        marker.header.frame_id = "world"; // 根据实际使用的坐标系进行调整
        marker.header.stamp = ros::Time::now();
        marker.ns = "waypoints";
        marker.id = marker_id_++; // 使用递增的 ID 来唯一标识每个点
        marker.type = visualization_msgs::Marker::SPHERE; // 使用 SPHERE 类型显示点
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.position.x = pos.pose.position.x;
        marker.pose.position.y = pos.pose.position.y;
        marker.pose.position.z = pos.pose.position.z;
        marker.pose.orientation.w = 1.0;

        // 设置点的大小
        marker.scale.x = 0.2;
        marker.scale.y = 0.2;
        marker.scale.z = 0.2;

        // 设置颜色
        marker.color.a = 1.0; // 不透明
        marker.color.r = 1.0; // 红色
        marker.color.g = 0.0;
        marker.color.b = 0.0;

        // 发布 Marker
        marker_pub_.publish(marker);

        ROS_INFO("Published Marker at [%f, %f, %f]", pos.pose.position.x, pos.pose.position.y, pos.pose.position.z);
    }
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "waypoint_recorder");
    ros::NodeHandle nh("~");

    WaypointRecorder recorder(nh);

    ros::Rate loop_rate(10);
    while (ros::ok())
    {
        if (recorder.detectKeyboardInput())
        {
            recorder.disableRecording(); // 只禁用录制，但继续运行节点
        }
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}
