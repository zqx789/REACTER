使用visualization作为显示库的步骤:

step1:  
        #include "gcopter/visualization.hpp"
        #include <visualization_msgs/Marker.h>
        #include <visualization_msgs/MarkerArray.h>

step2: CMakeLists.txt中加入     
       find_package(catkin REQUIRED COMPONENTS
                    gcopter)

       catkin_package(CATKIN_DEPENDS gcopter)

step3: package.xml中加入
       <build_depend>gcopter</build_depend>
       <run_depend>gcopter</run_depend>

step4: 头文件中的 类中private区添加:
       std::shared_ptr<visualization::Visualization> visPtr_;   //可视化指针
       ros::Timer visTimer_;

       public区域添加:
       void visCallback(const ros::TimerEvent& e);

step5: cpp文件的init()函数中添加
       visPtr_ = std::make_shared<visualization::Visualization>(nh_); //实例化
       visTimer_ = nh_.createTimer(ros::Duration(0.2), &polyPredict::visCallback, this);

step6: 定时器回调函数
void polyPredict::visCallback(const ros::TimerEvent& e)
{
    //先把要发布的信息定义为全局变量
    visPtr_->visualize_point_vector(target_future_prediction,"future_prediction", visualization::yellow);
}



