# all information for a replan
Header header

int16 state                             #-1表示当前无人机已经处于悬停状态,完成导航任务了
float64[] iniState                      #进行replan时刻的初始状态
nav_msgs/Odometry target                #目标点运动学信息:包含位置/姿态、角速度/线速度
quadrotor_msgs/OccMap3d occmap          #replan的地图

# other temporal variables
float64[] path
time replan_stamp                       #replan重规划开始的时间