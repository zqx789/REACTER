#include <target_planner/target_planner.h>

int main(int argc, char** argv) {

  ros::init(argc, argv, "target_planner_node");
  ros::NodeHandle nh("~");

  target_planner::TargetPlanner targ_plan;
  targ_plan.init(nh);

  ros::Duration(1.0).sleep();
  ros::spin();

  return 0;
}