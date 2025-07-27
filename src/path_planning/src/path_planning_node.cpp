#include <path_planning/path_planning.h>

int main(int argc, char** argv) {

  ros::init(argc, argv, "path_planning");
  ros::NodeHandle nh("~");

  path_planning::PathSearcher path_searcher;
  path_searcher.init(nh);
  ros::Duration(1.0).sleep();
  ros::spin();

  return 0;
}
