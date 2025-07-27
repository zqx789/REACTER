#include "track_manager/track_manager.h"

using namespace track_manager;
int main(int argc, char** argv) 
{
  ros::init(argc, argv, "track_manager_node");
  ros::NodeHandle nh("~");

  trackManager TrackManager;
  TrackManager.init(nh);
  ros::Duration(1.0).sleep();
  ros::spin();
  return 0;
}
