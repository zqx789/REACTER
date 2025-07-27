#include <odi_construct/obscluster_finder.h>

int main(int argc, char** argv) {

  ros::init(argc, argv, "odi_construct");
  ros::NodeHandle nh("~");

  odi_construct::ObsClusterFinder obsfinder;
  obsfinder.init(nh);
  ros::Duration(1.0).sleep();
  ros::spin();

  return 0;
}
