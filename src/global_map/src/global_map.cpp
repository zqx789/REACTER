#include "global_map/global_map.h"

namespace global_map {

void globalMap::init(ros::NodeHandle& nh)
{
    nh_ = nh;
    nh_.getParam("/global_map/Resolution", resolution);
    nh_.getParam("/global_map/DilateRadius", dilateRadius);
    nh_.getParam("/global_map/MapBound", mapBound);

    mapParamInitialize();

    voxelMapPtr_.reset(new voxel_map::VoxelMap(mapSize_, offset_, resolution));   
    voxelMapSub_ = nh_.subscribe("pointcloud", 1, &globalMap::mapCallBack, this, ros::TransportHints().tcpNoDelay());
}

void globalMap::mapParamInitialize()
{
    mapSize_[0] = (mapBound[3] - mapBound[0]) / resolution;
    mapSize_[1] = (mapBound[3] - mapBound[0]) / resolution;
    mapSize_[2] = (mapBound[3] - mapBound[0]) / resolution;

    offset_[0] = mapBound[0];
    offset_[0] = mapBound[0];  
    offset_[0] = mapBound[0]; 
}

void globalMap::mapCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
    size_t cur = 0;
    const size_t total = msg->data.size() / msg->point_step;
    float *fdata = (float *)(&msg->data[0]);
    for (size_t i = 0; i < total; i++)
    {
        cur = msg->point_step / sizeof(float) * i;

        if (std::isnan(fdata[cur + 0]) || std::isinf(fdata[cur + 0]) ||
            std::isnan(fdata[cur + 1]) || std::isinf(fdata[cur + 1]) ||
            std::isnan(fdata[cur + 2]) || std::isinf(fdata[cur + 2]))
        {
            continue;
        }
        voxelMapPtr_ ->setOccupied(Eigen::Vector3d(fdata[cur + 0],
                                                fdata[cur + 1],
                                                fdata[cur + 2]));
    }
    voxelMapPtr_ -> dilate(std::ceil(dilateRadius / voxelMapPtr_ -> getScale()));
}

}