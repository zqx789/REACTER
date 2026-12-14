// CPU drop-in replacement for uav_simulator/local_sensing/src/depth_render.cuh
// (OSRR replication). Same DepthRender API as the CUDA version, so
// local_sensing_nodelet.cpp compiles unchanged and runs without an NVIDIA GPU.
#ifndef DEPTH_RENDER_CUH
#define DEPTH_RENDER_CUH

#include <vector>

struct Parameter
{
	int point_number;
	float fx, fy, cx, cy;
	int width, height;
	float r[3][3];
	float t[3];
};

class DepthRender
{
public:
	DepthRender();
	~DepthRender();
	void set_para(float _fx, float _fy, float _cx, float _cy, int _width, int _height);
	void set_data(std::vector<float> &cloud_data);
	void render_pose(double *transformation, int *host_ptr);

private:
	std::vector<float> cloud_;
	Parameter parameter;
};

#endif
