// CPU port of the CUDA kernels in uav_simulator/local_sensing/src/depth_render.cu
// (OSRR replication). Each point is transformed into the camera frame,
// projected with the pinhole model and splatted as a (2r+1)^2 square whose
// radius shrinks with depth; the z-buffer keeps the minimum depth in mm, exactly
// like the atomicMin of the GPU kernel.
#include "depth_render.cuh"

#include <algorithm>

DepthRender::DepthRender() : parameter() {}

DepthRender::~DepthRender() = default;

void DepthRender::set_para(float _fx, float _fy, float _cx, float _cy, int _width, int _height)
{
	parameter.fx = _fx;
	parameter.fy = _fy;
	parameter.cx = _cx;
	parameter.cy = _cy;
	parameter.width = _width;
	parameter.height = _height;
}

void DepthRender::set_data(std::vector<float> &cloud_data)
{
	cloud_ = cloud_data;
	parameter.point_number = static_cast<int>(cloud_.size() / 3);
}

void DepthRender::render_pose(double *transformation, int *host_ptr)
{
	Parameter &p = parameter;
	for (int i = 0; i < 3; i++)
	{
		p.t[i] = transformation[4 * i + 3];
		for (int j = 0; j < 3; j++)
			p.r[i][j] = transformation[4 * i + j];
	}
	const int w = p.width, h = p.height;
	std::fill(host_ptr, host_ptr + w * h, 999999);

	for (int k = 0; k < p.point_number; k++)
	{
		const float x = cloud_[3 * k], y = cloud_[3 * k + 1], z = cloud_[3 * k + 2];
		const float tz = x * p.r[2][0] + y * p.r[2][1] + z * p.r[2][2] + p.t[2];
		if (tz <= 0.0f)
			continue;
		const float tx = x * p.r[0][0] + y * p.r[0][1] + z * p.r[0][2] + p.t[0];
		const float ty = x * p.r[1][0] + y * p.r[1][1] + z * p.r[1][2] + p.t[1];
		const int px = static_cast<int>(tx / tz * p.fx + p.cx + 0.5f);
		const int py = static_cast<int>(ty / tz * p.fy + p.cy + 0.5f);
		if (px < 0 || px >= w || py < 0 || py >= h)
			continue;
		const int dist_mm = static_cast<int>(tz * 1000.0f + 0.5f);
		const int r = static_cast<int>(0.0573f * p.fx / tz + 0.5f);
		for (int i = std::max(-r, -py); i <= r && py + i < h; i++)
		{
			int *row = host_ptr + (py + i) * w;
			for (int j = std::max(-r, -px); j <= r && px + j < w; j++)
				row[px + j] = std::min(row[px + j], dist_mm);
		}
	}
}
