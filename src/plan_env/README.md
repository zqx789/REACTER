SDF地图参数梳理:
Input: x_size = 50, y_size = 50, z_size = 5.0, resolution = 0.15
       ground_height = -1.0(地面的z坐标)

Output:
map_size_ = (x_size, y_size, z_size) = (50, 50, 5.0)

map_origin_ = (-x_size / 2.0, -y_size / 2.0, ground_height_) = (-25, -25, -1.0)

map_min_boundary_ = map_origin_ = (-25, -25, -1.0)

map_max_boundary_ = map_origin_ + map_size_ = (25, 25, 4)

local_bound_inflate_ = 0.5 (double)

update_min_, update_max_ {当前帧点云点 + 相机位置}中的最大最小值点(double)

local_bound_min_, local_bound_max_ 是 update_min_, update_max_ 加膨胀半径