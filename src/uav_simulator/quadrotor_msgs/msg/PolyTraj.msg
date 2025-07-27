int16 drone_id
int32 traj_id
time start_time

bool hover            #是否悬停
float32 yaw
float32[] hover_p     #hover悬停位置

# 系数 和 时间段是整条轨迹的,将多条分段轨迹组合排列; eg. coef_x.resize(6 * piece_num)
uint8 order                     #多项式次数
float32[] coef_x
float32[] coef_y
float32[] coef_z
float32[] duration
