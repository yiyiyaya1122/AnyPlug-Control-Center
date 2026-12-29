# Pluggable 2D IBVS feature observation for AnyPlug fine alignment.
# header.stamp MUST be the original camera exposure timestamp.
# header.frame_id MUST be the camera optical frame (e.g. cam_0_color_optical_frame).
std_msgs/Header header
string mode
bool valid
float64[2] current_px
float64[2] target_px
float64[2] error_px
float64 angle_error_deg
float64 approx_depth_m
float64 fx
float64 fy
float64 cx
float64 cy
float64 confidence
string detail
