# Pluggable socket/hole target observation for AnyPlug motion control.
# header.stamp MUST be the original sensor exposure timestamp.
# header.frame_id may be a camera optical frame (resolved via AnyPlug-Control-Center
# hand-eye + interpolated flange pose) or a robot base frame ("base" / "base_link" / "world").
std_msgs/Header header
string source
bool valid
geometry_msgs/Pose pose
bool has_velocity
float64[3] velocity_m_s
float64 plane_rms_m
float64 consistency_error_m
string detail
