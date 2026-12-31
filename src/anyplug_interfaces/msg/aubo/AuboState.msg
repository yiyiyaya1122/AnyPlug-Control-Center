# Joint positions/speeds in rad and rad/s. TCP is Base XYZ metres + RPY radians.
std_msgs/Header header
string address
string model
string variant
bool simulation
string mode
string safety
float64[6] position
float64[6] velocity
float64[6] tcp
bool command_busy
bool handguide
float64 speed_fraction

# Controller operation mode: Manual, Automatic or Disabled (local/unset).
string operational_mode

# Optional 6-axis TCP force/torque feedback (N, N·m) when an F/T sensor is present.
bool has_tcp_force_sensor
string tcp_force_sensor
float64[6] tcp_force
