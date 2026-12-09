string driver_node
bool ready
bool busy
int32 pos
int32 rot_deg
int32 alarm

# 夹爪目标设定值（读回 0x0101/0x0104/0x0108/0x0107，单位 %，不是实测力/速度）
int32 force
int32 speed
int32 rot_force
int32 rot_speed

string last_source
uint32 last_seq
string note

