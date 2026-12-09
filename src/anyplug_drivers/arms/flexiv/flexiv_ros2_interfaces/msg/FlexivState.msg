std_msgs/Header head

# 机器人手柄急停，true表示急停，false表示非急停
bool is_estop

# 机器人使能状态，true表示使能，false表示非使能
bool is_enable

# 控制柜DI状态，具体数量根据实际控制柜确定，此处写死32为了数据满足Plain/POD
bool[32] digital_inputs

# 控制柜安全DI状态，具体数量根据实际控制柜确定，此处写死32为了数据满足Plain/POD
bool[32] safety_inputs