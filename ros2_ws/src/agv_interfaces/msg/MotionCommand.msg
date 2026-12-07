uint8 CMD_STOP = 0
uint8 CMD_FOLLOW_LINE = 1
uint8 CMD_FOLLOW_SLOW = 2
uint8 CMD_CREEP_LINE = 3
uint8 CMD_TURN_LEFT = 4
uint8 CMD_TURN_RIGHT = 5
uint8 CMD_U_TURN = 6

uint32 command_id
uint8 command
float32 target_distance_m
bool use_slow_speed
