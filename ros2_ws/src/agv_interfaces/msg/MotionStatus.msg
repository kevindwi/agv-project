uint8 STATE_STOPPED = 0
uint8 STATE_FOLLOWING = 1
uint8 STATE_SLOWING = 2
uint8 STATE_COASTING = 3
uint8 STATE_CREEPING = 4
uint8 STATE_TURNING = 5
uint8 STATE_SEEKING_LINE = 6
uint8 STATE_COMPLETED = 7
uint8 STATE_FAILED = 8
uint8 STATE_LINE_LOST = 9

uint32 command_id
uint8 state
float32 progress
string detail
