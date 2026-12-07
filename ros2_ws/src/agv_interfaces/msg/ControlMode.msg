uint8 MODE_IDLE = 0
uint8 MODE_AUTO = 1
uint8 MODE_MANUAL_JOY = 2
uint8 MODE_MANUAL_WEB = 3
uint8 MODE_ESTOP = 4

uint8 SOURCE_JOYSTICK = 0
uint8 SOURCE_WEB = 1

uint8 mode
uint8 manual_source
float32 max_linear_speed
uint32 failsafe_timeout_ms
bool estop_active
bool joy_connected
