std_msgs/Header header
int32 target_id
uint8 state
uint8 result
float64 position_error
float64 orientation_error
string detail

uint8 STATE_IDLE = 0
uint8 STATE_SEARCH = 1
uint8 STATE_TRACK = 2
uint8 STATE_APPROACH_GLOBAL = 3
uint8 STATE_APPROACH_VISUAL = 4
uint8 STATE_ALIGN = 5
uint8 STATE_CLOSE = 6
uint8 STATE_LIFT = 7
uint8 STATE_VERIFY = 8
uint8 STATE_PLACE = 9
uint8 STATE_RETREAT = 10
uint8 STATE_DONE = 11
uint8 STATE_ABORT = 12
uint8 STATE_RECOVER = 13

uint8 RESULT_NONE = 0
uint8 RESULT_SUCCESS = 1
uint8 RESULT_RETRYABLE = 2
uint8 RESULT_FATAL = 3
