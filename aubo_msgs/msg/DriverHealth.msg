# Driver health is latched fail-closed for the lifetime of the driver process.
uint8 STARTING=0
uint8 READY=1
uint8 FAULTED=2
uint8 INACTIVE=3

uint16 FAULT_NONE=0
uint16 FAULT_RTDE_STALE=1
uint16 FAULT_RTDE_MALFORMED_POSITION=2
uint16 FAULT_RTDE_MALFORMED_VELOCITY=3
uint16 FAULT_RTDE_PARSER_EXCEPTION=4
uint16 FAULT_SERVOJ_TIMING=5
uint16 FAULT_SERVOJ_QUEUE_FULL=6
uint16 FAULT_DIAGNOSTICS_HANDOFF=7
uint16 FAULT_ROBOT_MODE=8
uint16 FAULT_SERVOJ_EXCEPTION=9
uint16 FAULT_SERVOJ_RETURN_CODE=10
uint16 FAULT_STARTUP=11

builtin_interfaces/Time stamp
uint64 status_sequence
uint64 activation_sequence
uint8 state
uint16 fault_code
string fault_reason
bool writes_enabled

uint64 source_sequence
uint64 callback_count
uint64 valid_sample_count
float64 source_age_sec
float64 max_source_age_sec
float64 callback_age_sec
uint32 requested_rate_hz
float64 observed_rate_hz

float64 interval_mean_ms
float64 interval_p95_ms
float64 interval_p99_ms
float64 interval_max_ms
uint64 intervals_over_10ms
uint64 intervals_over_20ms
uint64 intervals_over_50ms
uint64 intervals_over_100ms
uint64 malformed_position_count
uint64 malformed_velocity_count
uint64 parser_exception_count
uint32 percentile_window_count
