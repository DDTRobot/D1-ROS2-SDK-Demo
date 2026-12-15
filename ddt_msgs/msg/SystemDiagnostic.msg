# SystemDiagnostic.msg
std_msgs/Header header

uint8 OK=0
uint8 WARNING=1
uint8 ERROR=2
uint8 CRITICAL=3
uint8 error_level
uint32 error_code
string error_message

# battery_level constants
uint8 BATTERY_LOW=0
uint8 BATTERY_MIDDLE=1
uint8 BATTERY_FULL=2
bool battery_valid # true=data is fresh
uint8 battery_level
# per-battery charge percentage, aligned with the configured battery names order
float32[] battery_percentages

# error_code constants
bool motor_valid # true=data is fresh
bool motor_overheat # true=overheat
# imu
bool imu_valid # true=data is fresh

# dock
bool dock_valid     # false=timeout(>5s)  true=data is fresh
