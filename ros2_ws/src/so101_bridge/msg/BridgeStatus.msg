# Health of the SO-101 bridge (published at 10 Hz on /so101/status).
std_msgs/Header header

bool connected                  # TCP link to the hardware server is up
string mode                     # "position" | "velocity" | "unknown"

uint8 FAULT_NONE=0
uint8 FAULT_OVERCURRENT_LIMITED=1      # motion stopped, torque reduced (call reset_fault)
uint8 FAULT_OVERCURRENT_TORQUE_OFF=2   # current stayed too high: torque disabled
uint8 FAULT_COMM_ERROR=3               # motor bus unreachable
uint8 FAULT_INTERNAL=4
uint8 fault_code
string fault_text

uint8 soft_limit_mask           # bit i set: joint i's command is being limited by a soft limit
string[] joint_names
float64[] current_ma            # measured motor current per joint
