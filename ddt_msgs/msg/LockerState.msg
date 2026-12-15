# Single lock state, broadcast periodically from box heartbeat (CAN ID 0x380).
# Published on separate topics for the top lock and the bottom lock.
# Corresponds to device_bridge::BoxLockState

std_msgs/Header header

uint8 STATE_UNKNOWN = 0
uint8 STATE_LOCK = 1
uint8 STATE_UNLOCK = 2
uint8 STATE_STOP = 3

uint8 state
