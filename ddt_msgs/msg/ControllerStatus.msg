std_msgs/Header header
# Controller status message

#
uint8 SEPARATED = 0
uint8 CONNECTED = 1
uint8 connected  # 0 = disconnected, 1 = connected

# Controller mode identifier
uint8 MODE_BIP = 0
uint8 MODE_QUAD = 1
uint8 mode       # controller mode identifier

bool switching   # true when a controller switch is in progress
