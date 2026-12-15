# crsf transfer data
std_msgs/Header header

uint32 version
uint32 error_code
# STATE_MAP（上行 0x02）：state / mode / cmd 同帧下发
# state：uint8 固定状态值（1=MANUAL / 2=SDK / 3=FAULT，非位图）；mode：uint8（8 bit）DDT 模式编号；cmd_mask：uint16 命令位图，bit N = 命令码 N
uint8 state
uint8 mode
uint16 cmd_mask
uint8[2] bat
