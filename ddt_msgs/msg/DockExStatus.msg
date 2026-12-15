std_msgs/Header header
uint8 NO_CHANGE = 0
uint8 IS_SEPARATING = 1
uint8 IS_CONNECTING = 2
uint8 connection_state_estimation # 0 = no change, keep it as it, 1 = is in separating state, 2 = is in connecting state
uint8 is_read_nfc_card # 0 = no card, 1 = read a nfc card
uint8 a2a_psr
uint8 a2a_tec
uint8 a2a_rec
uint8 robot_psr
uint8 robot_tec
uint8 robot_rec
uint8 a2a_rx_lost
uint8 canfd_reset_cnt
uint8 a2a_lec_dlec
uint8 a2a_err_cnt