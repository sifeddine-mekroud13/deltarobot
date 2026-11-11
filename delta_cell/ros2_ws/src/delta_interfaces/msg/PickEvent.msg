# version 1. One per cap the robot dealt with.
std_msgs/Header header   # stamp: PC time published; frame_id: "robot"
uint32 track_id          # [-] perception's id of the cap
uint8 bin                # [-] BIN_* below (from the decision)
uint8 BIN_UNCERTAIN=3    # bins 0, 1, 2 = colour classes
bool grip_confirmed      # [-]
bool success             # [-] placed with the grip held until the release
uint8 reason             # [-] REASON_* below
uint8 REASON_PLACED=0
uint8 REASON_TOO_LATE=1      # its intercept fell past the pick window
uint8 REASON_GRIP_FAILED=2   # no grip after the retry
uint8 REASON_DROPPED=3       # vacuum lost during the transfer
uint8 REASON_UNREACHABLE=4
uint8 attempts           # [-]
uint64 t_pick_mcu        # [us] MCU clock, start of the first pick dwell
float32 cycle_time       # [s] since the previous pick
float32 latency          # [s] decision published to pick start
float64[2] pick_xy       # [m] robot frame, where the cup met the cap
string error             # free text, empty when none
