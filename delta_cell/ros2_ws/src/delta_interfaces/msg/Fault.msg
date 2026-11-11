# version 1. Faults from any node. A STOP fault stops the cell and latches until SetMode RESET_FAULT.
std_msgs/Header header   # stamp: PC time raised; frame_id: ""
string source            # node name
uint8 severity           # [-] SEVERITY_* below
uint8 SEVERITY_INFO=0
uint8 SEVERITY_WARN=1
uint8 SEVERITY_STOP=2
uint16 code              # [-] CODE_* below
uint16 CODE_FOLLOWING_ERROR=1      # MCU, STOP
uint16 CODE_IK=2                   # MCU, STOP
uint16 CODE_WATCHDOG=3             # MCU: no PC heartbeat, STOP
uint16 CODE_ESTOP=4                # MCU: e-stop circuit open, STOP
uint16 CODE_MOVE_REJECTED=10       # MCU refused a MoveCommand, WARN
uint16 CODE_BEAM_NO_DETECTION=20   # perception: the beam armed the camera but no cap was detected (AI sheet 3.6), WARN
uint16 CODE_DECISION_LATE=21       # perception: decision later than 200 ms or past x = -110 mm, WARN
uint16 CODE_FRAME_LOST=22          # perception: trigger without image, INFO
uint16 CODE_GRIP_FAILED=30         # motion, INFO
uint16 CODE_CAP_DROPPED=31         # motion, WARN
uint16 CODE_SIM_ARTIFACT=90        # sim only: contact solver artefact, INFO
string text
uint64 t_mcu             # [us] MCU clock if known, else 0
