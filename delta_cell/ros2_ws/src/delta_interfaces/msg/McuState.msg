# version 1. MCU state frame, 500 Hz (Tech Sheet 14.1). SI units; times on the MCU clock unless named _pc.
std_msgs/Header header             # stamp: PC receive time (sim time in the sim); frame_id: "robot"
uint64 t_mcu                       # [us] MCU clock at the sample
int64 mcu_to_pc_offset_us          # [us] estimate of PC time - MCU time (PC time = t_mcu + offset), from the 1 Hz ping
float32 offset_uncertainty_us      # [us] uncertainty of that estimate (half the ping round trip)
int32[3] step_target               # [microsteps] motor step targets, arms 1 to 3
float32[3] encoder_angle           # [rad] AS5600 joint angles
float32[3] following_error         # [rad] commanded - measured
int64 conveyor_count               # [steps]
float32 conveyor_speed             # [m/s] as set
uint32 frame_id                    # [-] last camera trigger
float32 vacuum                     # [kPa] vacuum in the line between valve and cup (gauge, below atmosphere)
uint8 vacuum_flags                 # [bits] VACUUM_* below
uint8 VACUUM_VALVE_ON=1
uint8 VACUUM_GRIP_CONFIRMED=2      # vacuum passed the grip threshold within the window after the valve opened
uint8 VACUUM_GRIP_FAILED=4         # it did not
uint8 VACUUM_RELEASED=8            # below the release threshold after the valve closed
uint8 VACUUM_DROPPED=16            # confirmed grip lost with the valve still open
uint32 active_move_id              # [-] MoveCommand running now (0 = holding)
uint8 queue_free                   # [-] MoveCommands the queue can still take
uint8 fault                        # [-] FAULT_* below (latched faults stay until SetMode RESET_FAULT)
uint8 FAULT_NONE=0
uint8 FAULT_FOLLOWING_ERROR=1
uint8 FAULT_IK=2
uint8 FAULT_WATCHDOG=3
uint8 FAULT_ESTOP=4
bool estop                         # [-] e-stop circuit open (read only: the e-stop is hardware)
