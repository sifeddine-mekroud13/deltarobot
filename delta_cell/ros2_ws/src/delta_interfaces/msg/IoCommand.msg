# version 1. Valve, pump, conveyor (Tech Sheet 14.1). Applied at t_apply_mcu (0 = at once).
uint64 t_apply_mcu       # [us] MCU clock
uint8 target             # [-] TARGET_* below
uint8 TARGET_VALVE=0
uint8 TARGET_PUMP=1
uint8 TARGET_CONVEYOR=2
bool on                  # [-] valve / pump on, conveyor running
float32 conveyor_speed   # [m/s] for TARGET_CONVEYOR
