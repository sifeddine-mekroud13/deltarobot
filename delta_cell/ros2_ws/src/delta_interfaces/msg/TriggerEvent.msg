# version 1. One camera frame triggered by the MCU (AI sheet 2.2). Images are matched to it by frame_id.
uint32 frame_id          # [-] +1 per frame
int64 conveyor_count     # [steps] conveyor count latched at the trigger
uint64 t_trigger_mcu     # [us] MCU clock
