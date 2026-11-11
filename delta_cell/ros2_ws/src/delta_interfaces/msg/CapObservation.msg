# version 1. AI sheet Section 1.1: one cap in one frame. Fields fixed by the contract.
uint32 frame_id          # trigger counter from the MCU, +1 per frame
int64 conveyor_count     # steps, latched by the MCU at the trigger
uint64 t_trigger_mcu     # us, MCU time of the trigger
uint32 track_id          # same value for the same cap in every frame
float32 x_c              # mm, cap centre in frame C at trigger time (top-face plane)
float32 y_c              # mm
float32 diameter         # mm
uint8 colour_class       # 0, 1, 2 = the three colours; 255 = unknown
float32 colour_conf      # 0 to 1
bool fully_visible       # false if the cap touches the image border (not used for decisions)
