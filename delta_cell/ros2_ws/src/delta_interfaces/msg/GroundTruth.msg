# version 1. Sim only, /sim/ground_truth: the caps in view at one trigger, for scoring and the overlay counters.
std_msgs/Header header   # stamp: sim time of the trigger; frame_id: "robot"
uint32 frame_id          # [-] trigger counter
int64 conveyor_count     # [steps]
uint64 t_trigger_mcu     # [us] MCU clock
CapTruth[] caps
