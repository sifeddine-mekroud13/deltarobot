# version 1. AI sheet Section 1.2: exactly one per physical cap. Fields fixed by the contract.
uint32 track_id          # links to the observations
float32 x_c              # mm, best estimate in frame C, referred to conveyor_ref
float32 y_c              # mm
int64 conveyor_ref       # steps, the conveyor count the position refers to
uint8 bin                # 0, 1, 2 = colour bins; 3 = uncertain
float32 confidence       # 0 to 1, combined over all frames
uint8 n_frames           # frames used
uint64 t_decision_pc     # us, PC time when published
string model_version     # e.g. "truth-v1", "classic-v1", "colour-v1.2"
