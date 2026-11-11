# version 1. Sim only, debug: one cap as the sim knows it. Never read by perception in classic or model mode.
uint32 cap_id            # [-]
uint8 colour_class       # [-] 0, 1, 2; COLOUR_OFF for an off-colour cap
uint8 COLOUR_OFF=255
string colour            # colour name (config/colours.yaml)
uint8 expected_bin       # [-] 0, 1, 2, or 3 for an off-colour cap
float64[3] position      # [m] robot frame, top-face centre
float32 diameter         # [m]
float32 height           # [m]
float32[2] pixel         # [px] camera pixel of the top-face centre (u right, v down)
bool fully_visible       # [-]
