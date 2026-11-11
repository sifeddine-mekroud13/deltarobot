# version 1. One gate move for the MCU queue (Tech Sheet 4.4). The MCU evaluates it as delta_core::GateMove.
# Positions in the robot frame (REP 103: x along the belt flow, z up), platform ball plane.
uint32 id                # [-] > 0
uint64 t_start_mcu       # [us] MCU clock
float64[3] p0            # [m] start point
float64[3] p1            # [m] end point before the tracking offset (GateMove p1)
float32 duration         # [s]
float32 lift             # [m]
float64[3] v_start       # [m/s] tracking velocity at the start (belt speed along x, or 0)
float64[3] v_end         # [m/s] tracking velocity at the end
