"""The perception output contract, AI sheet ("Delta Cell: AI and Vision Tasks") Section 1, version 1.
Field names, types and units are fixed; any change needs approval and bumps the version."""
from dataclasses import dataclass, field

CONTRACT_VERSION = 1
UNKNOWN = 255           # colour_class of an unknown colour
UNCERTAIN_BIN = 3


@dataclass
class TriggerEvent:
    frame_id: int           # uint32, +1 per frame
    conveyor_count: int     # int64, steps, latched by the MCU at the trigger
    t_trigger_mcu: int      # uint64, us, MCU time of the trigger


@dataclass
class CapObservation:
    frame_id: int           # uint32
    conveyor_count: int     # int64, steps
    t_trigger_mcu: int      # uint64, us
    track_id: int           # uint32, same value for the same cap in every frame
    x_c: float              # float32, mm, cap centre in frame C at trigger time (top-face plane)
    y_c: float              # float32, mm
    diameter: float         # float32, mm
    colour_class: int       # uint8, 0, 1, 2; 255 = unknown
    colour_conf: float      # float32, 0 to 1
    fully_visible: bool     # false if the cap touches the image border (not used for decisions)


@dataclass
class CapObservationArray:
    observations: list = field(default_factory=list)   # CapObservation, one frame


@dataclass
class CapDecision:
    track_id: int           # uint32
    x_c: float              # float32, mm, best estimate in frame C, referred to conveyor_ref
    y_c: float              # float32, mm
    conveyor_ref: int       # int64, steps
    bin: int                # uint8, 0, 1, 2 = colour bins; 3 = uncertain
    confidence: float       # float32, 0 to 1, combined over all frames
    n_frames: int           # uint8, frames used
    t_decision_pc: int      # uint64, us, PC time when published
    model_version: str      # e.g. "truth-v1", "classic-v1"
