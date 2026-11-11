# Delta cell wiring, KiCad project

Hierarchical schematic, KiCad 7 file format (opens in KiCad 7, 8 and 9; 8/9 offer to upgrade the files on save).

| File | Content |
|---|---|
| `delta_cell_wiring.kicad_pro` | Open this one |
| `delta_cell_wiring.kicad_sch` | Root sheet: overview, net names, links to the 4 sheets |
| `power.kicad_sch` | Mains, 24 V PSU, e-stop latch K1, motor bus, 12 V buck, valve and pump switching, always-on loads |
| `mcu.kicad_sch` | U1 BlackPill F411, every pin assigned, driver UART resistor |
| `drivers.kicad_sch` | 4 x TMC2209 (addresses 0..3), motors M2..M5, decoupling, DRV_EN pull-up |
| `sensors.kicad_sch` | 3 x AS5600 + pull-ups, ADXL345, vacuum sensor, beam input, e-stop status |
| `delta_cell.kicad_sym` | Project library: modules (BlackPill, TMC2209, AS5600, GY-291, XGZP6847A, LM2596, LRS-150-24, beam pair, IEC inlet), relay K1 (5 units), valve, LED bar, power symbols +24V_L / +24V_M / +12V_SW |
| `delta_cell_wiring.pdf` | Plot of all 5 sheets |
| `generator/` | Python that wrote the files (not needed to use the project) |

## Install KiCad on Ubuntu 24.04

`sudo apt install kicad` gives 7.0.11, which works. For the current version:

```bash
sudo add-apt-repository ppa:kicad/kicad-9.0-releases
sudo apt update && sudo apt install kicad
```

## First thing after opening

1. Inspect > Electrical Rules Checker > Run ERC.
2. KiCad 8/9 may warn that standard symbols differ from your installed library (the files embed the KiCad 7 copies). Harmless: ignore, or Tools > Update Symbols from Library.
3. Anything else ERC reports, fix or tell me.

## How it is built

- Nets cross sheets through **global labels** (same name = same wire). Supplies are **power symbols**.
- Modules are drawn as their pin headers, with header pin numbers of the common boards.
  **Check each board before soldering**: BlackPill clones, TMC2209 brands (pins 4-6 differ, some need a PDN_UART solder bridge) and AS5600 breakouts vary.
- K1 is one relay with 5 units: A coil (power sheet), B hold contact, C motor bus, E spare (power sheet), D status contact (sensors sheet).
- 0 V and PE are separate nets joined only by net tie NT1 at the PSU: the single 0V-PE bond.
- Footprints are set for the passives, diodes, MOSFETs and fuse holders (THT, perfboard friendly). Modules have none: this is a wiring schematic, not a PCB yet.

## Checked before delivery

- Exported with `kicad-cli` 7.0.11 (netlist + PDF) without errors.
- Netlist compared against the wiring spec: every signal net has the intended pins; the only single-pin nets are the 32 pins marked no-connect (spare relay contacts, unused MCU pins, module pins left open).
- Geometry check: no dangling wires, no T-joins without a junction, no pin sitting on the middle of a wire, no overlapping wires.
- ERC itself was **not** run (KiCad 7 has no command-line ERC). Run it first.

## Editing

Edit in KiCad directly; the generator is only for reference. To change a module's pin layout, edit it in the `delta_cell` library and use Update Symbols from Library.
