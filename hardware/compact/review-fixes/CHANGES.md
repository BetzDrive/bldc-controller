# Compact board: review fixes

One commit per delta. Each image is **before | delta | after**; in the delta panel red = removed, green = added,
yellow = changed. Bottom-side crops are mirrored (viewed from below). DRC after each delta: 0 errors, 0 warnings,
0 unconnected, 0 schematic parity; no DRC rules changed.

## D1: DRV8328 thermal pad and LSS to GND

The exposed pad had no net (datasheet: must connect to GND) and LSS (pin 17), the low-side gate-driver return
and low-side VDS reference, was floating.

- Footprint EP renumbered `29` -> `28` so it takes pin 28's GND net (no symbol change). Footprint moved to the
  project `compact` lib (the old `custom` lib isn't in the repo).
- 6 GND thermal vias (0.3/0.15) in the EP's left half; the right half sits over nFAULT on In4.
- LSS: short stub from pin 17 into the EP; GND symbol on LSS in the schematic.

![](d1_pcb_bottom.png)
![](d1_pcb_top.png)
![](d1_sch.png)

## D2: GVDD capacitor (was shorted to GND)

GVDD (pin 4) is the gate-driver supply output and needs >= 10 uF (30 V class) to GND and > 10x C_BST. It was
wired straight to GND.

- Pin 4 on its own net `GVDD`; the old GND stub now runs to **C41, 10 uF 35 V X5R 0603** (GRM188R6YA106MA73D)
  on the bottom, left of U1. 0.6 mm to board edge, no vias needed (GND side lands in the bottom pour).
- To make room: U1 courtyard trimmed from +/-3.35 mm to IPC-nominal +/-2.45 mm (pads + 0.25 mm).
- Bootstrap caps C9-C11 **4.7 uF -> 1 uF** so GVDD stays > 10x C_BST.
- **Needs a part choice:** C9-C11's listed part (MEASA065QB5475MANC12) is a 6.3 V 0201; the bootstrap caps see
  ~11 V. MPN/Digikey blanked rather than left wrong. A 0201 1 uF at 16 V+ (or 0402 25 V) is needed.

![](d2_pcb_bottom.png)
![](d2_sch.png)
![](d2_sch_boot.png)

## D3: PVDD from VBUS (was on the 3.3 V VDD rail)

PVDD (pin 1) is the bridge/gate-driver supply input, 4.5-60 V. It was wired to VDD (3.3 V, U11 LDO) together
with INLA-C, so the driver would sit in undervoltage lockout.

- Schematic: PVDD split from the INLx/VDD wire (INLx stay on VDD = 3x-PWM enable), now on **VBUS** with
  **C42, 100 nF 100 V X7R 0402** (GRM155R72A104KA01D) to GND.
- Board: pin 1's VDD stub and via removed. New VBUS via just outside pin 1, then a 0.25 mm F.Cu trace up into
  Q5's drain pad (VBUS). C42 sits on top beside that trace, with its own GND via (the trace cuts a sliver of top
  GND pour off, so the pad needs it).
- The CPL via beside pin 2 was 0.16 mm from pin 1, fine against VDD but under VBUS's 0.2 mm (HVPD) clearance. Moved
  0.22 mm outward with a short B.Cu stub to pin 2.
- Bulk (> 10 uF) comes from C30-C32 (10 uF 1210 each on VBUS) about 4-5 mm away via Q5's drain copper.

![](d3_pcb_top.png)
![](d3_pcb_bottom.png)
![](d3_sch.png)

## D3b: PVDD rerouted on In3, top GND pour restored

D3's 0.25 mm F.Cu VBUS trace from pin 1 up to Q5's drain split the top GND pour: the strip between the trace
and U1's via column was lost (see `d3_pcb_top.png`).

- F.Cu PVDD trace removed. PVDD now runs on **In3** (a GND plane with no traces here, paired with In2) from the
  pin-1 via to a new VBUS via at (140.2, 106.1) inside the top VBUS pour under Q5's drain. That spot was
  searched for 0.2 mm clearance to every other net on all six layers, including Q6's pads underneath.
- C42 moved so its VBUS pad sits on the pin-1 via; its GND pad lands in the restored top pour.
- The top pocket between board edge, Q5 and U1's vias gets one GND stitch via (the new VBUS via sits in its neck).
- Cost: a ~0.6 x 4.3 mm slot (plus a small wedge by U1's via column) in In3; see `d3b_pcb_in3.png`.

![](d3b_pcb_top.png)
![](d3b_pcb_in3.png)
![](d3_net_top.png)

## D3c: keep In2/In3 clean, PVDD run on In4 instead

In2/In3 are intentionally near-solid ground planes. D3b's PVDD trace on In3 slotted one of them; moved to In4
(signal layer; same straight path, nearest In4 trace GateCLow at 0.23 mm vs 0.2 mm rule). In2/In3 are now
identical to the original board apart from the new via holes (`d3_net_in3.png`); the only traces left on In2
are the original VDD/VDDA ones.

![](d3c_pcb_in3.png)
![](d3c_pcb_in4.png)
![](d3_net_in3.png)

## D4: nSLEEP to the MCU (was floating)

nSLEEP (pin 25) has an internal pulldown, so floating = permanently asleep. It also needs a 1-1.2 us low pulse to
clear latched faults, so it goes to a GPIO rather than a pull-up.

- Schematic: `nSLEEP` hierarchical label on U1 pin 25, new sheet pin, and **U3 GPIO20 (pad 32)** in the root
  (no-connect flag removed). GPIO20 chosen because GPIO20-23 face U1; any free GPIO works in firmware.
- Board: routed with a small grid router (B.Cu/In4/In1 only, never In2/In3/top pour; own-netclass clearances,
  hole clearance, keepouts). Result: **15.5 mm on B.Cu only, no vias**, along the lower edge under U2's via
  block. It crosses the bottom GND/GNDD pour split at x = 150 (as nFAULT already does on In4).
- **Firmware:** drive GPIO20 high to enable the driver; pulse low 1-1.2 us to clear faults.

![](d4_pcb_bottom.png)
![](d4_sch_driver.png)
![](d4_sch_root.png)

## D5: phase-lead castellations

Per review (and your pick): castellations for the motor leads instead of the small mask-opened pads.

- New footprint `compact:Castellation_2x0.6mm`: 2 plated half-holes (0.6 mm drill, 1.0 mm pad, 1.2 mm pitch),
  pad property *castellated*, solid zone connection, no silk, excluded from BOM and position files.
- J11/J12/J13 on PhaseA/B/C, centred on each phase pad and rotated tangent to the edge (hole centres on the
  r = 15 mm outline). The existing top/bottom mask openings stay, so there's still a surface pad behind each.
- Schematic: three Conn_01x01 symbols in the Frontend sheet on local PhaseA/B/C labels (join the hierarchical
  phase nets); marked not-in-BOM / not-in-pos.
- DRC treats castellated pads as edge-exempt, so no rule changes. In3 only loses slivers at the edge.
- **Fab:** order with JLC's castellated-holes option; check their current minimum castellation hole size
  against 0.6 mm when ordering.

![](d5_pcb_top.png)
![](d5_pcb_bottom.png)
![](d5_pcb_in3.png)
![](d5_sch.png)
