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

## D6: real parts for the caps touched so far (DigiKey, smallest in-stock that meets the rating)

VBUS assumed <= 48 V (the existing VBUS bulk caps are 100 V parts). Ratings from the DRV8328 external-component
table: CBST 1 uF 25 V, CGVDD >= 10 uF 25 V, CCP 470 nF PVDD-rated, CPVDD 0.1 uF > 2x PVDD.

| Ref | Need | Part (DigiKey) | Size | Stock (2026-09-25) |
|---|---|---|---|---|
| C9-C11 | 1 uF, 25 V, X5R/X7R | Samsung CL05A105KA5NQNC (1276-1445-1-ND) | 0402 (no 25 V 1 uF in 0201) | 2,320,000 |
| C8 | 470 nF, PVDD-rated | Taiyo Yuden UMK105ABJ474KV-F (587-3497-1-ND), 50 V | 0402 | 286,266 |
| C41 | >= 10 uF, 25 V+ | KYOCERA AVX KGM15CR51V106MT (478-KGM15CR51V106MTCT-ND), 35 V | 0603 | 7,743 (Murata/Samsung 0603 35 V all backordered) |
| C42 | 0.1 uF, 100 V | Murata GRM155R62A104KE14D (490-10458-1-ND) | 0402 | 1,862,276 |

- **Fixes to earlier deltas:** C42's MPN from D3 (GRM155R72A104KA01D) doesn't exist; C41's (GRM188R6YA106MA73D) is out
  of stock until Feb 2027. C8 was a 4 V 0201 (AMK063C6474MP-F) and C9-C11 were 6.3 V 0201s; both under-rated.
- **Existing BOM bug fixed:** C25/C30-C32 had the MEASA 4.7 uF DigiKey number against a 10 uF 100 V MPN; now
  490-16266-1-ND. That Murata part is **out of stock** (1,000 due 2026-12-28), so worth a second source.
- Layout: C8-C11 grown 0201 -> 0402 in place above U1 with no new vias. C11 turned vertical to fit between
  the BSTC and GateAHigh vias (short F.Cu stub to its BSTC via); C8 moved 0.22 mm down (courtyards) and its CPL
  stub re-run, keeping 0.2 mm+ from C42's VBUS pad.

![](d6_pcb_top.png)
![](d6_sch.png)

## D7: VDSLVL set by a divider (was floating)

Floating VDSLVL = internal 250 k pulldown = 0 V, outside the documented 0.1-2.5 V range (VDS overcurrent
behaviour undefined).

- R64 150 k (VDD) / R65 10 k (GND), both 0201 1 % (Yageo RC0201FR-07150KL YAG2272CT-ND, 136 k stock;
  RC0201FR-0710KL 311-10.0KMCT-ND, 5.4 M stock) -> 0.206 V; ~0.20 V with the 150-350 k internal pulldown.
- Trip = VDSLVL / R_DS(on): ~90 A cold (2.2 mOhm) down to ~60 A hot (~3.3 mOhm). The current-sense range is
  22 A (0.3 mOhm x 500 V/V), so this is short-circuit protection at ~3-4x full scale. **To retune:** change R65
  (20 k -> 0.39 V, 5.1 k -> 0.11 V; keep >= 0.1 V).
- Board: pin 26 stub + via; R65 sits on that via on top, R64 on top below the label feeding from the existing
  VDD via at (145.21, 110.89). F.Cu only on top; nothing on In2/In3.

![](d7_pcb_top.png)
![](d7_pcb_bottom.png)
![](d7_sch.png)

## D8: DT resistor footprint (DNP)

DT floating gives the fixed 55 ns deadtime. R66 (0201, RC0201FR-0710KL 10 k = 100 ns; 10-390 k -> 100-2000 ns)
from DT to GND is placed but **DNP**, so it builds at 55 ns until you populate it.

- Pin 27 stub + via; R66 on top beside it. Its GND pad sat in a pour pocket cut off by the new parts, so one
  GND via ties it to pin 28's GND stub on the bottom.
- R65 (D7) moved under R64 into open pour: next to R66 its GND pad only got one thermal spoke (DRC starved
  thermal). No rules touched.

![](d8_pcb_top.png)
![](d8_pcb_bottom.png)
![](d8_sch.png)

## D9: NTC thermistor on GPIO29 / ADC3

- **TH1 Murata NCP03XH103F05RL** (0201, 10 k 1 %, B25/50 = 3380 K 1 %; 490-11806-1-ND, 35.5 k stock) on the
  bottom, 1.2 mm from shunt R3 in the low-side current path. Other end on GND pour.
- **R67 10 k 1 %** (0201, RC0201FR-0710KL) from VDDA (U3's ADC_AVDD rail, so the reading is ratiometric) near
  U3's ADC corner. Node `NTC_ADC` -> GPIO29/ADC3. ~1.65 V at 25 C; ~0.33 V at 100 C (NTC ~0.97 k).
- Placement found by a search for legal spots (clearance/courtyard/edge/silk) ranked by distance to the FETs.
  Routed with the grid router: 10.8 mm B.Cu + 13.2 mm In1 (around the centre hole), 2 through vias; bias
  resistor to the existing pad-44 VDDA via, 1 via. Nothing on In2/In3 or the top.

![](d9_pcb_B.png)
![](d9_pcb_In1.png)
![](d9_pcb_In4.png)
![](d9_sch.png)

## D10: Kelvin sense taps at the shunt pads' inner edges

With a 0.3 mOhm 2-terminal shunt, pad + solder resistance is comparable to the shunt, so the sense points must
sit at the pads' inner edges (between the solder joints), not where the phase current enters.

- **R4 (phase B) was already right** (IN+ via at pad-1 inner edge, NT4 tie at pad-2 inner edge, return via in the
  gap), so R3/R5 were brought to the same pattern.
- **R3 (phase A):** IN+ microvia moved from the pad's outer end to the pad-1 inner edge, mid-width; NT5 tie moved
  to the pad-2 inner edge with its return microvia in the gap. Short In4 stubs back to the existing sense pair.
- **R5 (phase C):** return tie NT3 moved to the pad-2 inner edge (return re-routed on B.Cu). **IN+ tap left
  mid-pad:** In4 under R5's inner half carries the whole A/B/C sense bus, so there's no legal via spot at the
  inner edge without re-routing that bus. Worth doing when that bus is touched next.
- Router fix: it now honours the routed net's own netclass clearance (DATA 0.15 mm), not just the obstacle's.

![](d10_pcb_bottom.png)
![](d10_pcb_in4.png)

## D11: series gate resistors (0 R placeholders) on all six FETs

The DRV8328's drive strength is fixed, so a series gate resistor is the only knob for switching speed. Six 0201
footprints, fitted with **0 R** (Yageo RC0201JR-070RL, 311-0.0NCT-ND, 6.6 M stock); swap to a few ohms to slow
edges.

- Schematic (Frontend): R68-R73 between each gate label and FET pin 9; FET side nets named `Qn_G`.
- Board, per FET: the gate pad's in-pad microvia was removed; the resistor sits at a searched legal spot next
  to the gate pad (same side as the FET); FET side = one short same-layer stub; driver side = one via back to the
  existing In1 (high side) / In4 (low side) gate trace (3 microvias, 3 through vias). Nothing on In2/In3.
- **Watch:** R71 (Q4) and R73 (Q6) had only one legal spot each, right beside the phase-lead pads on the bottom
  (R73 is ~0.2 mm from the Phase C pad). Solder motor leads carefully there, or move those two if you'd rather
  keep that area clear. Q5's resistor is 2.3 mm from its gate (top pocket), with a short top-side run.

![](d11_pcb_top.png)
![](d11_pcb_bottom.png)
![](d11_sch.png)

## D12: via-in-pad marked filled + capped

82 of the board's 229 vias sit inside pads (IC exposed pads, cap/FET/shunt/USB pads, the new gate/sense vias).
Unfilled, they wick solder away and can leave dry joints. Each of those 82 vias now carries KiCad 10's
`filling yes` + `capping yes` properties (epoxy-filled, plated over = POFV / IPC-4761 type VII), so the intent
is in the design data, not just a note.

- **Order with via-in-pad filling (POFV / "epoxy filled & capped")** at JLCPCB. It's normally included on their
  6-layer+ boards, but confirm on the order page. Laser microvias are copper-filled as part of the HDI process.
- No copper changed; DRC unchanged.

## D13: fresh fab outputs

`export/` regenerated with KiCad 10.0.6 from this revision (was the 2026-05-02 KiCad 9 set): Gerbers (`.gbr`
names as before), drills (PTH incl. 6 castellation holes, NPTH, front-In1 and In4-back microvias; the old
`front-in4` file is gone because that via span no longer exists), position files (DNP and board-only parts
excluded), BOM with DigiKey/MPN columns, and `compact-export.zip`. 3D renders refreshed.

Final state: DRC 0 errors / 0 warnings / 0 unconnected / 0 parity; no DRC rules changed; In2/In3 carry only the
original VDD/VDDA traces.

## D14: 60 V design basis (regen spikes) - rating audit

Basis: VBUS can spike to **60 V** during regen, so anything that sees VBUS must be rated >= 60 V. Every part on a
VBUS-referenced net was checked (no layout change; field/BOM update only):

| Part | Sees | Rating | Result |
|---|---|---|---|
| Q1-Q6 IQE022N06LM5CGSC | VBUS / phase | 60 V V_DS | OK (at limit; keep ringing in check, see gate resistors D11) |
| U1 DRV8328 PVDD / BSTx | VBUS / VBUS+GVDD | 65 V / 80 V abs max | OK |
| U4 TPSM5601R | VBUS | 4.2-60 V input | OK (at limit). **Out of stock until ~Jan 2027** -> replaced in D15 (TPSM365R6, 65 V) |
| C42 PVDD decoupling | VBUS | 100 V | OK |
| C25, C30-C32 bulk | VBUS | 100 V | OK; part **changed** (Murata GRM32EC72A106KE05L out of stock) to **Cal-Chip GMC32X7S106K100NT** (100 V X7S 1210, GMC32X7S106K100NT-ND, 456 k stock) |
| J1/J2 USB4110-GF-A | VBUS | 48 V DC | Intentionally out of spec (your call: fine at 60 V, keep <= 5 A) |
| C8 charge pump (CPH-CPL) | <= V_GVDD (~12 V) | 50 V | OK. TI's table says "PVDD-rated", but the abs-max table limits CPH/CPL to V_GVDD, so it never sees VBUS; no 0402/0603 470 nF >= 60 V exists (smallest is 0805, thin stock) |
| C9-C11 bootstrap | BSTx-SHx ~12 V | 25 V | OK (differential only) |
| R68/R70/R72 high-side gate R | ~0 V across | 0201 | OK (floats with the switch node; only I x R across it) |

## D15: buck U4 TPSM5601R -> TPSM365R6RDNR (in stock, 65 V, smaller)

The TPSM5601R (VBUS -> 3.8 V for the MCU LDO rail) is out of stock until ~Jan 2027. Replaced with TI
**TPSM365R6RDNR** (296-TPSM365R6RDNRCT-ND): 3-65 V in (70 V transient), 600 mA, 4.5 x 3.5 x 2.1 mm HotRod
module (was 5.0 x 5.5 mm). 65 V covers the 60 V regen basis from D14.

Footprint `compact:TI_RDN0011A_TPSM365` built from the datasheet (SNVSC83C p.51 land pattern, p.52 stencil):
solder-mask-defined pads (copper = mask opening + 0.05 mm), notched VOUT/SW pads, under-mask GND strip on pin 10.
Checked against the datasheet side by side:

![](d15_footprint_vs_datasheet.png)
![](d15_paste_vs_datasheet.png)
![](d15_symbol_vs_datasheet.png)

Schematic:
- VIN, EN -> VBUS (EN always on, as before). C44 100 nF 100 V 0402 (GRM155R62A104KE14D) at VIN, next to C25.
- FB (VFB = 1.0 V) keeps R11/R12 = 10 k / 3.57 k -> **3.80 V**, same as before.
- RT = R74 **15.8 k 1 %** 0201 (RC0201FR-0715K8L) -> 1 MHz (RT = 18286 / f^1.021).
- VCC -> C43 1 uF 25 V 0402 (CL05A105KA5NQNC), per datasheet.
- PGOOD unused (R13 pull-up removed); BOOT and SW are no-connect (the module has its boot cap and inductor inside).
- COUT: old C22/C23 were 47 uF **4 V** 0603 (GRM188C80G476ME01D, at 3.8 V almost no margin and small
  effective capacitance). Now C22, C23, new C45 = **22 uF 25 V X5R 0805** (GRM21BR61E226ME44L), about 40 uF
  effective at 3.8 V, which meets the datasheet's minimum COUT.

![](d15_sch.png)

Layout: U4 on top where the old module was; C22 under the VOUT pad (vias in the pad), C45 above it, C23 at FB1;
C43/C44 under the VCC/VIN pins; three GND vias in the GND strip. Nothing routed on In2/In3, top GND pour
kept, no DRC rules changed. The new vias in pads are marked filled + capped (as in D12).

![](d15_pcb_top.png)
![](d15_pcb_bottom.png)
![](d15_pcb_in1.png)
![](d15_pcb_in4.png)

`export/` (Gerbers, drills, pos, BOM, zip) regenerated. DRC 0 / 0 unconnected / 0 parity; ERC 81, unchanged.

## D16: re-stitch orphaned bottom GND/GNDD pour

You spotted that the bottom pour between U3 (RP2350) and U1 (DRV8328) had disappeared. Cause: the traces added in
D4 (nSLEEP), D9 (NTC to GPIO29) and D10 (R5 Kelvin return) cut that pour into pockets with no connection
to their net, and KiCad deletes unconnected fill islands. Bottom copper in the area (x 140-157, y 104-115) went
87 mm2 (pre-review) -> 42 mm2; D10 alone removed 30 mm2 of GND next to U1.

![](gnd_loss_d10.png)

Fix (no traces moved, no rules changed):
- GND pocket by U1 (16.5 mm2): 4 microvias B.Cu <-> In4 (In4 is GND there). They don't go through In2/In3.
- GNDD pockets (14.4 + 11.2 + 1.2 mm2): 6 through vias to the top GNDD pour. In4 is GND, not GNDD, so a
  microvia can't reach it. Each one leaves a 0.3 mm via antipad in the In1-In4 GND planes. I dropped two
  candidates that would have pinched off a sliver of In1.
- Result: no orphan islands left on B.Cu, and bottom copper in the area is back to 69 mm2. The rest of the
  difference is the new traces themselves.
- Left as is: two older In4 GND islands (9.8 mm2 by the phase-B lead, 7.1 mm2 under U3). The top and bottom
  above them are phase pour / GNDD, so a GND via would cut those pours. They sit right against the solid
  In3 GND plane.

![](d16_pcb_bottom.png)
![](d16_pcb_top.png)
![](d16_pcb_in1.png)
![](d16_pcb_in4.png)

DRC 0 / 0 unconnected / 0 parity. `export/` regenerated.

## D17: nSLEEP moved off the bottom layer (keeps the bottom return path whole)

You pointed out that D16's stitching vias reconnected the pour but didn't fix the real problem: the 15 mm
nSLEEP trace from D4 (U1 pin 25 -> U3 GPIO20) ran along the bottom edge on B.Cu and split the bottom pour
lengthwise, so return current had to detour around it.

nSLEEP now runs on **In1**. On the bottom there's only a 0.9 mm stub at each end, from the pad to a through
via. The through vias leave only small antipads in In2/In3; nothing is routed on them.

- Bottom pour between U1 and U3 is continuous along the edge again. No orphan islands on B.Cu.
- In1 already carries signal buses in this area. The new run hugs the board edge, with solid In2 GND
  directly beneath it.
- Tried first: In4. It moved the split onto In4 (a 25 mm2 island under U3), so I didn't use it.
- NTC_ADC (D9) keeps its short bottom diagonal to R67/U3. It no longer walls off any pour, since copper
  flows around both ends. In4 under R67 is full (PWM bus, nFAULT, sense vias), so there's no room for
  a via right at R67.

![](d17_pcb_bottom.png)
![](d17_pcb_in1.png)
![](d17_pcb_top.png)

DRC 0 / 0 unconnected / 0 parity. `export/` regenerated.

## D18: all added traces re-laid at 45/90 degrees, widths matched

You pointed out that some traces I added didn't match the width of the trace they joined, and that one
entered a microvia at an odd angle. An audit of every segment added since the pre-review board found
more: my router straightened paths into any-angle segments and used 0.15 mm everywhere.

- Fixed the router: segments are 0/45/90 only, each stretch is a straight or a straight-plus-45 dogleg,
  entries land exactly on pad and via centres, and it honours the routed net's own clearance class
  (DATA 0.15, HVPD 0.2).
- Re-laid 44 added chains, each on its own layer between its original pads, vias and junctions:
  - Width = the existing trace it joins.
  - Gate nets (Gate*, Q*_G) with nothing old to join use 0.2 mm, like the rest of the gate drive.
  - U4 VIN to C25 is now 0.5 mm, matching the VBUS trace it meets.
  - One exception: Q3_G only fits at 0.15 mm.
- Hand-laid:
  - GVDD (U1 pin 4 to C41): straight out of the pad, then 45 degrees into C41.
  - nSLEEP on In1: runs parallel to SenseAGained at minimum pitch, so no GND sliver forms between them.
- Audit after: 0 off-angle segments, 0 width mismatches at junctions. The only remaining short legs are
  0.01-0.19 mm, where a trace lands on an off-grid pad centre inside the pad or via copper.
- No new pour islands on B.Cu, In1 or In4. DRC 0 / 0 unconnected / 0 parity. Nothing on In2/In3.

![](d18_gate_top.png)
![](d18_gate_bot.png)
![](d18_lower_bot.png)
![](d18_buck_top.png)
![](d18_buck_bot.png)
![](d18_inner1.png)
![](d18_inner4.png)

## D19: R70 (Q3 gate resistor) out of the VBUS path

You flagged that R70 and its GateBHigh loop were cutting through the top VBUS pour that feeds the high-side
drains from the bulk caps. R68 and R72 sit right at their FETs' gate pads, but R70 couldn't: Q1's
courtyard ends at y 97.62 and Q3's starts at 97.80, so there's no legal spot between them. The only legal
top spot is just right of Q3's courtyard. Its GateBHigh trace looped out around it, and the pour inside
the loop was a dead end.

Checked and rejected:
- Bottom under the gate: Q4's courtyard is identical, and the pour there is the low-side GND return.
- Driver end at U1: nearest legal spot is 2.6 mm from the GHB pin.
- Via-in-pad to In1: In1 and In4 both carry a vertical bus (DISCO_BUS, GateAHigh, PhaseA) in the way.

Now: R70 is vertical at (140.9, 98.47), hugging Q3's courtyard. GateBHigh (y 98.15, level with the drive
via) and Q3_G (y 98.58, into the gate pad) run as a parallel pair, 0.43 mm c-c, along the courtyard edge.
That makes one thin horizontal band, parallel to the current flowing from the caps to the drains, with
no loop. The VBUS neck between R70 and the bulk-cap pad goes from about 0.65 mm to 1.1 mm. The GateBHigh
In1 U-turn at the via is gone too.

![](d19_pcb_top.png)

DRC 0 / 0 unconnected / 0 parity. Nothing on In2/In3.

## D20: Q1/Q2 stack up 0.55 mm; R70 moves into Q3's gate void (VBUS path fully open)

D19 was still cramped, and the bulk caps can't be rearranged, so this makes a legal slot for R70 at Q3's
gate. The whole Q1/Q2 stack moved up 0.55 mm:
- Q1 and Q2 (a stacked pair), plus R68 and R69.
- Q1_G and Q2_G, the gate vias beside R68/R69, and the vias in Q1/Q2's pads.
- The tops of the PhaseA pour (F/B), the SenseA pour (B), and both lead-solder mask openings.

J11's castellation holes and the 3x4 PhaseA lead-stitching via array stay where they were. The Q1/Q3
courtyard gap grows from 0.18 to 0.73 mm.

R70 now sits horizontally at (138.98, 97.45), in the void the gate pad and drive via already needed.
GateBHigh drops straight down to the drive via, and Q3_G straight down into the gate pad. No gate copper
is left in the VBUS pour between the bulk caps and the drains (D19's pair and resistor are gone).

- Re-laid only the three dragged inner-layer chains: PhaseA sense and GateAHigh on In1, and the GateALow
  stub. All 45/90 at matched widths; audit clean.
- No new orphan islands. The pre-existing top GND orphan by the rim between Q1 and Q3 grew 1.7 -> 3.0 mm2.
  It can't be stitched without cutting phase copper, so it's just unfilled.
- Top VBUS copper in the cap-to-drain area (x 137-145, y 96.5-102): 22.9 (D18) -> 23.5 (D19) -> 24.4 mm2.
  More importantly, the narrow neck next to the caps is gone.

![](d20_pcb_top.png)
![](d20_pcb_bottom.png)
![](d20_pcb_in1.png)

DRC 0 / 0 unconnected / 0 parity. Nothing on In2/In3. `export/` regenerated (position files changed).

## D21: TVS5200 flat-clamp TVS on VBUS (hot-plug protection)

From the power-path review: the VBUS input is ceramic-only (4x 10 uF 100 V). Plugging a live 48 V cable into
that rings the bus. A simulation with 0.5-1 uH cable inductance and 0.02-0.3 ohm cable resistance peaks at
50-91 V, and at 70-76 V for a typical 5 A cable. That is above the 60 V FETs and the DRV8328's 65 V PVDD
abs max. A conventional 48 V TVS clamps at 77-80 V and barely changes the peak.

**Part:** TI **TVS5200VEBR**, DigiKey 296-TVS5200VEBRCT-ND.
- 52 V standoff (doesn't conduct at 48 V), 54 V breakdown min.
- **60 V max clamp**; 1875 W / 30 A (8/20 us). TI lists 48 V USB-C EPR as a target application.
- DFN1616 package, 1.6 x 1.6 mm.

**Footprint:** new `compact:TI_VEB0006A_DFN1616`, from the datasheet land pattern (SLVSIH0 p.16):
- 6x 0.5 x 0.2 mm pads, 0.5 mm pitch, pad columns 1.5 mm apart centre to centre.
- Non-solder-mask-defined (+0.05 mm mask), 1:1 paste.
- Pads connect solid, because 0.5 mm thermal spokes can't attach to 0.2 mm pads.

**Board:** D5 on top at (154.0, 94.7), about 3-4 mm from J1's VBUS pins.
- Pins 4-6 sit on the VBUS pour edge; pins 1-3 are on the top GND pour.
- Two GND through vias beside the GND pads tie it into the planes.
- The pad columns are bridged with short bars.
- Symbol `bd_compact:TVS5200` on the Power sheet, VBUS to GND.

**Caveats:**
- With a very low-resistance cable, hot-plug peaks could exceed the 30 A surge rating. Bench-test hot-plug with
  the real harness, or plug in cold (cable first, then turn the supply on).
- A TVS can't absorb sustained regen. Firmware still has to watch VBUS and limit braking current.
- There's no 3D model for this package yet.

![](d21_pcb_top.png)
![](d21_sch.png)

DRC 0 / 0 unconnected / 0 parity. ERC 81, unchanged. No new orphan islands.

## D22: INA4290 (high-side only) -> 3x INA241A5 low-side, bidirectional current sense

The review found U2 (INA4290A5) couldn't work here. Its input common-mode range is 2.7-120 V (datasheet 6.3),
but the shunts R3-R5 are low-side, so its inputs sit at about 0 V. It is also unidirectional. It is replaced by
three **TI INA241A5IDDFR** (DigiKey 296-INA241A5IDDFRCT-ND, about 2.9k in stock):

- -5 V to 110 V common mode, so the low-side node ringing below ground is covered.
- Bidirectional. REF1 = VDDA and REF2 = GND put zero current at VDDA/2, with no reference buffer.
- 200 V/V: VOUT = 1.65 V + 60 mV/A, about +/-24 A usable, which you said is plenty.
- 1 us settling to 1%, PWM rejection, and +/-10 uV offset max (about 33 mA).

**Schematic** (Predriver & Gain Stage sheet):
- U7/U8/U9 for phases A/B/C, each with a 100 nF 0201 on VS (C46-C48).
- Same hierarchical labels as before, so the parent sheet is unchanged.
- Removed the INA4290 feature list, its layout figure and the 500 V/V shunt table; added a scaling note.
- **Phase B (U8) inputs are swapped for layout** (SenseB on IN-, SenseBReturn on IN+). Its output is inverted:
  1.65 V - 60 mV/A. **Firmware must negate channel B.** This is noted on the schematic.

**Footprint:** new `compact:TI_DDF0008A_SOT-23-8`, from TI's DDF0008A example layout: 1.05 x 0.45 pads, 0.65 pitch,
rows 2.6 mm apart. It is tighter than KiCad's generic SOT-23-8.

**Board:**
- U8 at (149.4, 107.5) and U7 at (149.6, 111.7), both rotated 90 degrees, where U2 was. U9 is at (153.0, 111.45).
- IN pins face the existing sense fan-in; OUT faces U3.
- Most of the original U2 fan-in (vias and inner-layer runs) is reused; only the last hops were re-laid. Specifics:
  - SenseB gets a micro/through via pair.
  - Phase C goes in on In1 from the original vias.
  - SenseAGained runs on F under U9's body into its existing via.
  - U7's VDDA drops to the bottom and back to the U8 VDDA via.
- GND: U7 and U9 have via-in-pad GND. U8 grounds through a micro via to In1.
- C46 and C47 are on the bottom next to their VDDA vias, and C48 is on the bottom next to U9's.
- The U3 decoupling group's GNDD was cut off from the main GNDD pour by the new parts. It is reconnected to
  U3's exposed pad (10 mm bridge, F/B, 0.2 mm).
- New via-in-pad are marked filled and capped.
- Everything is 45/90. One SenseCGained In1 segment stays at 0.15 mm next to 0.2 mm, because it can't widen
  there without breaking clearance.
- A few small new unfilled pour pieces (up to 2.7 mm2) are just empty copper, not dangling.

![](d22_sch.png)
![](d22_pcb_top.png)
![](d22_pcb_bottom.png)
![](d22_pcb_in1.png)
![](d22_pcb_in4.png)

DRC 0 / 0 unconnected / 0 parity. ERC 89: the 81 baseline plus 8 more copies of the existing library-drift
warning on the new power symbols and caps. Nothing is routed on In2/In3. `export/` and the renders are regenerated.

## D23: solid ground on the high-current pads; R3 and C25 return vias

From the power-path review:

- **Solid pour connection** (was 4 x 0.5 mm thermal spokes):
  - Shunts R3-R5 (both pads).
  - Bulk caps C25 and C30-C32 (both pads).
  - The USB-C GND and shield pins on J1/J2.
  - Set as a footprint pad property in `compact:R_1210_3225Metric`, `compact:C_1210_3225Metric` and
    `usb4110:GCT_USB4110GFA` (used only by these parts) and on the board. No DRC rules changed.
- **R3 (phase A shunt) GND pad:** 0 -> 6 vias in the pad. Before, phase A's low-side current returned through
  spokes and bottom copper. R4 has 8 and R5 has 4. There's no legal spot for more on R5, and the left column
  of R3's pad is blocked by inner-layer sense routing.
- **C25 (bulk cap nearest the buck input) GND pad:** 0 -> 5 vias in the pad, so the buck input loop returns
  straight to the planes.
- All new via-in-pad are marked filled + capped.
- No new pour islands. DRC 0 / 0 unconnected / 0 parity. Nothing on In2/In3.

![](d23_shunts_bot.png)
![](d23_caps_top.png)

Renders refreshed (`renders/`), including isometric top and bottom views.

## D24: BOM fixes, shunt part check, footprint checks against the datasheets

- **L1:** its MPN and DigiKey fields were swapped. Now MPN AOTA-B201610S3R3-101-T,
  DigiKey 535-AOTA-B201610S3R3-101-TDKR-ND (schematic, board and `export/bom.csv`).
- **R3-R5 shunt:** the old MPN, Ever Ohms SR120620F0M30SZ (LCSC C5119461), is a **1206** part, 0.3 mOhm +/-1 % 2 W.
  - Added a DigiKey-stocked equivalent: **Stackpole HCS1206FTL300** (HCS1206FTL300CT-ND, about 25k in stock,
    AEC-Q200). MPN and DigiKey now point to it; the JLCPCB field keeps C5119461 as the assembly alternate.
  - Both datasheets give the same recommended land: 2.10 x 1.80 pads, 1.40 gap.
- **Open: the board still uses the 1210 footprint** (1.12 x 2.65 pads, 1.8 gap).
  - The pads do cover the part's terminals; the heel edge falls about 0.1 mm short.
  - They are 1 mm wider than the body, so the part can skew during reflow, and much shorter than recommended.
  - The datasheet footprint doesn't drop in: each pad grows 0.29 mm outward. That runs into TH1 and its via,
    the Kelvin net ties NT3/NT4/NT5, and (on R3) the board edge. It needs a small re-layout of that area.
- **Footprint checks against the datasheets (mm grids):** TVS5200 and INA241 match TI's land patterns. The shunt
  image shows the board pads against the datasheet land and the part outline.

![](d21_footprint_vs_datasheet.png)
![](d22_footprint_vs_datasheet.png)
![](shunt_land_vs_datasheet.png)

DRC 0 / 0 unconnected / 0 parity. ERC 89 (unchanged).

## D25 reverted; D26: shunts on a trimmed 1206 land at their original positions

D25's full 2.10 mm datasheet pads forced R3-R5 toward the FETs. The sense pads then ran about 1.25 mm under
the FET outlines and R3's body touched Q2. D25 is reverted.

D26 keeps the shunts where they were (shunt-to-FET body gap 0.37-0.48 mm, as before). New footprint
`compact:R_Shunt_1206_3216Metric_Trim` (Stackpole HCS1206 / Ever Ohms SR1206):
- **Kept from the datasheet:** pad width 1.80 and gap 1.40 (inner edges at +/-0.70, 0.1 mm of heel under
  each 0.8 mm terminal).
- **Toes trimmed to fit:**
  - Pad 1, sense/FET side: 1.30 long, ending flush with the FET body edge, with a 0.4 mm fillet past the part.
  - Pad 2, GND/hole side: 1.40 long, with a 0.5 mm fillet past the part. R4 limits this: its GND pad is
    0.40 mm from the hole edge (min 0.30). R3 and R5 have 0.63 and 0.82 mm.
- **Current:** the part is rated 2 W, about 80 A at 0.3 mOhm; +/-24 A dissipates 0.17 W. Both pads connect
  solid to the pours with in-pad vias.
- **Kelvin net ties (NT3-NT5) and IN+ taps** sit at the new inner edges; the short sense chains are re-laid
  at 45/90.
- **TH1** moved above R3, with its GND pad tied into R3's GND pad. The NTC signal routes outside R3's pad to
  the existing via, so no new via.
- DRC 0 / 0 unconnected / 0 parity. No new islands. Nothing on In2/In3.

![](d26_pcb_bottom.png)
![](d26_pcb_in4.png)
![](d26_3d_bottom.png)

## D27: odd-shaped traces straightened; full per-layer review images

You spotted two strange traces on In4. A scan of every copper chain on the board for sharp turns (90 degrees
or more), U-turns/hooks and big detours found four real ones, all now simple straight / 45-degree runs:

| Net | Layer | Was | Now |
|---|---|---|---|
| SenseAReturn (NT5 -> sense bus) | In4 | hook: down, 45 east, then back west | down, one 45 west, straight |
| GateCLow (R73 via -> U1) | In4 | east, down, then 45 (the jog) | east, then a single 45 into U1's via |
| GateCHigh (U1 -> R72 via) | In1 | went up past the via and came back down (8.8 mm for 2.5 mm) | one 45 run (2.5 mm) |
| GND R12 -> C39 (buck FB area; original design) | F | 3 wiggles + hook (4.8 mm) | straight down + one 45 (3.1 mm) |

Full-board per-layer images (green = fixed now, orange numbers = please confirm, yellow dashed = unfilled pour
island of 2 mm2 or more):

![](layer_F.png)
![](layer_In1.png)
![](layer_In2.png)
![](layer_In3.png)
![](layer_In4.png)
![](layer_B.png)

![](d27_in4.png)
![](d27_in1.png)
![](d27_top.png)

DRC 0 / 0 unconnected / 0 parity.

## D28: pour clearance restored around U3 (DRC rule scope bug)

You noticed the GND pour hugging traces around U3. Cause: the "RP2354 fine-pitch escape" rule I added in
fd6efed (first DRC cleanup) lowered clearance to 0.1 mm for **anything** inside U3's courtyard, on every layer,
including the GND/GNDD pours. So the pours filled to 0.1 mm around traces and vias there (about 0.11 mm gaps on
In1, In4, F and B), instead of 0.2 mm.

Fix: the rule now applies only to non-zone items where one of them is a U3 pad, which is what the 0.4 mm-pitch
pins actually need. Pours and other traces there are back to their full 0.2 mm zone clearance. DRC is still
0 / 0 / 0, so nothing else relied on the loophole. Some unfilled pour slivers near U3 changed size as the pour
pulled back; the layer images are regenerated.

![](d28_In1.png)
![](d28_In4.png)
![](d28_F.png)
![](d28_B.png)

## D29: NTC loop removed (R67 moved onto the NTC line)

Item #1 from the layer review: NTC_ADC went R67 -> U3 pin 43 with a 5.2 mm loop. Cause: pin 43 escapes to the
southwest, and the SenseCGained and SenseBGained outputs run west directly below it, while R67 sat south of both.
The trace had to go west past their ends and come back.

R67 (10 k NTC bias) moved to (150.4, 107.0), vertical, north of those two traces and on the NTC path. The net is
now one run: NTC via -> 45 -> R67 pad 1 -> east -> short 45/45 entry into pin 43 along its escape direction.
Via-to-pin went from about 10 mm to 6.6 mm with no loop. R67's VDDA pad reaches the VDDA via through one
through via and a 1.2 mm top-side stub.

![](d29_bottom.png)
![](d29_top.png)

DRC 0 / 0 unconnected / 0 parity. Nothing on In2/In3. Layer images refreshed.

## D30: SenseCGained full width around the VDD via

Item #6 from the layer review: one In1 segment of SenseCGained (U9 output) was 0.15 mm next to 0.20 mm because it
passed a VDD via with only 0.14 mm to spare. It now bends around the via's east side (east, one 45, north) at
full 0.2 mm width, 0.21 mm from the nearest copper. The top-side stub into the microvia is 0.2 mm too.

![](d30_in1.png)

DRC 0 / 0 unconnected / 0 parity.

## D31: U8 (phase-B amp) inputs back to normal polarity; SenseB V-dogleg removed

Items #4 and #5 from the layer review. D22 had swapped U8's inputs for layout, so channel B read inverted and
SenseB made a V-shaped detour around the SenseC via.

- **Rotating U8 doesn't help.** Rotating the SOT-23-8 moves both inputs to the other side of the chip rather
  than swapping them, and drags OUT/VDDA/GND with them.
- **Instead, a layer-change crossing between U8's pin rows:**
  - SenseB comes up through a via at (147.97, 107.3), then runs north and one 45 into pin 8 (IN+).
  - SenseBReturn comes up through a via at (148.42, 107.45), then runs straight south into pin 1 (IN-).
  - On In4 the two stay side by side; they cross only by changing layers.
- **SenseC's via moved** from (148.45, 107.95) to (147.95, 108.0), because it sat on pin 1's path. Its In4/In1
  joins are re-laid.
- **Schematic:** U8's labels are back to SenseB on IN+ and SenseBReturn on IN-. The "firmware must negate
  channel B" note is removed.
- All three phases now read VOUT = 1.65 V + 60 mV/A with the same polarity.

![](d31_top.png)
![](d31_in4.png)
![](d31_in1.png)
![](d31_sch.png)

DRC 0 / 0 unconnected / 0 parity. ERC 89 (unchanged). Layer images refreshed. Items #2 (R4 hole gap, accepted)
and #4/#5/#6 are closed; #3 (SenseA jog) is left as is.

## D32: SenseA snug into U7

Item #3 from the layer review: SenseA swung about 1 mm west to x 146.5 and came back into U7 pin 8 (6.9 mm). It is
re-routed tight to the parts: down from its via, one 45 around the SenseB/SenseC vias, down, and one 45 into pin 8
(about 3.9 mm, 0.2 mm wide). The 2.8 mm2 GND pocket the old swing walled off is now part of the top pour.

![](d32_top.png)

DRC 0 / 0 unconnected / 0 parity. All numbered layer-review items are now closed. Layer images refreshed.

## D33: SenseA threads between the two vias; SenseAReturn runs snug beside it

Follow-up to D32:
- **SenseA** now passes between the SenseC and SenseCReturn vias. Their copper edges are 0.51 mm apart; a
  0.2 mm trace needs 0.50 mm, so it crosses the gap on a 45 through the midpoint (0.153 mm to each via).
  Path: down from its via, 45 through the gap, down, 45 into U7 pin 8. Length 3.9 mm.
- **SenseAReturn** (U7 pin 1) was still on its old wide western path. It now runs down west of the SenseCReturn
  via, steps in beside SenseA at 0.35 mm centre-to-centre (0.15 mm gap), passes pin 8, and 45s into pin 1.
  Length 6.8 mm, 0.17 mm from the nearest other copper. The two now route as a tight pair, as a Kelvin pair should.

![](d33_top.png)

DRC 0 / 0 unconnected / 0 parity. No new pour islands. Layer images refreshed.

## D34: rotational key notch in the rim (for rim-clamp mounting)

The board has no room for mounting holes (about 1 mm clear radius at best), so the plan is to clamp at the rim:
screws in the housing just outside the 30 mm edge, with heads or tabs overlapping the rim. Rim clamps don't stop
rotation, so this adds a locating feature:

- **U-notch in the outer edge** at 95 degrees (6 o'clock, roughly opposite the USB-C connectors): 1.2 mm wide,
  0.8 mm deep, with a R0.6 rounded bottom (millable). A matching rib in the housing drops into it.
- **Second locating point:** the USB-C mouths sit at the rim (bodies start 0.11 mm inside the edge), so the
  housing's plug opening pins the opposite side. That gives two locating points about 180 degrees apart.
- **Depth:** limited to 0.8 mm by nSLEEP on In1, which passes 0.3 mm below the notch (the edge-clearance minimum).
  No copper moved and no pour islands changed.

![](d34_top.png)
![](d34_in1.png)
![](d34_notch_3d.png)

DRC 0 / 0 unconnected / 0 parity. Revert this commit to drop the notch.

## D35: flush flat under the USB-C connectors

So the board's round edge doesn't stick out past the connector face: the rim is cut flat at the USB4110 mating
face. The footprint's fab outline puts that face at y = 85.38, and the circle peaked at 85.00.
- The flat runs from x 146.65 to 153.36 (6.7 mm), all within the connector's 8.94 mm width, and removes at most
  0.38 mm of board.
- The nearest USB pads start at y 87.2, so no copper moved. Pours pull back automatically, and no islands changed.
- Both stacked connectors (J1 top, J2 bottom) share the same face line.
- The housing's USB opening can now sit tight against a flat board edge.

![](d35_top.png)
![](d35_usb_3d.png)

DRC 0 / 0 unconnected / 0 parity. Revert this commit to restore the round edge.

## D36: shunt GND stitching cleaned up for the new 1206 pads

After D26 shrank the shunt pads, the old ground vias no longer matched them: 4 straddled a pad edge (solder wicks
into a half-covered hole) and 7 sat right at the mask edge. R5 had none inside its pad. Now:
- Every via that straddled or crowded a GND-pad edge is removed.
- The NTC trace on In1, which ran under the R3 and R4 GND pads, is re-routed around them (13.8 mm, same layer).
- Regular in-pad grids (0.5 mm pitch or more). Through vias are marked filled + capped; laser microvias are
  copper-filled by the HDI process anyway (as in D12):
  - **R3:** 3 through + 2 In4-to-bottom microvias. Its inner column sits under C30's VBUS pad on top, so only
    microvias fit there. One spot was dropped for the NT5 net-tie.
  - **R4:** 5 through (one dropped for the NT4 net-tie), plus 6 existing GND vias within 1 mm in the pour.
  - **R5:** 1 through. The sense bus runs under its pad on In1 and In4, and there are no further legal spots,
    through or micro. It has 3 more GND vias within 1 mm in the pour, and the pad connects solid to the pour.
- Nothing straddles or crowds a pad edge anymore.

![](d36_bottom.png)
![](d36_in1.png)

DRC 0 / 0 unconnected / 0 parity. No pour islands changed.

## D37: NTC off In1 (pour whole again); TH1 moved beside R5

You pointed out that D36's 13.8 mm NTC run on In1 split the In1 ground pour. Instead of re-routing it, TH1 moved so
the NTC signal never needs In1:
- **TH1** is now on the bottom at (146.25, 105.15), right beside R5's GND pad. Its GND pad ties into R5's GND pad
  (thermal bond to the phase-C shunt; it was bonded to R3/phase A before). R5 and Q6 are the same kind of
  hotspot.
- **NTC_ADC** is now bottom-layer only: TH1 to R67 (4.9 mm, 45/90) to U3 pin 43. The whole In1 run and both of
  its vias are removed, so **In1 has no NTC copper at all** and its pour is continuous again.
- One 1.0 mm2 unfilled GND pocket remains on the bottom between the NTC trace and SenseCReturn. There's no legal
  via spot inside it, and it's empty copper, not floating copper.

![](d37_in1.png)
![](d37_bottom.png)

DRC 0 / 0 unconnected / 0 parity.

## D38: local routing cleanup (right angles, wiggles, short detours)

You asked for every layer to be scanned for right angles and locally inefficient routing. A scan (`localscan`)
flagged 90 degree corners, sideways wiggles under 0.25 mm, and short detours (path at least 1.4x the direct distance).
The annotated before-images are `localscan_<layer>.png`.
- **Automatic shortcutting** straightened 27 chains with octilinear shortcuts, and each change was clearance-checked.
  Five of them (PhaseB, DISCO_BUS_OUT, DISCO_BUS_IN and SenseCReturn on In1, plus SCLK on In4) made or grew GND pour
  islands, so those were put back as they were. Pour islands match the pre-D38 baseline on every layer.
- **PhaseB (In1)** corner chamfered to 45.
- **nSLEEP (In1)** now leaves its via in one 45 degree run to the horizontal, with no vertical stub and no corner.
  To make room, the DISCO_BUS_IN via moved 0.63 mm left (154.87 to 154.24). Its In1 notch is gone: it's now one
  diagonal and a short drop. The bottom-side approach runs under the DISCO_BUS_OUT via.
- **SenseCReturn (bottom)** used to run 0.2 mm above U1's top pin row, which cut the GND pour off around the package.
  It now tucks under R5's GND pad (y 105.56, the DATA 0.15 mm clearance), then runs one diagonal past TH1. GND now
  wraps continuously around U1's top edge. The small unfilled pocket from D37 (between NTC_ADC and SenseCReturn,
  no legal via spot) grew from 1.0 to 1.2 mm2.

![](d38_senseCret_B.png)
![](d38_nsleep_In1.png)
![](d38_discoin_B.png)
![](d38_full_In1.png)
![](d38_full_In4.png)
![](d38_full_B.png)
![](d38_full_F.png)

What's still flagged (`d38after_<layer>.png`):
- USB and XIN/XOUT were skipped on purpose (pair and length matching).
- The original PWM and SCLK bus wiggles were left alone.
- The In4 sense fan-in beside the shunt vias still has these, where every move so far broke clearance or the pour:
  - SenseA: a 1.5 mm detour.
  - SenseB, SenseC: small wiggles.
  - SenseBReturn: a 90 degree drop into its via.

DRC 0 / 0 unconnected / 0 parity.

## D39: drop the board NTC; FET temperature from the RP2350's internal sensor

**Why.** The schematic review (finding H1) showed nothing on the board measures VBUS. Firmware can't limit regen,
and the TVS5200 only handles about 0.5 W continuous. All four RP2354A ADC inputs were in use: three phase
currents plus the NTC on GPIO29. VBUS sensing matters more than a second temperature reading, so GPIO29 goes to a
VBUS divider (next delta, D40). TH1 had to go.

**What I tried to replace TH1 with.** The smallest in-stock I²C sensors across vendors (TI, Maxim/ADI, NXP,
Sensirion, ams, ST) that run from 3.3 V:
- **MAX31875:** WLP-4, 0.84 × 0.84 mm, −55 to 150 °C, ±2 °C to 100 °C. This was the best fit.
- **TMP108:** 0.76 × 1.16 mm.
- **TMP119:** 0.95 × 1.49 mm, ±0.2 °C.
- **TMP114** is smaller still, but needs a 1.8 V rail.

A sensor needs SDA, SCL, VDD and GND brought to U3. I searched every legal bottom-side spot (blue tint below) and
tried to route each candidate:
- **Spots 1–8 (near the FETs and shunts, the only places that read FET temperature well):** every route has to pass
  U3's SW corner. That corner is packed on all routed layers: the three amplifier outputs, VDD/+1V1/VDDA vias,
  DISCO, PWM_PHASE_C and nFAULT on In4. The routes the router found either cut a strip of pour along the hole, left
  a large unfilled area on In4 under the hole, or went 55 mm around U3 on In1.
- **Spot 9 (SW of U3):** only one of the two I²C lines can escape that face.
- **Spot 10 (NE of U3, GPIO2/3):** routes cleanly on the bottom layer (2.6 / 3.7 mm). But it's 22 mm from the FETs,
  so it would only read board temperature.

![](d39_sensor_spots.png)

**Decision.** Use the RP2350's internal temperature sensor (ADC channel 4, needs no pin). On a 30 mm board with
two solid ground planes (In2/In3), the die tracks overall board temperature. Like spot 10, it can't see the FETs
directly. Caveats for firmware:
- The die reads a few °C above the board from its own dissipation (about 0.1 W).
- It lags the FETs during fast current steps. Pair it with an I²t estimate from the phase currents
  (R_DS(on) ≈ 3.3 mΩ hot, per the review) rather than relying on it alone for short overloads.
- The DRV8328's thermal shutdown is still the hard backstop.

**Changes:**
- Schematic: TH1 (NTC) and R67 (its 10 k pull-up) removed; GPIO29/ADC3 marked no-connect with a note that it's
  reserved for the D40 VBUS divider.
- Board: TH1, R67 and the whole NTC_ADC trace (TH1 → R67 → U3 pin 43) removed. R67's VDDA feed (one via and its
  top-layer stub) and TH1's ground stub to R5 also removed.
- Side effect: the bottom pour refills where the NTC trace was. The two pockets it created (1.2 mm² GND beside R5,
  0.6 mm² GNDD by U3) are gone. No new pour islands on any layer.

![](d39_sch.png)
![](d39_bottom.png)
![](d39_top.png)

DRC 0 / 0 unconnected / 0 parity. ERC 89 (unchanged baseline).

## D40: VBUS sense divider on GPIO29/ADC3

Closes review finding H1. Firmware can now read the bus voltage, so it can limit regen braking before VBUS reaches
the TVS5200's 52 V standoff (about 0.5 W continuous in that package).

**Circuit:**
- **R67, 1 MΩ 1 % 0603** (RC0603FR-071ML, JLC C105578), VBUS to node. It has to be 0603: it sees about 57 V, and
  0201 parts are only rated for 25 V.
- **R78, 49.9 kΩ 1 % 0201** (RC0201FR-0749K9L, C138136), node to GND.
- **C49, 10 nF X7R 0201** (GRM033R71E103KE14D, C85930), node to GNDD, near the ADC pin.
- Scale: 60 V reads 2.85 V, full scale is 69 V, 21 mV per ADC count. The divider draws 57 µA (3.4 mW). The filter
  time constant is 0.48 ms, fast enough for regen control, and the cap keeps the ADC's sampling kick off the 47 kΩ
  source.

**Routing (two options tried, impact checked for each):**
- **A, chosen. Divider at the VBUS entry.**
  - R67 straddles the edge of J2's bottom VBUS pour; R78 is beside it, tied solid into the GND pour.
  - The sense line runs on the bottom down the right side of the centre hole, hugging the hole keepout, so no pour
    strip is left between them.
  - One through via hops to In1 under U3's corner, a second brings it back up to C49, and the line enters pin 43
    with a single 45° along the pad's axis. On the bottom it runs snug above SenseBGained, so no pour pocket forms
    at U3 (the first attempt made a 0.6 mm² wedge there).
  - Pour impact: no new islands on any layer. The only change is an existing top-side GNDD pocket by test pad J8,
    which shrinks from 1.3 to 1.1 mm² because the via sits in it.
- **B, rejected. VBUS tapped at the FET side** (a via into the top VBUS pour between shunts R4 and R5).
  - The sense run is shorter (11 mm), but R67 lands on the D36 shunt stitching vias and R4's courtyard. There is
    only about 1.7 mm between R4 and R5.
  - The VBUS through-via also strands 1.1 mm² of In4 pour among the sense-bus traces.

![](d40_sch.png)
![](d40_bottom.png)
![](d40_in1.png)
![](d40_top.png)

Option B, for reference:

![](d40_optB_bottom.png)
![](d40_optB_in4.png)

DRC 0 / 0 unconnected / 0 parity. ERC 90 (baseline 89, plus the same symbol-library warning every C_Small already
has). Firmware: GPIO29 is ADC3, and V_BUS = V_adc × 21.04.

### D40 fix-up: schematic parity

The new change-report tool (`hardware/tools/changereport.py`) found that D40 had **1 schematic-parity warning**,
not the 0 stated above: R67's Description field was empty on the board and read "Resistor, small symbol" in the
schematic. My DRC summary only printed the first two lines, so I missed it. R67 and R78 now carry the schematic's
Description. DRC 0 / 0 / 0 parity.

The full D40 change report (DRC before/after, every changed layer, 3D bottom, schematic) is below, followed by the
same report for the rejected option B, which shows its 9 violations marked:

![](d40_report.png)
![](d40_optB_report.png)

## D41: VBUS divider moved beside C44, out of the J2/hole ground neck

You pointed out that D40's divider (R67/R78) and the start of its sense line sat in the narrow bottom-side GND neck
between the corner of J2's VBUS pad and the centre hole. That neck carries ground around that end of the connector.
(The image with R67 between the shunts was the rejected option B; it was never on the board.)

**New location:**
- **R67** (1 MΩ 0603) is now vertical beside **C44**, U4's input cap on the bottom near the board edge. A short
  VBUS trace ties it to C44's VBUS pad.
- **R78** (49.9 kΩ) sits beside it with its GND pad tied solidly into the pour.
- The sense line drops to **In1** next to the divider and runs inside the board, east of the USB_IN pair. It comes
  back to the bottom layer by the hole and joins the existing hole-edge run to C49 and pin 43, which is unchanged.
  Total length is about 14 mm.
- The J2 neck is solid ground again (bottom layer).

**Remaining cost, for your review:** where the line comes back to the bottom by the hole, it closes off a **3.0 mm²**
patch of GND pour. The patch is bounded by the sense line, the GNDD trace from the via at (156.26, 97.19), and the
GNDD zone edge, so it carries no return current. Ways I tried to avoid it, none of which worked:
- Moving that GNDD via so the pour can flow through: every legal position strands 3.8–3.9 mm² of top-side pour
  instead, because that via sits between two pours.
- Keeping the line on In1 down to y ≈ 99.7: there is no legal through-via spot there (U6's footprint on top and an
  In2 VDD trace are in the way).
- A GND stitching via inside the patch: the only legal spot is on the far side of the GNDD trace.

![](d41_report.png)

DRC 0 / 0 unconnected / 0 parity. No other pour changes on any layer.

## D42: VBUS sense run under U4 moved from In1 to In4

A pcb-studio review of D41 found a problem: the new sense-line run on **In1**, from the via by R67 at (161.7, 94.2)
to the via by the hole at (156.3, 96.6), cut a slot about 6.4 mm long in the In1 ground plane. In1 sits 0.1 mm
under F.Cu, and the slot ran directly beneath U4 (TPSM365R6), across its input loop between the VIN pads and the
GND pad.

That run is now on **In4**, between the same two through vias. Only the layer changed: same path, same vias.
In4 has room there, and the In1 ground plane under U4 is solid again. In4's pour picks up the slot instead, but
In4 sits far from the buck's switching loop and has the solid In3 ground plane next to it.

![](d42_report.png)

DRC 0 / 0 unconnected / 0 parity. No pour islands created or removed on any layer.

## D43: J1 snapped onto J2 so the shared peg holes coincide

J1 (top USB-C) sat 1.3 µm / 4.6 µm off J2 (bottom USB-C), so the two Ø0.65 NPTH peg holes they share were
near-duplicates in the drill file (X147.109 Y91.665 next to X147.11 Y91.66). J1 is now at **(150, 91.66)**, the same
position as J2. J2 did not move. Nothing was rerouted: the J1 pads shifted under 5 µm and all tracks stay connected.

- `compact-NPTH.drl` now has two identical hits per hole (was two hits a few µm apart).
- Every J1/J2 GND pad is 0.1751 mm from the peg hole (was 0.1704 / 0.1751 / 0.1797). That gap is the GCT USB4110
  land pattern and is unchanged by this delta.

![](d43_report.png)

**DRC 2 warnings / 0 unconnected / 0 parity (was 0 / 0 / 0).** Both warnings are `holes_co_located`: "NPTH pad of J1"
on "NPTH pad of J2", one per shared hole. This is KiCad reporting exactly what this delta does on purpose; before,
the holes were a few µm apart and fell under the existing "USB-C shared peg holes" rule instead. No DRC rules or
exclusions were changed. No pour islands created or removed. `export/` regenerated.

## D44: DRC exclusions for the shared J1/J2 USB-C peg holes

D43 left two `holes_co_located` warnings, one per Ø0.65 NPTH peg hole that J1 (top) and J2 (bottom) share. The owner
accepted the stacked receptacles, so both are now excluded in `compact.kicad_pro` (`drc_exclusions`), each with a
comment. The exclusions name the two hole pairs by position and pad; any other co-located hole still warns.
`holes_co_located` severity and `compact.kicad_dru` are unchanged, and the board file is untouched.

![](d44_report.png)

DRC 0 / 0 unconnected / 0 parity (2 excluded). `changereport.py` now leaves excluded violations out of its counts.

## D45: USB-C pad-to-peg-hole rule converted to a JLCPCB vendor exception

The existing `compact.kicad_dru` rule "USB-C pad to peg hole" (hole_clearance 0.15 mm between J1/J2 items) is now a
pcb-studio vendor exception: renamed "Vendor exception: USB-C pad to peg hole" with the `# @vendor-exception` header
(reason, `vendors: JLCPCB`, approved Greg Balke 2026-10-11). Constraint and condition are unchanged, so the project
DRC behaves as before; pcb-studio now re-applies the rule after the JLCPCB rule sets, waiving their 0.2 mm
hole-to-copper limit for the J1/J2 GND pads (0.1751 mm, GCT USB4110 land pattern). The board file is untouched.

![](d45_report.png)

DRC 0 / 0 unconnected / 0 parity (2 excluded). `pcbstudio check` passes (1 vendor exception, valid). JLCPCB HDI
10 -> 2 and JLCPCB standard 53 -> 45 (the 8 hole_clearance findings are waived). PCBWay is not named in the exception
and still reports the same 8.

## D46: R67 stale footprint fields removed

R67 (VBUS divider top, 1 MΩ 1% 0603, Yageo RC0603FR-071ML) still carried six fields on its board footprint from the
49.9 k resistor it was copied from: `D1N Digikey`, `D1PN P49.9KHCT-ND`, `MFN Panasonic`, `Maximum Power 0.0625W`,
`Resistance 49k9` and `Tolerance 1%`. A BOM built from those would have put a 49.9 k part in the 1 MΩ position
(about 30 V on the ADC pin at a 60 V bus). They are removed, so the footprint now has the same fields as the
schematic symbol and as R78: Value, MPN, Digikey (empty), JLCPCB. The schematic was already correct and is untouched;
no copper, placement or rule changed.

`JLCPCB C105578` checked against the JLC parts database: Yageo RC0603FR-071ML, 1 MΩ ±1 %, 0603, 100 mW, 75 V.

![](d46_report.png)

DRC 0 / 0 unconnected / 0 parity (2 excluded). `pcbstudio check` passes (1 vendor exception, valid).

## D47: F.Silkscreen text dropped, three-dot logo kept

The `Betz Rekindled / May 2026` text on F.Silkscreen (0.508 mm high, 0.1016 mm line) was below JLCPCB's silkscreen
limits (height >= 1.0 mm, line >= 0.15 mm), and a min-size version fits nowhere near that spot. The owner chose to
drop it. The three-dot logo right above it (three filled Ø0.86 mm dots) was already on the board and is unchanged,
so it is now the only marking there. No copper, placement or rule changed.

![](d47_report.png)

DRC 0 / 0 unconnected / 0 parity (2 excluded). `pcbstudio check` passes (1 vendor exception, valid). JLCPCB HDI
2 -> 0 (passes), JLCPCB standard 45 -> 43, PCBWay HDI 11 -> 9, PCBWay standard 253 -> 251.

## D48: U3 JLCPCB part number

U3 (RP2354A, QFN-60, Raspberry Pi order code SC1511(13)-A4) had an empty `JLCPCB` field. It is now `C41378174` on
both the schematic symbol and the board footprint. Value, MPN, Digikey (`2648-SC1511(13)-A4DKR-ND`) and the
footprint were already right and are unchanged; no copper, placement or rule changed. The JLC listing does not state
the stepping; A4 is assumed.

![](d48_report.png)

DRC 0 / 0 unconnected / 0 parity (2 excluded). `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D49: U6 encoder part fields

U6 (MA600 angle sensor, QFN-16) had `MPN` = `MAQ600A`, which matches nothing at any distributor, and an empty
`JLCPCB` field. Value and MPN are now `MA600GQE-0000-Z` and JLCPCB is `C18221548`, on both the schematic symbol and
the board footprint. `-Z` is the 5000-piece reel of the same part as `-P`; the footprint (`QFN-16_MA600_MNP`),
placement and copper are unchanged. No Digikey field was added: DigiKey and Mouser list no stock of any MA600 variant.
U5 (DNP, not on the board) and the `maq600a.html` datasheet link are untouched.

![](d49_report.png)

DRC 0 / 0 unconnected / 0 parity (2 excluded). `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D50: U10/U11 LDO part fields

U10 (VDDA) and U11 (VDD) were `TPS7A2033PDQNR`, which has no stock at DigiKey or Mouser and 14 at JLC. They are now
`TPS7A2033DQNR` (same TPS7A20 family, 3.3 V, 300 mA, X2SON-4 1x1 mm, same pinout): Value and MPN `TPS7A2033DQNR`,
Digikey `296-TPS7A2033DQNRDKR-ND`, and new fields JLCPCB `C46459900` and Mouser `595-TPS7A2033DQNR`, on both the
schematic symbols and the board footprints. The footprint (`compact:Texas_X2SON-4_1x1mm_P0.65mm`), placement and
copper are unchanged. The non-P part has no active output discharge: EN is tied to IN (+3V8) on both regulators, so
VDD and VDDA now decay through their loads at power-down instead of through the internal pulldown. `Mouser` is a new
field name in this project; `export/bom.csv` was not regenerated.

![](d50_report.png)

DRC 0 / 0 unconnected / 0 parity (2 excluded). `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D51: C3/C6/C7/C12 4.7uF part fields

C3, C6, C7 and C12 (4.7uF 0201 decoupling on +1V1, VREG_AVDD and VDDA) were Taiyo Yuden `MEASA065QB5475MANC12`,
which JLC does not carry. They are now KYOCERA AVX `KGM03DR50J475MH` (4.7uF +/-20% X5R 0201, 6.3 V): MPN
`KGM03DR50J475MH`, Digikey `478-KGM03DR50J475MHCT-ND`, JLCPCB `C20552212`, and new fields Manufacturer `KYOCERA AVX`
and Mouser `581-KGM03DR50J475MH`, on both the schematic symbols and the board footprints. Value (`4.7uF`), footprint
(`compact:C_0201_0603Metric`), placement and copper are unchanged. Body height was not compared against the old part
(datasheet not checked), and the JLC listing shows package `-` rather than 0201; the MPN match is exact.
`Manufacturer` is a new field name in this project; `export/bom.csv` was not regenerated.

![](d51_report.png)

DRC 0 / 0 unconnected / 0 parity (2 excluded). `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D52: C22/C23/C45 22uF part fields

C22, C23 and C45 (output caps on the U4 TPSM365R6 buck, about 3.8 V) were Murata `GRM21BR61E226ME44L` (22uF 25V X5R
0805), which has no DigiKey or Mouser stock. They are now Samsung Electro-Mechanics `CL21A226MOQNNNE` (22uF +/-20% X5R
0805, 16 V): Value `22uF 16V`, MPN `CL21A226MOQNNNE`, Digikey `1276-2909-1-ND`, JLCPCB `C98190`, and new fields
Manufacturer `Samsung Electro-Mechanics` and Mouser `187-CL21A226MOQNNNE`, on both the schematic symbols and the board
footprints. Footprint (`compact:C_0805_2012Metric`), placement and copper are unchanged. The voltage rating drops from
25 V to 16 V (about 4x margin at 3.8 V). Effective capacitance under DC bias was not compared against the Murata part
(no datasheet curves checked). `export/bom.csv` was not regenerated.

![](d52_report.png)

DRC 0 / 0 unconnected / 0 parity (2 excluded). `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D53: C25/C30/C31/C32 10uF 100V part fields

C25, C30, C31 and C32 (VBUS bulk caps) were Cal-Chip `GMC32X7S106K100NT` (10uF +/-10% 100V X7S 1210), which JLCPCB
does not carry. They are now Murata `GRM32EC72A106ME05L` (10uF +/-20% 100V X7S 1210): MPN `GRM32EC72A106ME05L`,
Digikey `490-GRM32EC72A106ME05LCT-ND`, JLCPCB `C3891756`, and new fields Manufacturer `Murata` and Mouser
`81-GRM32EC72A106ME5L`, on both the schematic symbols and the board footprints. Value (`10uF 100V`), footprint
(`compact:C_1210_3225Metric`), placement and copper are unchanged. Tolerance loosens from +/-10% to +/-20%. Stock:
JLC 4,077 and Mouser 12,324; DigiKey has 0. Body height was not compared against the Cal-Chip part. `export/bom.csv` was
not regenerated.

![](d53_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D54: C28 1uF 0201 part fields

C28 (1uF VDD to GNDD bypass for the MA600 encoder) was Yageo `CC0201KRX5R5BB105`, which has 0 stock at JLCPCB
(C541330). It is now Samsung Electro-Mechanics `CL03A105KQ3CSNC` (1uF +/-10% 6.3V X5R 0201, a drop-in): MPN
`CL03A105KQ3CSNC`, Digikey `1276-1323-6-ND`, JLCPCB `C318541`, and new field Manufacturer `Samsung Electro-Mechanics`,
on the schematic symbol and the board footprint. Value (`1uF`), footprint (`compact:C_0201_0603Metric`), placement and
copper are unchanged. Stock: JLC 11,938 and DigiKey 574,077. Mouser was not checked (API rate limit), so no Mouser field
was added. `export/bom.csv` was not regenerated.

![](d54_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D55: C29 0.1uF 0201 part fields

C29 (0.1uF VDD to GNDD bypass on the encoder sheet) was Murata `GRM033Z71C104KE14D`, which has 0 stock at DigiKey and
Mouser. It is now the +/-20% sibling Murata `GRM033Z71C104ME14D` (0.1uF 16V X7R 0201, same series): MPN
`GRM033Z71C104ME14D`, Digikey `490-GRM033Z71C104ME14DCT-ND`, JLCPCB `C3901090`, and new fields Manufacturer `Murata`
and Mouser `81-GRM033Z71C104ME4D`, on the schematic symbol and the board footprint. Value (`0.1uF`), footprint
(`compact:C_0201_0603Metric`), placement and copper are unchanged. Stock: JLC 131 (thin), DigiKey 959,790, Mouser
1,766,625. For a JLC-assembled build the old part (C668346, 223,725 at JLC) is the safer JLC pick.
`export/bom.csv` was not regenerated.

![](d55_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D56: C37-C40 2.2uF 0402 part fields

C37, C38, C39 and C40 (2.2uF 0402 on the Power & Comms sheet) were Murata `GRM155Z71A225KE44D` (2.2uF 10V X7R),
which has 0 stock at DigiKey and Mouser. They are now Murata `GRT155C71A225KE13D` (2.2uF +/-10% 10V X7S 0402, AEC-Q200
GRT series): MPN `GRT155C71A225KE13D`, Digikey `490-16304-1-ND`, JLCPCB `C415540`, and new field Manufacturer `Murata`,
on the schematic symbols and the board footprints. Mouser was left unset (stock not confirmed). Value (`2.2uF`),
footprint (`compact:C_0402_1005Metric`), placement and copper are unchanged. X7S allows +/-22% over temperature instead
of +/-15% (still rated to 125C). Stock: JLC 6,415, DigiKey 11,995. `export/bom.csv` was not regenerated.

![](d56_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D57: C41 10uF 35V 0603 part fields

C41 (GVDD decoupling on the DRV8328B, Predriver & Gain Stage sheet) was Kyocera AVX `KGM15CR51V106MT`, which has no
JLC listing. It is now Murata `GRM188R6YA106MA73D` (10uF +/-20% 35V X5R 0603, same specs): MPN `GRM188R6YA106MA73D`,
Digikey `490-13248-1-ND`, JLCPCB `C194427`, and new fields Manufacturer `Murata` and Mouser `81-GRM188R6YA106MA3D`, on
the schematic symbol and the board footprint. Value (`10uF 35V`), footprint (`compact:C_0603_1608Metric`), placement and
copper are unchanged. Stock: JLC 375,050, DigiKey 0, Mouser 0. For a PCBWay/Mouser build substitute Murata
`ZRB18AR6YA106ME01L` (Mouser 1,763; body height not checked). `export/bom.csv` was not regenerated.

![](d57_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D58: J1/J2 USB-C receptacle part fields

J1 and J2 (GCT USB4110 USB-C receptacles, Power & Comms sheet) had MPN `USB4110GFA`, which is missing the hyphens of
the real GCT part number, so JLC and DigiKey lookups failed. Set MPN and MP to `USB4110-GF-A`, JLCPCB to `C5143397` and
Digikey to `2073-USB4110-GF-A-1-ND` (cut tape) on the schematic symbols and board footprints. Same physical part: value,
footprint (`usb4110:GCT_USB4110GFA`), placement and copper are unchanged. Stock: JLC 693, DigiKey 141,840 (need 20);
Mouser not checked (API rate limited). `export/bom.csv` was not regenerated.

![](d58_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D59: J6-J10 test pads excluded from BOM and position files

J6-J10 (`Connector:Conn_01x01_Pin` on `compact:TestPoint_Pad_D0.5mm`) are bare 0.5 mm copper test pads with nothing to
buy or place, but they were in the BOM with no MPN. Set `in_bom no` and `in_pos_files no` on the five schematic symbols
(still on board) and added `(attr exclude_from_pos_files exclude_from_bom)` to the five board footprints so they drop out
of the JLC BOM/CPL. Symbol, footprint, placement and copper are unchanged. `export/bom.csv` was not regenerated.

![](d59_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D60: R74 part fields

R74 (15.8k 1% 0201, Power & Comms sheet) had MPN Yageo `RC0201FR-0715K8L`, which JLC does not carry. Set MPN to
`RC-01W1582FT` (15.8k 1% 50 mW 0201; manufacturer inferred as Fenghua from the part number, not confirmed, so no
Manufacturer field added), JLCPCB to `C43523077` (14,590 in stock), and cleared Digikey (`YAG2422CT-ND` pointed at the
old Yageo part; new part is not at DigiKey/Mouser) on the schematic symbol and board footprint. Value, footprint
(`compact:R_0201_0603Metric`), placement and copper are unchanged. Hand-build fallback: original RC0201FR-0715K8L
(DigiKey YAG2422CT-ND). `export/bom.csv` was not regenerated.

![](d60_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D61: R62 JLCPCB part number

R62 (49k9 1% 0603, Power & Comms sheet, Panasonic `ERJ-3EKF4992V`) had an empty JLCPCB field. JLC lists the same part
as `ERJ3EKF4992V`, so set JLCPCB to `C403254` (23,330 in stock) on the schematic symbol and board footprint. MPN,
Digikey (`P49.9KHDKR-ND`), value, footprint (`compact:R_0603_1608Metric`), placement and copper are unchanged.
`export/bom.csv` was not regenerated.

![](d61_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D62: R61/R63 part fields

R61/R63 (2k21 1% 0402 series resistors on DISCO_BUS_IN_HW / DISCO_BUS_OUT_HW ahead of the D1/D4 clamps, Power & Comms
sheet) had Panasonic `ERJ-2RKF2211X`, which JLC does not carry. Set MPN to YAGEO `AC0402FR-7W2K21L` (2.21k 1% 125 mW
0402, ±100 ppm/°C), MFN to YAGEO, JLCPCB to `C20141290`, Digikey and D1PN to `13-AC0402FR-7W2K21LCT-ND`, Maximum Power
to 0.125W, and added Manufacturer (YAGEO) and Mouser (`603-AC0402FR-7W2K21L`) fields on the schematic symbols and board
footprints. Cheaper 62.5 mW parts were rejected as a power downgrade. Value, footprint (`compact:R_0402_1005Metric`),
placement and copper are unchanged. `export/bom.csv` was not regenerated.

![](d62_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D63: R12 part fields

R12 (3.57k 1% 0201, bottom feedback resistor of the U4 TPSM365R6 buck with R11 10k on top, Power & Comms sheet) had
Panasonic `ERJ-1GNF3571C`, which JLC does not carry. Set MPN to YAGEO `RC0201FR-073K57L` (same 3.57k 1% 50 mW 0201),
JLCPCB to `C474659`, Digikey to `YAG2649CT-ND`, and added Manufacturer (YAGEO) and Mouser (`603-RC0201FR-073K57L`)
fields on the schematic symbol and board footprint. JLC stock is only 17 (enough for a build of 10); fallback if gone
at order time is UniOhm `0201WMF3571TEE` (C784149, JLC-only). Value, footprint (`compact:R_0201_0603Metric`),
placement and copper are unchanged. `export/bom.csv` was not regenerated.

![](d63_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D64: JLC variant for Q1-Q6

Q1-Q6 (`IQE022N06LM5CGSCATMA1`, phase-bridge FETs, Frontend sheet) have too little JLC stock (47 for 60 needed).
Declared KiCad design variant `JLC` (JLCPCB assembly) in `compact.kicad_pro` and added per-instance overrides for
Q1-Q6 in `frontend.kicad_sch`: MPN `IQE031N08LM6CGSCATMA1`, JLCPCB `C50397433`, Manufacturer Infineon. Same
PG-WHTFN-9-1 centre-gate source-down package; 80 V instead of 60 V, logic level, R_DS(on) ~3.1 vs 2.2 mOhm (~40%
more conduction loss), OptiMOS 6 die so gate charge differs (check DRV8328 dead time/slew). JLC stock 70; order
promptly. The symbols' own fields, value and footprint stay unchanged, so the default BOM and other houses keep
the IQE022N06LM5CG. The symbols have no Manufacturer field, so KiCad's JLC BOM does not show that override; the
Digikey field still names the original part in the JLC BOM. Board file untouched.

![](d64_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D65: JLC variant for R3-R5 shunts

R3-R5 (0.3 mOhm 1206 phase current shunts, `HCS1206FTL300`, Frontend sheet) are not carried by JLC. Added `JLC`
variant overrides on the R3-R5 instances in `frontend.kicad_sch`: MPN `SR120620F0M30SZ`, JLCPCB `C5119461` (the
only 0.3 mOhm 1206 shunt at JLC; 2 W, 1%, stock 1911). Differences: TCR ±300 vs ±200 ppm/°C (more shunt gain
drift with temperature), not stated AEC-Q200, and its recommended land pattern has not been checked against the
trimmed `compact:R_Shunt_1206_3216Metric_Trim` footprint. The symbols' own fields, value and footprint stay
unchanged, so the default BOM and other houses keep the Stackpole part. The Digikey field still names the original
part in the JLC BOM. Board file untouched.

![](d65_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D66: U3 Mouser field

U3 (RP2354A, `SC1511(13)-A4`) had no Mouser field. Added Mouser `358-SC151113` to the symbol in `compact.kicad_sch`
and to the U3 footprint properties in `compact.kicad_pcb` (keeps parity). MPN, JLCPCB `C41378174`, Digikey, value
and footprint unchanged: `SC1511(13)-A4` is the RP2354A A4 reel ordering code and C41378174 is the same chip (JLC
listing does not state the stepping; confirm A4 with JLC if firmware depends on it). Placement and routing untouched.

![](d66_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D67: U3 Manufacturer and MPN alias

U3 (`SC1511(13)-A4`) BOM check failed on the name only: JLC lists C41378174 under the silicon name RP2354A. Added
Manufacturer `Raspberry Pi` and MPN Aliases `RP2354A` to the symbol in `compact.kicad_sch` and to the U3 footprint
properties in `compact.kicad_pcb` (keeps parity). Applies to every house. MPN, JLCPCB, Digikey, Mouser, value and
footprint unchanged. Placement and routing untouched.

![](d67_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D68: PCBWay variant swaps C41 to ZRB18AR6YA106ME01L

C41 (GVDD decoupling, 10uF 35V X5R 0603) default part GRM188R6YA106MA73D has no DigiKey/Mouser stock. Declared
design variant `PCBWay` in `compact.kicad_pro` and added PCBWay overrides on the C41 instance in
`predriver_n_gain.kicad_sch`: MPN `ZRB18AR6YA106ME01L`, Manufacturer `Murata`, Mouser `81-ZRB18AR6YA106ME1L`,
Digikey `490-ZRB18AR6YA106ME01LCT-ND`. Same C/V/dielectric/tolerance/0603 size; ZRB interposer body may be taller
(~1.0 vs 0.8 mm, unverified against datasheet). Symbol fields, value, footprint and board unchanged; default and JLC
BOMs keep the GRM188 part.

![](d68_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D69: PCBWay variant swaps R74 to RC0201FR-0715K8L

R74 (15.8k 1% 0201) default part RC-01W1582FT (FOJAN) is JLC-only, with no DigiKey/Mouser stock. Added PCBWay
overrides on the R74 instance in `power_n_comms.kicad_sch`: MPN `RC0201FR-0715K8L`, Manufacturer `Yageo`, Digikey
`YAG2422CT-ND`, Mouser `603-RC0201FR-0715K8L`. Same value, tolerance, power and 0201 package (drop-in). R74 had no
`Manufacturer`/`Mouser` properties, and KiCad ignores variant overrides of missing fields, so empty hidden placeholders
were added to the symbol and footprint (parity). Default and JLC BOMs are unchanged (RC-01W1582FT / C43523077).

![](d69_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D70: JLC variant marks D5 (TVS5200) DNP

D5 (TVS5200VEBR, TI VEB0006A DFN1616) is not stocked at JLC parts. Added a JLC variant override `(dnp yes)` on the
D5 instance in `power_n_comms.kicad_sch`, so the JLC BOM/CPL leave it out and it gets hand-fitted after assembly
(DFN with center pad: hot air or stencil). Symbol fields, footprint and board unchanged; default and PCBWay BOMs
still fit D5.

![](d70_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D71: JLC variant swaps C3/C6/C7/C12 to JDK063BBJ475MV-AT

C3, C7 (+1V1), C6 (VREG_AVDD) and C12 (VDDA) use KGM03DR50J475MH, which the JLC BOM repair replaced. Added JLC
variant overrides on those four instances in `compact.kicad_sch`: MPN `JDK063BBJ475MV-AT`, Manufacturer
`Taiyo Yuden`, JLCPCB `C2880368` (4.7uF 6.3V X5R ±20% 0201, same footprint; all rails ≤3.3 V). Symbol fields,
footprint and board unchanged; default and PCBWay BOMs keep KGM03DR50J475MH.

![](d71_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D72: JLC variant swaps R12 to 0201WMF3571TEE

R12 (3.57kΩ) uses RC0201FR-073K57L, which JLC stocks only 17 of (build needs 20). Added a JLC variant override on
the R12 instance in `power_n_comms.kicad_sch`: MPN `0201WMF3571TEE`, Manufacturer `UniOhm`, JLCPCB `C784149`
(3.57k ±1% ±200ppm/°C 50 mW 0201 thick film, same footprint). Symbol fields, footprint and board unchanged;
default and PCBWay BOMs keep RC0201FR-073K57L.

![](d72_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). Vendor counts
unchanged: JLCPCB HDI passes, JLCPCB standard 43, PCBWay HDI 9, PCBWay standard 251.

## D73: JLC buys Q1-Q6 and D5 via Global Sourcing; Q1-Q6 back to the original IQE022

JLC's own stock can't cover either line: 6 IQE022N06LM5CGSC and 30 IQE031N08LM6CGSC against 60 FETs, and no
TVS5200VEBR at all. JLC Global Sourcing buys parts from distributors (DigiKey: 2,420 IQE022, 2,186 TVS5200) into
the private parts library and places them, so the original parts can be used:

- Q1-Q6: JLC variant override from D64 (IQE031N08LM6CGSC, 80 V, 3.15 mΩ) removed, so JLC uses the original
  IQE022N06LM5CGSC (60 V, 2.2 mΩ max). The JLC override is now `Sourcing = global`.
- D5: D70's JLC DNP removed; JLC override `Sourcing = global`. It is placed by JLC instead of hand-soldered.
- `Sourcing` field (empty, hidden) added to the Q1-Q6 and D5 symbols and footprints: KiCad applies a variant
  override only to a field the symbol has, and parity needs it on the footprint too.

pcb-studio treats `Sourcing = global` lines as bought by JLC from DigiKey/Mouser: checked against distributor stock,
kept in the JLC BOM (matched by MPN to My Parts) and placement, and listed in the order package to buy first.
JLC will not combine its own stock with private stock for one part, so all 60 FETs come through Global Sourcing.

![](d73_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes (1 vendor exception, valid). JLCPCB HDI passes.

## D74: JLC buys L1 via Global Sourcing

Live JLC stock for L1 (AOTA-B201610S3R3-101-T, 3.3 µH buck inductor) dropped to 4 against 10 needed; the Sep 26
parts snapshot had hidden it. Same route as D73: hidden empty `Sourcing` field on the L1 symbol (`compact.kicad_sch`)
and footprint, JLC variant override `Sourcing = global`. JLC buys it from distributors (DigiKey ~26k) and places it.
Part, footprint and default/PCBWay BOMs unchanged.

![](d74_report.png)

DRC 0 / 0 unconnected / 0 parity. JLCPCB HDI passes.

## D75: 10 Ω gate resistors, 245 ns dead time, PWM A/C labels match the phases

From the gate-drive review (DRV8328 SLVSFF3C, IQE022N06LM5CGSC rev 2.0):

- **R68-R73 0 Ω → 10 Ω** (RC0201FR-0710RL, JLC C106226). With 0 Ω the switch-node slew was estimated at
  6-9 V/ns against the DRV8328's 4 V/ns limit, with more overshoot on a 60 V part.
- **R66 fitted, 39 kΩ** (dead time ≈ 245 ns; DNP gave ≈ 55 ns). In 3x-PWM mode the DT resistor is the only dead
  time and 55 ns is shorter than these FETs' turn-off once gate resistance is added. Default/PCBWay part
  ERJ-1GNF3902C; JLC variant override RC0201FR-0739KL (C163500), since each is stocked at its house.
- **PWM_PHASE_A ↔ PWM_PHASE_C swapped (labels only).** DRV8328 channel A is pins 6-8 and INHA is pin 20; this board
  wires channel A's pins to the PhaseC FETs (Q5/Q6, shunt R5). Before, PWM_PHASE_A drove the physical PhaseC
  half-bridge. Now PWM_PHASE_A (U3 pin 16) → INHC → GHC/GLC → GateA* → Q1/Q2 = PhaseA, sensed by R3 (SenseA), and
  likewise for C. Connectivity is unchanged; firmware using these names now gets matching PWM and sense phases.

![](d75_report.png)

DRC 0 / 0 unconnected / 0 parity. `pcbstudio check` passes. JLCPCB HDI passes.

## D76: USB-C replaced by RS-485 on Molex Pico-Lock, with wire pads

J1 (top, upstream) and J2 (bottom, downstream) are now Molex 504050-0691 (JLC C563981), back to back at 12 o'clock.
Removed: both USB4110 connectors, D1, D4, R6-R9, R14, R61-R63, the DISCO_BUS nets, and the USB4110 rules in
`compact.kicad_dru`.

- **Wire pads.** The Molex land pattern is unchanged. Two extra 2.1 x 5.4 mm pads (48 V and GND) sit under the body,
  so heavy wires can be soldered on instead of the connector. Mask open, no paste, 0.205 mm mask strip to the pins.
  Silkscreen marks 48V, GND and pin 1 on both sides.
- **Transceivers.** U12 (J1) and U13 (J2) are THVD2450DRBR (JLC C2878080), each with 120 Ω across A/B at the chip,
  100 nF at VCC and a 10 kΩ pull-down on DE.
- **USB** is only on two 0.5 mm test pads, J14 (DP) and J15 (DM), for first programming.

| Chip | D | R | DE | /RE |
|---|---|---|---|---|
| U12 (J1, upstream) | GPIO0 | GPIO1 | GPIO2 | GPIO3 |
| U13 (J2, downstream) | GPIO24 (UART1 TX) | GPIO25 (UART1 RX) | GPIO23 | GPIO22 |

U13 was first planned on GPIO4, 5, 6 and 8. Those pins face away from U13, and the tracks would have crossed the
board and cut the ground pours. GPIO22-25 are next to U13 and were free. GPIO4, 5, 6, 8 and 21 are unconnected.
GPIO7 (nFAULT) is unchanged.

The A/B pairs are 0.15 mm wide with a 0.25 mm gap: IN 20.7 / 20.3 mm on In1, OUT 21.2 / 20.2 mm on In4. They are
about 120 Ω where the outer layer is clear. Component pads and U3's decoupling ground still cover 46 % of IN and 21 %
of OUT, and there they are about 85-95 Ω.

## D77: 48 V straight across the top (J1 pin order reversed)

J1's 48 V pins now sit on the FET side, directly above J2's, so the current no longer goes around the connector.

| Pin | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| J1 | IN_B | IN_A | GND | GND | 48 V | 48 V |
| J2 (until D80) | 48 V | 48 V | GND | GND | OUT_A | OUT_B |

**The cable between joints is straight, pin 1 to pin 1.** This step first needed a crossed cable (1-6, 2-5, 3-4). D80 turned
J2 and gave it the pinout of J1, so do not build crossed cables: they would put 48 V on the RS-485 pins.

- J1 uses the footprint `Molex_Pico-Lock_504050-0691_WirePads_48V-Pin5-6` (since D80, J2 does too).
- The 48 V wire pads are joined by 21 filled through vias at 0.83 mm pitch, which leaves ground copper between the
  antipads on In2 and In3. 12 more through vias and 45 F.Cu-In1 microvias join the layers left of the pads.
- The GND wire pads are joined by 24 filled through vias.
- Right of the 48 V pads, In1 and In4 are ground again, except a 2.1 mm In1 feed to U4 and C25. D5 is fed on F.Cu.

Calculated resistance at 80 °C, 35 µm copper on all layers:

| Path | Before the reversal | Now | Target |
|---|---|---|---|
| J1 to FETs | 1.18 mΩ | 0.63 mΩ | 1.1 mΩ |
| J2 to FETs | 0.86 mΩ | 0.74 mΩ | 1.2 mΩ |
| J1 to J2 | 0.61 mΩ | 0.09 mΩ | 0.15 mΩ |
| GND to R3-R5 | 0.50 mΩ | 0.41 mΩ | 0.5 mΩ |

The project's second solver reads higher on the FET path: it gave 1.53 mΩ for J1 to FETs before the reversal and
0.96 mΩ now, which also meets the target.

Estimated temperature rise from this copper alone, in still air without a housing: about 0.1 K for 6 A passing
through J1 to J2, and 19 K for 15 A into the bulk capacitors. With 15 µm inner copper, 15 A gives about 32 K.

## D78: FETs, encoder and bulk capacitors

- **Q1-Q6 → IQE018N06NM6CGATMA1** (60 V, 1.8 mΩ max at 10 V), same footprint. JLC field empty and
  `Sourcing = global`, as in D73. This is a normal-level gate with more gate charge than the IQE022, and D75's
  245 ns dead time was chosen for the IQE022, so check the dead time on the first board.
- **U6 → MAQ600AGQE-0000-AEC1-Z** (JLC C49381606). Its TEST pin (10) now goes to GNDD.
- **C25, C30-C32 → GRM32EC72A106KE05L** (JLC C576517).

## D79: Routing, ground and ERC clean-up

- R11/R12 sit next to U4 pin 9, so BUCK_FB is short and stays on F.Cu. The In1 VOUT spur is gone, and C23 is on a
  VOUT pour with three vias.
- /nSLEEP no longer runs under H1. VDDA, /VBUS_SENSE and SenseCGained are simpler. There are no segments under
  0.05 mm, and no off-angle tracks.
- The /nFAULT microvia at (160.55, 104.2) stays: it is the only connection to U3 pin 10.
- GND and GNDD are each one connected piece. Every piece above 0.5 mm² has at least two vias, except the 0.6 mm²
  GNDD pad copper at C28/C29.
- D5, C47, C48, C49 and R78 moved slightly to make room. H1-H4, Q1-Q6, C30-C32, R3-R5, U1, U3 and U6 did not move,
  and the phase, shunt and capacitor-to-drain copper is identical to before.
- ERC went from 12 errors to 0 (power flags, one bus name, two pin types).

![](d76_report.png)

The report covers D76-D79 together, compared with the USB-C board (`d9787dc`).

| Check | Result |
|---|---|
| Project rules (pcb-studio) | 0 errors, 0 unconnected, 0 parity, 1 warning that was there before (U3 library footprint) |
| JLCPCB HDI profile (pcb-studio) | Pass, 0 items |
| PCBWay HDI profile (pcb-studio) | 1 hole-to-hole item |
| ERC (kicad-cli) | 0 errors, 77 warnings |

The 48V and GND silkscreen labels are 1.0 mm high with a 0.15 mm line, which is JLCPCB's minimum.

## D80: J2 faces the centre bore, straight cable

J2 is turned by 180°. A plug pushed outward from the bore mates with it, and J1 and J2 have the same pinout: 1 OUT_B,
2 OUT_A, 3-4 GND, 5-6 48 V. The cable between joints is straight, pin 1 to pin 1. Every net keeps its x position, so
48 V still goes straight across the board. J2 now uses the footprint of J1; the other wire-pad footprint is deleted.

- **Plug space** (bottom side, between J2 and the bore): R3, R4, C19, C22, C23, C25, C44, C45 and R67 moved out of it.
  R4's GND end reaches x = -5.72 mm, as planned.
- **Current-sense taps**: NT5 (SenseAReturn) turned with R3 and NT4 (SenseBReturn) moved with R4. Each tap sits on the
  same spot of its shunt pad as before. The task text named NT3 instead of NT5; NT3 belongs to R5 and did not move.
- **C25 → GRM31CC72A475KE11L**, 4.7 µF 100 V X7S 1206 (JLC C237304). TI asks for at least 2.2 µF at U4's input.
  This replaces the C25 entry in D78.
- **48 V and GND**: the through vias under both wire pads stay. Four vias near J2's left mounting pad moved or went.
- **RS-485 OUT** runs on as a coupled pair on In4 to the pins at the rim: A 26.9 mm, B 26.3 mm in total (21.2 and
  20.2 mm before). The bottom ground pour is open over the new part, like over the old part.
- **U4**: C22, C23 and C45 share one VOUT pour. The VOUT sense via moved to (7.70, -11.50) to clear C25.
- The 48V and GND labels are board texts now, at the outer rim on both sides.

Calculated resistance at 80 °C, 35 µm copper, wire pad to pad. This solver gives 0.135 mΩ for SenseA on the D79
board, the same as the solver used for the limits:

| Path | D79 | D80 | Limit |
|---|---|---|---|
| J1 to FETs | 0.68 mΩ | 0.69 mΩ | 1.0 mΩ |
| J2 to FETs | 0.76 mΩ | 0.78 mΩ | 1.1 mΩ |
| J1 to J2 | 0.10 mΩ | 0.10 mΩ | 0.12 mΩ |
| GND, J1 to R3-R5 | 0.40 mΩ | 0.42 mΩ | 0.45 mΩ |
| SenseA, Q2 to R3 | 0.135 mΩ | 0.18 mΩ | 0.20 mΩ |
| SenseB, Q4 to R4 | 0.134 mΩ | 0.06 mΩ | 0.15 mΩ |

Checks (kicad-cli 10): DRC 0 errors, 0 unconnected, 0 parity, 1 old warning (U3 library footprint). The same with
0.2 mm hole clearance for all holes. ERC 0 errors, 77 warnings, as before.

pcb-studio, run outside the sandbox: JLCPCB HDI profile passes with 0 items, project rules show only the old U3 warning,
and the PCBWay HDI profile has 1 hole-to-hole item, as before. The change report is `d80_report.png` (compared with
`9cd9b6b`).

## D81: Fab outputs and JLC order package for the D80 board

`export/` is regenerated from `20ee783`: Gerbers, drills, position files, `bom.csv` and `compact-export.zip`. The order
files for JLC are in `export/jlc/`, built with pcb-studio's order code from the schematic's JLC variant. No board or
schematic change.

- **Coverage**: 40 BOM lines, 91 parts, 58 on top and 33 on the bottom. BOM and placement file list the same parts.
- **Stock for 10 boards (2026-12-22)**: no shortfall. Q1-Q6 (66 with spares), L1 (12) and D5 (12) come through JLC Global
  Sourcing and must be in My Parts before the assembly order. The encoder U6 is the thinnest JLC line, with 77 in stock.
- **Parts cost for 10 boards**: about $354 from JLC stock and $129 from Global Sourcing. Boards and assembly are not included.
- **Order page**: 6 layers, 1.6 mm, ENIG, HDI 1-step, epoxy-filled and capped vias, assembly on both sides, and castellated
  holes on (six 0.6 mm half holes at the phase pads).
- **Zone fills** are current: refilling before export gives the same Gerbers.
- **Not confirmed**: part rotations in JLC's placement preview, and U6's exposed pad, which is not connected on this board.
  MPS's search listings confirm U6 pins 10 and 11 for the MAQ600A itself, pins 4, 5, 7 and 12 for the MA600A, and pins 13
  and 14 for the MA600. Compare the full pin table in the MAQ600A datasheet before ordering.

## D82: Programming pads on the back, for the pogo-pin probe

The seven programming pads moved from the top to the bottom, so the board can be programmed after it is screwed into the
joint. The tool is `hardware/probe_board` with the printed fixture `cad/probe_fixture.py`. No other part moved.

| Pad | Net | x, y from the board centre (mm) | Size (mm) |
|---|---|---|---|
| J14 | /USB_DP | 5.35, 3.10 | 1.0 |
| J15 | /USB_DM | 6.10, -0.30 | 1.0 |
| J8 | /USB_BOOT | 10.35, -1.72 | 1.0 |
| J6 | /SWCLK | 10.34, -9.79 | 0.9 |
| J7 | /SWDIO | 9.20, -10.88 | 0.9 |
| J10 | GNDD | 13.00, -5.65 | 1.0 |
| J9 | VDD | 13.25, -4.40 | 1.0 |

- **Power** comes through bare GND and VBUS copper that was already there, at (-5.75, 3.10) and (7.32, 9.10). The J2 plug
  does not cover either spot, so programming also works with J2 plugged in.
- **VDD has no pin on the probe.** The pad is only a measuring point.
- **Three pads lie inside U3's courtyard**: J6, J7 and J10. The gap from pad to U3 copper is 0.13 to 0.4 mm. No rule or
  exclusion was changed for this. With all position errors added up, a tip moves 0.64 mm. The nearest foreign copper is
  0.65 mm (SWDIO), 0.68 mm (SWCLK) and 0.69 mm (GNDD) from the edge of the tip. The SWCLK and SWDIO pins aim 0.2 mm outward,
  away from U3, to get there. The margin on SWDIO is only 0.01 mm.
- **Contact on the two small pads**: the likely error is 0.23 mm and the room is 0.25 mm. In the worst case of 0.64 mm a
  tip can miss the pad. It then touches solder mask, not a pin of U3.
- **Tracks**: 45 and 90 degrees only, none on In2 or In3. The number of pour areas is the same on every layer. The new USB_DP
  via removes a strip of the In2 plane, about 0.5 mm wide, at the edge of the centre hole.
- **Fab outputs**: `export/` and `export/jlc/` are new. The same commands on the D80 board gave the D81 files again, apart
  from dates. BOM and placement are unchanged. JLC stock and prices were not checked again.

![](d82_report.png)

| Check | Before (`bc58518`) | After |
|---|---|---|
| DRC, KiCad 10, zones refilled | 1 warning (U3 library footprint) | the same one |
| Unconnected / schematic parity | 0 / 0 | 0 / 0 |
| ERC | 0 errors, 77 warnings | 0 errors, 77 warnings |

These numbers come from `kicad-cli` directly. pcb-studio, run afterwards, found one JLC error, see D83.

## D83: Ground track 0.02 mm too close to a via, found by JLC's rules

The new GNDD track of D82 on F.Cu passed the VDD microvia at (10.20, -1.40) with 0.18 mm from hole to copper. JLC's HDI rule
is 0.20 mm. The USB_BOOT via on its other side leaves no room to only move it.

- **Fix**: the 1.45 mm piece between the two holes is 0.15 mm wide instead of 0.20 mm and sits in the middle, 0.225 mm from both.
  It connects capacitor C40 to ground. Zones refilled, the number of pour areas per layer is unchanged.
- **Fab outputs**: `export/` and `export/jlc/` are new, with the commands of D82. Only the copper layers changed. BOM and
  placement are the same as in D81. JLC stock and prices were not checked again.
- **Fixture model**: the geometry it shares with the joint is now in `cad/lib/joint_base.py`, because Crew does not show one
  CAD script to another. All shapes are the same as before.

![](d83_report.png)

| pcb-studio DRC, KiCad 10 | D81 board | D82 | D83 |
|---|---|---|---|
| Project rules | 1 warning (U3 library footprint) | the same one | the same one |
| JLCPCB HDI (the order profile) | 0 | 1 | 0 |
| JLCPCB standard | 138 | 139 | 138 |
| PCBWay advanced / HDI | 1 | 2 | 1 |
| PCBWay standard | 339 | 340 | 339 |
| Unconnected / schematic parity | 0 / 0 | 0 / 0 | 0 / 0 |
