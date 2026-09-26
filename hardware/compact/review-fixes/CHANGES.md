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
