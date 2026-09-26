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
