# Splice board: USB 2.0 + 48 V power splitter

## Requirements

Owner: *"a splicing board which splits USB 2 and power input. I do, however, want to be able to flash a board with only a USB plugged in"*.

The board has three ports:

| Port | Connector | Carries |
|---|---|---|
| **HOST** (J1) | USB-C receptacle | Laptop USB 2.0 data plus its 5 V |
| **POWER IN** (J2) | USB-C receptacle | 48 V supply, VBUS + GND only, up to 5 A (240 W) |
| **BOARD** (J3) | USB-C receptacle | To the motor board J1 over a C-to-C cable: VBUS, GND, D+/D-, SBU |

Hard requirements:
- 48 V must never reach the laptop.
- With only HOST connected, the motor board gets about 5 V and USB data, so it can be flashed.
- POWER IN to BOARD VBUS carries 5 A at 48 V.

**Assumption (owner to confirm):** the 48 V supply arrives on a USB-C cable as plain VBUS/GND. It has no PD and needs no CC handshake. The owner standardised on USB-C cables (see `hardware/compact`).

## Block diagram

```
 HOST J1 (laptop)                                         BOARD J3 (motor board J1)
   VBUS_HOST --+--[D1 PMEG10010ELR 100 V Schottky]-->--+----- VBUS_BOARD (4 contacts)
               +--R3 47k-- GND                          |
   CC1 --R1 5.1k-- GND   (laptop sees a sink, turns 5 V on; its CC stops here)
   CC2 --R2 5.1k-- GND                                  |       CC1/CC2: open
   D+ / D- ===== 0.3/0.2 mm pair, ~10 mm ================|====== D+ / D-
                                                        |       SBU1 -> TP1, SBU2 -> TP2
 POWER IN J2 (48 V)                                     |
   VIN_48V --+--[Q1 CSD19537Q3, S->D]-------------------+
             |      ^ gate: U1 LM5050-1 (IN=VIN, OUT=VBUS_BOARD, VS=VIN via R4/C2)
             +-- D2 SMAJ51A TVS, C1 1 uF 100 V, R5 47k + D3 red LED ("48 V present")
   CC/D+/D-/SBU: not connected
```

## Design decisions

### 1. The laptop's 5 V path: a Schottky diode (D1)

D1 is a PMEG10010ELR: 100 V, 1 A, SOD-123W.
- **Blocking:** with 48 V on the bus, D1 is reverse-biased by about 43 V. Nothing else connects the laptop's VBUS to the bus. The diode is rated 100 V, and the TVS clamp is 82 V worst case.
- **Leakage:** about 150 nA at 100 V and 25 °C, the low-leakage "ELR" grade (JLC listing). R3 (47 kΩ) holds the HOST VBUS near 0 V when no laptop drives it. Leakage × R3 is about 7 mV, well below vSafe0V (0.8 V), so a laptop never sees a pre-charged VBUS. R3 draws 0.1 mA at 5 V.
- **Drop and loss when flashing:** about 0.45–0.6 V at 0.2–0.5 A *(from memory; the JLC listing gives 770 mV max at 1 A)*. That is about 0.3 W at 0.5 A, within the SOD-123W rating. The motor board then sees about 4.4–4.6 V.

### 2. The 48 V path: an ideal diode (U1 + Q1), not a direct link or a Schottky

**Do we need reverse blocking? Yes.** With only HOST connected, BOARD VBUS is at 5 V. A direct link would back-feed 5 V into the POWER IN cable and the unpowered supply: unknown load, and inrush into its output capacitors.

There is a second reason. The three receptacles are identical, so if a laptop is plugged into POWER IN while 48 V comes in another way, a direct link puts 48 V on the laptop's VBUS. The ideal diode blocks BOARD→POWER IN in both cases. With no Rd on J2's CC pins, a compliant laptop on J2 also never turns its own 5 V on.

**Why not a Schottky?** A 5 A Schottky drops about 0.6–0.7 V, so it would dissipate 3.0–3.5 W. That needs an SMC package and a large copper area on a 28 mm board: too hot and too big.

**Ideal diode losses:** CSD19537Q3 has R<sub>DS(on)</sub> of 12.1 mΩ typical at V<sub>GS</sub> = 10 V (TI datasheet, read); the LM5050 drives about 12 V. That gives:
- about 0.30 W at 5 A and 25 °C, roughly 0.5 W hot (×1.7);
- a drop of about 60 mV.

TI's guideline (22 mV/I ≤ R<sub>DS(on)</sub> ≤ 100 mV/I) gives 4.4–20 mΩ at 5 A, which this part meets. The 100 V FET rating covers the 82 V TVS clamp.

**LM5050-1 (TI datasheet, read):**
- Ratings: 5–75 V operating, 100 V absolute maximum on IN/OUT/VS/GATE. Reverse turn-off threshold is -28 mV, and turn-off takes about 25 ns plus gate discharge time.
- **VS comes from VIN** through 100 Ω / 100 nF (TI's suggested filter values). It does not come from OUT. In HOST-only mode the IC is therefore fully unpowered and Q1 cannot be driven on. With VS powered from OUT it would run at 4.4 V, below its 5 V minimum, with unspecified behaviour. The datasheet also says 3.5 mA would leak in that state.
- OFF is tied to GND.

**Behaviour change for the owner:** the ideal diode also stops regenerative current from flowing back into the 48 V supply. Most supplies can't sink current anyway, but any regen energy now stays on the motor board's DC link.

### 3. TVS on the 48 V input (D2)

D2 is an SMAJ51A: 51 V standoff, 56.7 V minimum breakdown, 82.4 V clamp at 4.9 A, 400 W. It sits on VIN, ahead of the ideal diode, so motor-board regen (which the diode blocks) never drives it into conduction. It clamps cable hot-plug ringing on the input. Because it is unidirectional, it also clamps negative spikes to about -1 V, which does the job of the input Schottky in TI's Figure 24.

C1 (1 µF / 100 V X7S) is the LM5050 input capacitor (TI's CIN). C3 (1 µF) is at the OUT side.

### 4. CC handling

- **HOST:** two separate 5.1 kΩ Rd resistors, R1 on CC1 and R2 on CC2. This is correct for any cable, including e-marked ones; a shared Rd misbehaves with e-marked cables, the Raspberry Pi 4 bug. The laptop enables 5 V whenever HOST is plugged in, and the laptop's CC never leaves this board.
- **BOARD:** CC1/CC2 are left open. The motor board has no CC logic, only R14 (Rd), so presenting nothing is the simplest correct choice. No 48 V path can reach CC or the data pins on any port.
- **POWER IN:** CC is not connected (no Rd), so compliant USB sources never turn on into J2.

### 5. USB data

- D+/D- go straight through from J1 to J3. J3 sits 0.5 mm offset under J1, so the pair runs straight down, about 10 mm.
- The pair is 0.3 mm wide with a 0.2 mm gap, equal to the 0.5 mm pad pitch, and has a GND pour 0.2 mm away on top with a solid GND plane on the bottom.
- Impedance is about **93 Ω differential**. This comes from a 2D finite-difference field solve: 1.51 mm FR4 at ε<sub>r</sub> 4.5, soldermask approximated, grid-extrapolated. It is an estimate, not a fab-verified stackup.
- The RP2354 is USB Full-Speed (12 Mbps), so at this length impedance is not critical.

**How each receptacle ties its flipped contacts:**
- DN uses a U-trace under the connector body (B7↔A7, in front of the pads).
- DP joins behind the pads at J3. At J1 it joins through one short via hop (B6→A6, 2 mm on the bottom).

A topological note: two identical receptacles facing each other on the same side always need one D+/D- crossover, and this hop is that crossover.

### 6. SBU / DISCO_BUS

BOARD SBU1 (A8) and SBU2 (B8) go to test pads TP1/TP2, and TP3 is GND. There is no upstream chain on this board (open question).

I did **not** add the optional 0 Ω link to J2's SBU pins. Routing it means cutting through the 5 A VIN pour between J2's VBUS pads, and putting DISCO_BUS next to 48 V. The test pads let the owner wire it by hand.

### 7. Copper for 5 A (1 oz outer layers, IPC-2221)

**Required width** for 5 A on an outer 1 oz layer: 1.83 mm (20 °C rise) or 2.8 mm (10 °C rise).

**VIN:**
- Top pour, about 2 mm tall and 13 mm long, from both J2 VBUS pads (2 contacts each) to Q1's three source pins.

**VBUS_BOARD:**
- The top pour from the Q1 drain is ≥ 2.8 mm wide at its narrowest (under U1).
- It feeds J3's right VBUS pad directly.
- J3's left VBUS pad is fed through a **1.65 mm bottom strap** with 3 + 3 vias (0.3/0.6 mm). That pad carries 2.5 A, so about 0.8 A per via; the strap needs 1.07 mm at 10 °C. All 4 VBUS contacts of J2 and J3 are used.

**GND return:**
- The bottom GND plane is solid except for four short slots: the HOST VBUS tie (5 × 0.4 mm), the DP hop (2 × 0.2 mm), the LM5050 sense hops (2 × 2.5 mm) and the J3 strap.
- J2 and J3 GND pads tie to their shell pads, with 6–8 stitching vias at each connector and about 35 in total.

**HOST VBUS:**
- Both pads are tied by a 0.4 mm bottom trace, for 1 A or less.

### 8. Connector

- **Part:** GCT USB4110-GF-A, the same part as the motor board. The JLC listing gives 48 V / 5 A ratings *(not checked against the GCT drawing)*. Its pad A4/B9 covers two VBUS contacts, and so do the other VBUS and GND pads.
- **Footprint:** `splice.pretty/GCT_USB4110GFA_HoleClr` is the shared footprint with the A1/B12 and B1/A12 GND pads **trimmed 0.05 mm** at the peg-hole end, from 1.15 to 1.10 mm long. This raises pad-to-NPTH clearance from 0.175 mm to 0.225 mm, so JLC's 0.2 mm limit passes **without a vendor exception**. The trim is inside the land's toe, at the end nearest the body.
- **Alternatives considered:** I checked every stock KiCad USB-C footprint. The compliant 16-pin options (for example HRO TYPE-C-31-M-12) are rated 20 V, so they are unusable at 48 V.

### 9. Board

- 28 × 24 mm, 2 layers, 1.6 mm, 1 oz, 1 mm corner radius, JLC standard process.
- Minimums used: 0.2 mm tracks, 0.3 mm drills, 0.5–0.6 mm vias. Clearances are 0.15 mm (default), 0.2 mm (USB, POWER) and 0.3 mm to the edge.
- Routing is 45°/90° only (audited).
- All parts are on top, so JLC assembly is one-sided. Reference designators are on F.Fab only; silkscreen shows the port names on both sides.
- No mounting holes (open question).

**Project rule `splice.kicad_dru`:** Q1's own pads may be 0.12 mm apart. This is TI's land pattern: 0.15 mm gate-to-source, 0.14 mm after footprint rounding. V<sub>GS</sub> is 12 V or less, so the 48 V POWER clearance doesn't apply. It is not a vendor exception: JLC's minimum is 0.09 mm.

## BOM (JLC stock as of 2026-10-15, from `pcbstudio parts`)

| Ref | Part | MPN | Mfr | JLC | JLC stock |
|---|---|---|---|---|---|
| J1-J3 | USB-C 2.0 receptacle, 5 A | USB4110-GF-A | GCT | C5143397 | 4,779 |
| U1 | Ideal-diode controller | LM5050MKX-1/NOPB | TI | C473393 | 20,021 |
| Q1 | 100 V 12 mΩ N-FET, SON 3.3 × 3.3 | CSD19537Q3 | TI | C478469 | 2,966 |
| D1 | 100 V 1 A Schottky, SOD-123W | PMEG10010ELRX | Nexperia | C179426 | 22,791 |
| D2 | TVS 51 V, SMA | SMAJ51A-13-F | Diodes Inc | C134994 | 4,660 |
| D3 | LED red 0603 | LTST-C190KRKT | Lite-On | C94869 | 275,642 |
| R1, R2 | 5.1 k 1 % 0402 | RC0402FR-075K1L | YAGEO | C105872 | 2.35 M |
| R3 | 47 k 1 % 0402 | RC0402FR-0747KL | YAGEO | C93943 | 5.5 M |
| R4 | 100 Ω 1 % 0402 | RC0402FR-07100RL | YAGEO | C106232 | 9.2 M |
| R5 | 47 k 1 % 0603 (75 V) | RC0603FR-0747KL | YAGEO | C105579 | 160,829 |
| C1, C3 | 1 µF 100 V X7S 0805 | GCM21BC72A105KE36L | Murata | C126585 | 24,212 |
| C2 | 100 nF 100 V X7R 0603 | GRM188R72A104KA35D | Murata | C77058 | 48,414 |
| TP1-TP3 | 1 mm test pads | (no part) | | | |

- DigiKey and Mouser numbers are in the symbol fields.
- DigiKey and Mouser showed **0 stock for LM5050MKX-1/NOPB** (JLC has 20 k).
- Parts cost is about $8 per board at JLC qty-1 prices. Most of it is the three connectors (3 × $1.48) and Q1 ($0.84).

## Verification done

- **ERC:** 0 errors, 0 warnings.
- **KiCad 10 DRC with schematic parity** on the real project: **0 violations / 0 unconnected / 0 parity**.
- **`pcbstudio drc`:**
  - JLCPCB standard: **PASS** (0 / 0 / 0). JLCPCB HDI and PCBWay HDI also pass.
  - Project rules: 3 × `lib_footprint_issues` (see open question 1).
  - PCBWay standard: fails on via annular ring (0.1 mm; PCBWay wants 0.15 mm). Not targeted.
- **`pcbstudio check`:** exit 0, with no vendor exceptions.
- **Track audit:** every segment is at 0/45/90°.
- **Visual review:** net-coloured plots of both layers, a KiCad 3D render, and a `pcbstudio review` of HEAD.

## Not verified

- **From memory or listings, not datasheets:**
  - USB4110 48 V / 5 A rating and its per-contact current;
  - PMEG10010ELR forward voltage at 0.2–0.5 A;
  - SMAJ51A ratings (taken from the JLC/DigiKey listing text);
  - the GCT datasheet URL.

  The LM5050-1 and CSD19537Q3 values above were read from the TI datasheets.
- **Motor board brown-out margin:** whether the motor board starts reliably from about 4.3–4.6 V on VBUS (laptop 4.75–5.25 V minus D1). Its TPSM365R6 makes 3.8 V, then an LDO makes 3.3 V, so the buck will run close to dropout. Bench-check this with the actual laptop.
- **LM5050 leakage with VS unpowered:** how much current the OUT pin draws in HOST-only mode. The datasheet only specifies the case where VS is powered.
- **Impedance:** solver estimate only, no JLC impedance-controlled stackup.
- **Thermals:** no simulation. Q1 dissipates about 0.3–0.5 W into the drain pour.
- **Hot-plug overshoot:** not measured.
- **Missing 3D models:** Q1, D1 and D2 have no 3D models in the stock libraries.

## Open questions for the owner

1. **pcb-studio snapshot vs project-local footprint library.** `pcbstudio drc` copies only top-level project files, not `splice.pretty/`, so its project-rules run reports *"footprint library 'splice' is not enabled"* for J1-J3 (3 warnings). KiCad on the real project reports 0. I tried `.kicad_pro` DRC exclusions, but kicad-cli does not apply them to this check type. Options:
   - (a) move `GCT_USB4110GFA_HoleClr` into `hardware/libs/` (I was not allowed to write outside `hardware/splice`);
   - (b) let pcb-studio snapshot `*.pretty` dirs;
   - (c) use the untrimmed shared footprint plus a JLC vendor exception like the one already approved in `compact.kicad_dru` (needs your approval for this board);
   - (d) set `lib_footprint_issues` to ignore in this project.
2. **SBU / DISCO_BUS.** What should the chain do at the splice? Right now SBU only goes to TP1/TP2. A 0 Ω link to J2's SBU pins (for an upstream bus from the supply side) would need a re-route through the VIN pour.
3. **48 V supply connector.** Is it really a USB-C cable, with no CC handshake? If the supply waits for an Rd before enabling, J2 needs two 5.1 kΩ resistors to GND. Without them, nothing comes out of the supply.
4. **Mis-plug hazards that remain.** All three ports are identical USB-C receptacles; only the silkscreen (`HOST`, `48V IN`, `BOARD` on both sides) tells them apart.
   - A **laptop in BOARD (J3)** sees 48 V on its VBUS, because BOARD VBUS is always live. A "cold socket" (enable Q1 only when the motor board's Rd is seen on J3 CC, using the LM5050 OFF pin) would fix it, but needs a small detector circuit and a bias rail.
   - **48 V into HOST (J1)** feeds the motor board through D1 (1 A), which fails under motor load. A 60 V PTC would protect it.
   - Want either added?
5. **Hot-plug on the motor board.** Plugging a live splice into the motor board (or the 48 V cable into the splice) rings into the motor board's ceramics. D2 clamps at about 60–80 V, which is above its 60 V FETs. The motor board's TVS5200 is DNP in the JLC variant. Consider fitting it, or adding bulk electrolytic damping (no room on this board as laid out).
6. **Ground loop.** Laptop GND and 48 V supply GND are joined here. Use a floating-output 48 V supply, so motor return current can't flow through the laptop's USB ground.
7. **USB ESD.** There is no ESD array on D+/D- here; it relies on the motor board's protection. Add one (for example a USBLC6-2) if the splice will be handled a lot.
8. **Enclosure and mounting.** There are no mounting holes. M2 holes would need about 3 mm more board in one direction.

## Files

- `splice.kicad_pro`: net classes POWER/USB/Default.
- `splice.kicad_sch`, `splice.kicad_pcb`.
- `splice.kicad_dru`: the Q1 rule.
- `splice.pretty/`: the trimmed USB4110 footprint.
- `sym-lib-table`: uses `../libs/USB4110_GF_A`. `fp-lib-table`: uses `splice.pretty`.

The schematic and board were generated by script; the scripts are not committed. Edit them in KiCad from here on.
