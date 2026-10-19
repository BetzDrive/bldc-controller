# Splice board v2: architecture proposal (phase 1)

Status: **approved with the defaults (owner, 2026-10-18) and built as v2.** The schematic and PCB in this directory implement it; `DESIGN.md` describes the as-built board, its BOM and the deviations from this proposal. Version 1 is in git history (commit b4218b1 and earlier).

Stock figures are live from `pcbstudio parts` on 2026-10-15; the regen-clamp parts (§4.11) were checked on 2026-10-18. Anything marked *(unverified)* comes from memory, a distributor listing, or a block diagram rather than a datasheet table.

---

## 1. Requirements

From the owner (quoted):

1. **PD input.** *"The 48V 5A input should be negotiated using PD so we can get that out of a supply."* This needs a USB PD 3.1 EPR sink that requests 48 V / 5 A (240 W) from a standard EPR source.
2. **Shunt and no back-feed.** *"we'll need to add a shunt in the power splitter anyways so we can safely power off a 240W usb-C output and not drive negative current into it."* The 48 V path needs current measurement, and no reverse current may flow into the supply (motor regen, or bulk caps when the supply turns off).
3. **Default off.** *"have the input/output default off until the power input is negotiated by the computer. That way there's no way for it to just passively provide power."* and *"I think using a hot swap controller with the same micro driving it should do?"*
4. **MCU in the data path.** *"having the micro handle the high frequency comms might actually be better so we just talk straight to this micro and it is also a dual USB role (in and out)."*
5. **Headers.** *"Please also add a uart interface via headers."* (This proposal adds SWD for the splice MCU too.)
6. **Kept from v1.** *"I do, however, want to be able to flash a board with only a USB plugged in."*
7. **Safety.** No state may put 48 V on a laptop. Mis-plugs (laptop in BOARD or POWER IN, 48 V source in HOST) must be handled, or at least not destroy anything. The PC's 5 V and the 48 V never meet.
8. **Regen clamp.** *"I didn't see the splice board with regen clamp attachment point"* and *"Can you make it an xt30? For pretty high current dissipation"*.
   - Because of requirement 2, the ideal diode blocks regen from the supply by design. Motor regen and DC-link pumping therefore have to be dumped on purpose.
   - The fix is a hardware brake chopper on the motor-side bus (VBUS_BOARD), with an **XT30** attachment point for an off-board brake resistor (§4.11).

**What v1 has that still applies:** the three-port layout (HOST / POWER IN / BOARD) on USB4110-GF-A receptacles; separate 5.1 kΩ Rd per CC pin on HOST; a 100 V Schottky (PMEG10010ELR) as the barrier between the laptop's 5 V and the bus; an LM5050-1 ideal diode on the 48 V path; laptop and supply grounds tied (with the ground-loop caveat).

**Facts about the motor board** (`hardware/compact`, read only):
- J1 is a USB4110-GF-A. CC1 and CC2 each have a 5.1 kΩ Rd; there is no PD.
- D+/D- go to the RP2354's native USB (Full-Speed). SBU1/SBU2 carry DISCO_BUS.
- It boots from about 5 V on VBUS (TPSM365R6, EN = VIN).
- About 40 µF nominal DC link of 100 V MLCC. Its effective capacitance at 48 V bias is much lower *(DC-bias derating, not quantified)*.
- 60 V FETs (IQE022N06LM5CGSC), with about 58.5 V breakdown at -25 °C.
- TVS5200 flat-clamp on VBUS (54 V min breakdown, about 60 V clamp). It is **fitted** and bought through JLC Global Sourcing since D73 (commit c6c9ed5).

---

## 2. Recommended architecture in one paragraph

An **RP2354A** (same silicon as the motor board, flash in the package) is the USB device the laptop talks to. It is also a **PIO-USB Full-Speed host** toward the motor board. Two **TS3USB221E** muxes let the MCU switch the laptop straight through to the motor board for `picotool` flashing.

On POWER IN, a **TPS26750** PD 3.1 controller behind a **TPD4S480** 48 V port protector negotiates **48 V / 5 A EPR**, but only when the MCU loads its configuration (on command from the PC).

The 48 V path to the motor board runs through:
- a **5 mΩ shunt**, read by an **INA237** and the **TPS48111** smart high-side driver;
- the TPS48111's main FET, which has a pre-charge branch for inrush;
- an **LM5050-1** ideal-diode FET that blocks reverse current.

The output is **cold by default**: two independent MCU signals must both say "on", and a hardware UVLO keeps it off below about 40 V.

The laptop 5 V reaches the motor board only through a **TPS2553** current-limited switch (default off) plus the v1 100 V Schottky. A **LMR38020** buck (4.2-80 V in) makes 3.3 V from whichever source is present, laptop 5 V or PD VBUS, so the MCU runs from either.

A **self-powered hardware brake chopper** sits on VBUS_BOARD, downstream of the ideal diode. A TLV1805 comparator with hysteresis drives a UCC27517 gate driver and a 100 V FET. It turns on at 53.0 V and releases at 51.5 V, dumping regen into an **off-board brake resistor on an XT30** (about 10 Ω). The chopper is armed whenever VBUS_BOARD is above about 14 V, whatever the firmware is doing or whether the output is on. A hardware duty/energy limiter and a series fuse stop a stuck chopper from cooking the resistor. The MCU only gets telemetry, a time-limited self-test pulse and a latch reset.

---

## 3. Block diagram

```
                       +--------------------------- splice v2 ---------------------------------------+
 HOST J1 (laptop)      |                                                                              |
  VBUS_HOST ---+-------+--[TPS2553 EN=MCU, ILIM ~1 A]--[D1 PMEG10010 100V]---+                        |
               |       |                                                     |                        |
               +--[D4 PMEG10010]--+                                          |                        |
  CC1/CC2 --5k1 Rd each, + ADC ---|---> MCU (reads laptop Rp advert)         |                        |
  D+/D- --[ESD TPD2E2U06]--[MUX_H]--ch0--> RP2354A native USB (device)       |                        |
                       |          ch1--+ BYPASS pair                         |                        |
                       |               |                                     |   BOARD J3 (motor bd)  |
                       |  [MUX_B] ch1--+                                     +---- VBUS_BOARD ------> |
                       |    common <================ D+/D- ======================================>    |
                       |          ch0--> RP2354A PIO-USB host (GPIOn, n+1; 15k pull-downs)            |
                       |  BOARD CC1/CC2 --[TPD4S480 #2]-- Rp 36k-to-3V3 + ADC --> MCU (cold-socket)   |
                       |  BOARD SBU1/SBU2 --[TPD4S480 #2]--> MCU GPIO (DISCO_BUS)                     |
                       |                                                                              |
 POWER IN J2 (EPR src) |                                                     ^ VBUS_BOARD             |
  VBUS_PWR --+--[TVS5200]                                                    |                        |
             |                                                               |                        |
             +--[Rsh 5 mOhm]--+--[Q1 main, TPS48111 PU/PD]--+--[Q3 ORing, LM5050-1]--+                |
             |                |                             |   ^ OFF <- MCU (pull-up = off)          |
             |                +--[Rpre ~100R]--[Q2 pre]-----+                                         |
             |   CS+/CS- -> TPS48111 (OCP/SCP, IMON, FLT)   INP, INP_G, EN/UVLO <- MCU                |
             |   IN+/IN- -> INA237 (I2C, ALERT) ; INA237 VBUS = VBUS_BOARD                            |
             +--[D5 PMEG10010]--+--> LMR38020 buck (4.2-80 V in) --> +3V3 (MCU, INA, muxes, ...)      |
                                ^ also fed from VBUS_HOST via D4                                      |
  CC1/CC2 --[TPD4S480 #1]-- TPS26750 (I2C to MCU; config loaded by MCU; SafeMode = no sink path)       |
  VBUS_PWR --> TPD4S480 VBUS -> VBUS_LV (x0.42 in EPR) -> TPS26750 VBUS                               |
                       |                                                                              |
  J4 UART (JST-SH 4p: 3V3, TX, RX, GND)   J5 SWD (Pi 3-pin JST-SH)   BOOTSEL + RUN buttons   3 LEDs   |
                       |                                                                              |
                       |  REGEN CLAMP on VBUS_BOARD (self-powered, no firmware needed):               |
                       |   VBUS_BOARD --[F1 5 A slow 125 V]--+--> J6 XT30PW-F pin "+"   ==> R_brake    |
                       |                                     |      (off-board, ~10 R)       (wire-  |
                       |                       D6 PMEG10030 -+  (flyback, K at "+")         wound)   |
                       |                                     |                                        |
                       |   J6 pin "-" (BRAKE_DRN) -----------+--[Q4 CSD19537Q3 D]  S -> GND           |
                       |   VBUS_BOARD -> TPS7A4001 -> +12V_BRK (gate rail; UCC27517 UVLO holds off)   |
                       |   VBUS_BOARD -> 0.1 % divider + RC (~3 us) -> TLV1805 (+ TLV431B ref,        |
                       |        hysteresis: ON 53.0 V / OFF 51.5 V) -> UCC27517 IN+ -> Q4 gate        |
                       |   duty integrator (tau ~2 s) -> latch -> UCC27517 IN- (inhibit)               |
                       |        + 2N7002 pulls TPS48111 INP low (output off) ; BRK_FAULT -> MCU        |
                       |   MCU: BRK_ACTIVE (in), BRK_FAULT (in), BRK_TEST (AC-coupled <= 2 ms pulse),  |
                       |        BRK_RST (AC-coupled edge)                                             |
                       +------------------------------------------------------------------------------+
```

**Ports:**
- **HOST:** data plus 5 V.
- **POWER IN:** VBUS, CC and GND. D+/D- and SBU are not connected.
- **BOARD:** VBUS, CC, D+/D- and SBU.
- **BRAKE (J6, XT30):** brake resistor only. Pin "+" = VBUS_BOARD through F1; pin "-" = chopper FET drain. **Pin "-" is not ground.**

The PC's 5 V reaches VBUS_BOARD only forward through D1 (100 V reverse). The 48 V reaches it only through Q1 + Q3. Nothing connects VBUS_HOST to VBUS_PWR except the two Schottky anodes feeding the buck: D4 and D5 are both reverse-blocking toward their sources.

---

## 4. Decisions and alternatives

### 4.1 PD 3.1 EPR sink: TPS26750 + TPD4S480 (recommended)

| Option | EPR 48 V sink | High-voltage pins | External parts | Firmware burden | Stock |
|---|---|---|---|---|---|
| **TI TPS26750** + **TPD4S480** | Yes. PD3.1 EPR 28/36/48 V and AVS, USB-IF certified. The EVM is specified for 240 W (48 V / 5 A) sink. | TPS26750: VBUS 28 V abs, CC 26 V abs. It needs the TPD4S480: CC and SBU OVP to 63 V, VBUS divider ×0.42 in EPR, VBUS 63 V abs (only 24 V abs if VPWR = 0). | TPD4S480, flat-clamp TVS, about 10 passives. No sink FET is needed: our hot-swap path is the sink switch and the TPS26750 runs in SafeMode. | Medium. The MCU loads a TI-tool-generated config bundle over I2C at boot (no EEPROM), then reads status and contract over the documented Host Interface. Policy (EPR entry, keep-alive) runs in the TPS26750. | TPS26750SRSMR: JLC C42166327 **148**, DigiKey 6,184, Mouser 820. TPD4S480RUKR: JLC C43131250 2,866, DK 4,524, Mouser 8,330. |
| Hynetek **HUSB238A** | Yes, in I2C mode (48 V / 5 A EPR FPDO and AVS). GPIO mode stops at 28 V. | VBUS, GATE, CC: 33 V abs. For 48 V the datasheet (Fig. 6) puts an unspecified "Voltage Regulator" in front of the VBUS pin. Its OVP and UV thresholds for requests above 26 V are 31 V and 22.4 V, so that regulator must hold the pin in that window. | Clamp regulator (design not published), CC protection (TPD4S480 recommended at 48 V). | Medium-high. The **register map is not public**: only names (SRC_PDO, GO_COMMAND, CONTROL1.ENABLE) appear. Community drivers use a reverse-engineered map. | JLC C24833806 3,134, $0.64. Not at DigiKey or Mouser. |
| FUSB302B PHY + EPR stack in RP2354 firmware | PHY-level OK (BMC is unchanged in EPR). Extended and chunked messages, EPR_Mode entry, EPR_Request and the keep-alive are all ours to write. | CC needs TPD4S480. The VBUS pin is not 48 V rated *(unverified: 28 V abs from memory)*. | TPD4S480, VBUS divider to an ADC. | **High.** No mature open-source EPR sink stack *(unverified)*. Certification-grade timing is ours. | FUSB302BMPX: JLC C132291 6,829, DK 5,645. |
| WCH CH224A/Q, Diodes AP33772S | **No.** EPR, but 28 V maximum. | – | – | – | Rejected. |

**Why TPS26750:** TI's EVM is exactly our case, a 48 V / 5 A EPR sink built with the TPD4S480. The host interface is documented, and there is a certified PD stack.

Its SafeMode strap behaves this way: *"The device does not enable the sink path. USB PD is disabled until configuration is loaded."* That gives the owner's "negotiated by the computer" behaviour in hardware. Until the MCU (commanded by the PC) loads the config, the port shows only Rd and gets vSafe5V. The datasheet says: *"If no EEPROM is detected, then the device waits for an external host to load a configuration."*

The risk is JLC stock (148): consign from DigiKey, or fall back to the HUSB238A. **Owner decision, Q3.**

**Notes:**
- **Power for the protector.** Power the TPD4S480 VPWR from the TPS26750 LDO_3V3, not from the MCU rail, so it is always up whenever VBUS is present. Its VBUS pin is only 24 V abs when VPWR = 0. The TI EVM block diagram shows LDO_3V3 feeding the TPD4S480 *(verify on the EVM schematic)*.
- **Cable.** EPR needs a **240 W EPR cable** (5 A, 50 V, e-marked, EPR-capable). The **source** checks the e-marker before it offers EPR PDOs, so a 100 W cable silently caps the contract at SPR (20 V max). The supply must also offer a **48 V EPR PDO**. Some "240 W" bricks advertise only 28 V or 36 V EPR *(unverified, check the chosen supply)*.

**Datasheets:**
- TPS26750: https://www.ti.com/lit/ds/symlink/tps26750.pdf
- TPS26750EVM user guide: https://www.ti.com/lit/ug/slvucp8a/slvucp8a.pdf
- TPD4S480: https://www.ti.com/lit/ds/symlink/tpd4s480.pdf
- HUSB238A: https://www.hynetek.com/uploadfiles/site/219/news/ebc04ecb-03e3-4e21-bf36-24dd12fb4448.pdf
- FUSB302B: https://www.onsemi.com/pdf/datasheet/fusb302b-d.pdf
- CH224: https://www.lcsc.com/datasheet/C46061833.pdf
- AP33772S: https://www.diodes.com/part/view/AP33772S

### 4.2 48 V switch: TPS48111 (inrush, OCP, MCU control) + LM5050-1 (reverse blocking)

**What is needed:**
- 5 A continuous at 48 V nominal (50.4 V maximum from an EPR source);
- default off and MCU-enabled;
- inrush control into about 40 µF (½CV² ≈ 46 mJ per turn-on);
- fast overcurrent and short-circuit cut-off with a fault flag;
- **no reverse current while on**;
- 100 V absolute maximum ratings, so a surge clamp is not fighting a 60-65 V IC rating.

| Option | Abs max | Reverse current while ON | Inrush | MCU / diagnostics | Stock | Verdict |
|---|---|---|---|---|---|---|
| **TPS48111-Q1** (smart high-side driver) **+ LM5050-1** ideal diode | 100 V (TPS4811 VS, CS±, SRC), 100 V (LM5050) | Blocked by the LM5050 (turn-off at -28 mV, about 25 ns plus gate discharge; v1 datasheet read) | TPS48111 **pre-charge driver G** with its own input INP_G drives a small FET plus resistor. The main FET closes at near-zero V<sub>DS</sub>, so no FET-SOA problem. | INP, INP_G, EN/UVLO, FLT_I (latch-off OCP), IMON. OCP 10-30 mV and SCP 19-45 mV, adjustable. SCP response 1.2 µs. | TPS48111LQDGXRQ1: JLC C17558994 **6,637**, DK 7,019, Mouser 9,982. LM5050MKX-1: JLC 20,026 (DK/Mouser 0). LM5050MK-1: JLC 5,576, DK 1,456. | **Chosen** |
| LM5069 hot-swap (power-limited) + LM5050-1 | 100 V | via LM5050 | The FET runs in linear mode under a power limit, so FET SOA must be checked. | EN via UVLO, PGD, latch (-1) or retry (-2). No current monitor. | LM5069MM-2: JLC 6,421, **DK/Mouser 0**. LM5069MM-1: JLC 108. | Good fallback |
| LM74912-Q1 (ideal diode + breaker, back-to-back) | 65 V operating | Yes, integrated | HGATE dv/dt | EN, FLT, IMON | JLC **94**, DK 1,871 | Rejected: 65 V class, low JLC stock |
| TPS2663x / TPS1663x eFuse (integrated 31 mΩ FET) | 60 V class | TPS2663 has reverse-polarity / blocking features *(not read)* | dV/dt cap | IMON, FLT, EN | TPS26632RGER: JLC 885 | Rejected: 60 V rating leaves no clamp margin; 0.8 W in the IC at 5 A |
| LTC4368 (100 V, bidirectional breaker) | 100 V | Yes (reverse-current trip) | None built in | SHDN, FAULT | JLC ≤ 54, DK 12,602 | Rejected: JLC stock, cost ($8) |

**Topology** (see the diagram):
```
VBUS_PWR → Rsh → Q1 (drain at input) → node X → Q3 (LM5050, source at X) → VBUS_BOARD
```
Q2 + Rpre bypass Q1 for pre-charge.

**With everything off:**
- Q1 blocks forward current.
- Q3's body diode blocks reverse current.
- The pair acts as a back-to-back switch, so VBUS_BOARD is fully isolated in both directions.

**Turn-on sequence (MCU):**
1. LM5050 OFF goes low.
2. INP_G goes high (pre-charge through Rpre).
3. Wait until the INA237 reads VBUS_BOARD within about 1 V of VIN, with a timeout.
4. INP goes high and INP_G low.

**Parts:**
- **Q1 / Q3:** CSD19537Q3 (100 V, 12.1 mΩ, SON3.3; same as v1). Each dissipates 0.30 W at 5 A and 25 °C, about 0.5 W hot.
- **Q2:** AP5N10S or BSS123 (100 V SOT-23).
- **Rpre about 100 Ω:** peak 0.48 A, τ = 4 ms, done in about 20 ms. It absorbs the 46 mJ. Its single-pulse rating and the firmware timeout (pre-charge into a short dissipates 23 W) must be checked in phase 2 *(open item)*.

**Hardware interlocks** that firmware cannot override:
- TPS48111 EN/UVLO divider set to about **40 V**. The output can only be on with an EPR 48 V contract present, and it drops out on a Hard Reset or detach.
- TPS48111 OCP (6 A at 30 mV / 5 mΩ) and SCP (8 A at 40 mV), latch-off.
- LM5050 reverse turn-off.
- LM5050 **OFF pulled up to 3V3**, so it is off by default.
- **INA237 ALERT (open drain) wired onto the INP net** (the MCU drives INP through 1 kΩ). An over-current, under-current (negative) or over-voltage alert therefore cuts the switch in about 75 µs without software.

**Why not reverse blocking with Q1 alone:** a back-to-back pair under the TPS48111 blocks only while off. While on, regen would flow back into the supply. The owner explicitly requires that it must not.

**Datasheets:**
- TPS4811-Q1: https://www.ti.com/lit/ds/symlink/tps4811-q1.pdf
- LM5050-1: https://www.ti.com/lit/ds/symlink/lm5050-1.pdf
- LM5069: https://www.ti.com/lit/ds/symlink/lm5069.pdf
- LM74912-Q1: https://www.ti.com/lit/ds/symlink/lm74912-q1.pdf

### 4.3 Surge clamp: TVS5200 flat-clamp (recommended) vs SMAJ51A

The v1 SMAJ51A clamps at **82.4 V** at 4.9 A. That is above the TPD4S480 VBUS limit (63 V) and well above the motor board's 60 V FETs.

The TI **TVS5200** fits this job:
- 52 V standoff, flat clamp 58.9 V typical at 20 A, 30 A (8/20 µs), DFN1616;
- TI's datasheet names *"48V USB Type-C EPR"* and protecting the TPD4S480 as its application;
- the motor board already uses it.

**Stock:** DigiKey **2,182**; Mouser 0; not in JLC's own stock. It can be bought through **JLC Global Sourcing**, as the motor board already does since D73 (c6c9ed5). The alternative is the SMAJ51A (JLC C134994, 4,660) with its higher clamp. **Owner decision, Q4.**

**Interaction with the regen clamp (§4.11):** the brake chopper turns on at 53.0 V (53.5 V worst case), below the TVS5200's 54 V minimum breakdown. The chopper handles sustained regen, and the TVS on both boards only handles fast transients the chopper (about 3.5 µs response) cannot follow. With the SMAJ51A the ordering still holds (breakdown 56.7 V min), but its clamp is higher.

PD itself keeps transients low:
- a PD source puts out only vSafe5V at plug-in;
- it ramps to 48 V at a limited slew;
- the BOARD output is cold when cables are plugged.

The clamp is therefore for abnormal events (unplug under load, cable inductance, ESD).

Datasheet: https://www.ti.com/lit/ds/symlink/tvs5200.pdf

### 4.4 Current and voltage monitor: INA237 + 5 mΩ shunt

**INA237AIDGSR** (JLC C2864837 **3,841**, $1.94; DK 13,869; Mouser 12,517):
- 85 V common mode;
- 16-bit;
- ±163.84 mV / ±40.96 mV ranges;
- ALERT with a 75 µs response.

The 20-bit INA228 has 0 stock at JLC, DigiKey and Mouser, and the INA238 has 483 at JLC and 0 at DigiKey, so the INA237 is the in-stock part. 16 bits is plenty for this job.

**Shunt:** **5 mΩ 2512, 1 %, 3 W**, e.g. RLP25FEGMR005 (JLC C393074, 218,901). It is shared, Kelvin-connected, by the INA237 (IN+/IN-) and the TPS48111 (CS+/CS-).
- 25 mV at 5 A;
- 0.125 W;
- the INA237 runs on its ±40.96 mV range (±8.2 A full scale), with 1.25 µV = 250 µA resolution *(computed)*;
- negative current is measurable for the "never back-feed" log and alert.

The INA237 bus-voltage pin measures **VBUS_BOARD**, which the pre-charge sequence needs. VIN comes from the TPS26750 VBUS ADC (via the Host Interface) or an RP2354 ADC divider.

Datasheet: https://www.ti.com/lit/ds/symlink/ina237.pdf

### 4.5 MCU: RP2354A, native USB device + PIO-USB host

- **RP2354A** (JLC C41378174 **11,375**, $1.28):
  - QFN-60 7 × 7;
  - **2 MB flash in the package**, so no QSPI flash part;
  - A4 stepping, which **fixes erratum E9** (GPIO pull-down latch). That matters for the PIO-USB host pull-downs.
  - It is the same chip and SDK as the motor board.
- **USB:**
  - native USB = **device** to the laptop (TinyUSB);
  - **Pico-PIO-USB** = Full-Speed **host** toward the motor board.
  - This "dual mode" is the library's documented use case.
- **Pico-PIO-USB constraints:**
  - D+ and D- on **adjacent GPIOs** (DM = DP + 1);
  - system clock a multiple of 12 MHz (120, 144 or 240 MHz);
  - the host stack usually runs on core 1.
- **External parts:**
  - 15 kΩ host pull-downs on the PIO side of MUX_B;
  - 27 Ω series resistors;
  - ABM8-272-T3 12 MHz crystal (JLC C20625731 6,233; DK 27,653), the Raspberry Pi reference part;
  - 3.3 µH 2016 inductor for the core SMPS, e.g. AFE201610S3R3MBT (JLC C22459316 3,755) *(check its DCR against the RP2350 hardware design guide)*.
- **Two USB controllers instead?** An STM32F4 (two FS PHYs), STM32H7, or WCH CH32V307 (USBHS + USBFS) avoids PIO-USB. It costs the owner's RP2350 ecosystem, toolchain and shared firmware, though, and FS host through PIO is proven. **Rejected.**
- **GPIO budget** (RP2354A has 30 GPIO, 4 with ADC):

| Function | Pins |
|---|---|
| PIO-USB D+/D- | 2 |
| I2C (TPS26750, INA237) | 2 |
| TPS26750 IRQ, INA237 ALERT | 2 |
| TPS48111 INP, INP_G, EN/UVLO pull-down, FLT_I | 4 |
| LM5050 OFF | 1 |
| TPS2553 EN, FAULT | 2 |
| MUX SEL | 1 |
| ADC: HOST CC1/CC2, BOARD CC1/CC2 | 4 |
| DISCO_BUS (SBU1, SBU2) | 2 |
| UART TX/RX | 2 |
| TPD4S480 FLT (×2, wired-OR) | 1 |
| LEDs | 3 |
| spare | 4 |

  This is tight but it fits. **The regen clamp (§4.11) adds 5 more pins** (BRK_ACTIVE, BRK_FAULT, BRK_DRN, BRK_TEST, BRK_RST). With the OUTPUT ON LED driven from hardware, that leaves 0 spare. RP2354B (QFN-80, 48 GPIO, 8 ADC; JLC 3,249) is the fallback if the schematic grows.
- Pico-PIO-USB: https://github.com/sekigon-gonnoc/Pico-PIO-USB
- E9 fix in A4: https://www.cnx-software.com/2025/07/29/raspberry-pi-rp2350-a4-stepping-fixes-e9-gpio-erratum-9-glitching-bugs-introduces-2mb-flash-variants/

### 4.6 MCU power: diode-OR into a 4.2-80 V buck

The MCU must run from:
- **laptop 5 V alone**;
- **PD VBUS alone**: first 5 V (vSafe5V, before any contract, so the MCU can load the TPS26750 config), then 48 V after the contract.

So the buck input sees 4.5-50.4 V.

**LMR38020FDDAR** (TI SIMPLE SWITCHER):
- 4.2-80 V in, **85 V abs max** (LMR380x0 datasheet), 2 A, SO-PowerPAD-8;
- JLC C5149193 **20,456**, $1.04 (DK 0, Mouser 50);
- set to 3.3 V, with a 4 × 4 mm inductor;
- the load is under 100 mA, about 4 mA drawn from 48 V.

**Alternatives:**

| Part | Range | Why not chosen |
|---|---|---|
| TPSM365R6 module | 3-65 V, 70 V abs; JLC 4,543, $6.54 | Smaller BOM but less margin and costly |
| LM5164 | 6 V min | Fails at 5 V |
| LMR38010 | 1 A | JLC 78 to 1,280 depending on variant |

**Inputs:** D4 (from VBUS_HOST) and D5 (from VBUS_PWR) are PMEG10010ELR (100 V). From laptop 5 V the buck sees about 4.6 V, above its 4.2 V minimum.

*Check in phase 2:* light-load mode (PFM vs FPWM) and minimum-on-time at 50 V → 3.3 V.

### 4.7 Laptop 5 V to the motor board: TPS2553 + Schottky (default off)

**TPS2553DBVR:**
- current-limited (set about 1.0-1.2 A), EN active-high with a pull-down, so **default off**;
- FAULT flag;
- reverse-voltage comparator;
- 7 V abs.
- Stock: JLC C55266 **54,201**, DK 5,759.

It feeds **D1 PMEG10010ELR** (v1 part, 100 V), which is the 48 V barrier: with 48 V on VBUS_BOARD it is reverse-biased by about 43 V, and the TPS2553 output never sees more than its own 5 V.

**How the MCU uses it:**
- It reads the laptop's Rp advertisement on HOST CC (ADC: Default / 1.5 A / 3 A) and can refuse or limit board power.
- It turns the switch off before any 48 V enable. This is firmware mutual exclusion; D1 is the hardware guarantee.

**Drop:** about 85 mΩ plus about 0.45 V. The motor board sees about 4.4-4.6 V, the same brown-out margin question as v1 (still unverified on the bench).

### 4.8 USB data path and flashing: recommend (b) analog bypass, keep (a) as firmware

**Hardware:** two **TS3USB221E** (1:2 USB 2.0 switch, 1.5 × 2 mm, R<sub>ON</sub> 6 Ω, 1 GHz; JLC C129313 **6,910**, DK 20,761).
- **MUX_H:** common = HOST D+/D-; ch0 = RP2354 native USB; ch1 = BYPASS pair.
- **MUX_B:** common = BOARD D+/D-; ch0 = PIO-USB host GPIOs (with 15 kΩ pull-downs); ch1 = BYPASS pair.
- **One SEL GPIO with a pull-down; OE tied enabled.**
  - The power-on default is **laptop ↔ splice MCU** and **splice host ↔ motor board**.
  - A blank splice RP2354 boots into its USB bootrom on the default path, so the splice is always flashable over USB.
  - In bypass, the PIO pull-downs and RP2354 pins are completely disconnected from the laptop ↔ motor board pair.

**(b) Bypass flashing flow, USB-only:**
1. Only the laptop is connected. The splice enumerates (CDC console + vendor interface).
2. `splice board5v on`. The MCU checks BOARD CC first: it must see Rd and must not see Rp (see §6). Then it enables the TPS2553.
3. `splice bypass on [timeout]`. The splice drops off the bus and the motor board's RP2354 enumerates directly at the laptop.
4. Use stock `picotool` / UF2 / the motor board's own CDC.
5. Leave bypass by pressing the splice MODE button, unplugging HOST, or letting the optional timeout expire.

**(a) Bridge** (firmware feature later, no extra hardware):
- The splice's PIO host enumerates the motor board (RP2354 bootrom VID 2E8A / PID 000F, or its application).
- It speaks picoboot to it and exposes a vendor endpoint to the PC.
- Flashing then works without the splice leaving the bus, including while 48 V is on.

**Trade-offs:**

| | (b) analog bypass | (a) MCU bridge |
|---|---|---|
| Hardware | 2 × TS3USB221E (+$0.75, about 10 mm²) | none beyond PIO host |
| Flashing tools | stock picotool, works on day 1 | needs splice firmware + custom PC tool, or a USB proxy |
| Splice control while flashing | lost (the splice keeps enforcing safety on its own) | kept |
| Motor board's own CDC/debug to PC | native | must be proxied per interface type |
| Recovery if splice firmware is broken | splice bootrom on default path + BOOTSEL button + SWD | depends on splice firmware |
| Signal integrity | 2 × 6 Ω + 2 × 6 pF in the path; fine at FS 12 Mb/s | FS through PIO |

**Recommendation: (b) in hardware, (a) as a later firmware feature.** The mux makes flashing robust from day one at trivial cost. The bridge can be added without a re-spin.

**Limits of both:** neither can force the motor RP2354 into BOOTSEL if its application is valid but its USB is dead (no BOOTSEL strap reaches the splice). The usual ways in still apply:
- picotool reboot via the app's reset interface;
- a blank or invalid image boots into the bootrom;
- SWD on the motor board.

The splice can power-cycle the motor board (TPS2553 EN) to help.

### 4.9 CC handling and cold socket

- **HOST:** two 5.1 kΩ Rd (v1). Each CC also goes to an ADC through 10 kΩ, to read the laptop's Rp current advertisement.
- **POWER IN:** CC goes through TPD4S480 #1 to the TPS26750. The TPD4S480 includes dead-battery Rd, so an EPR source sees a sink even while the splice is unpowered.
- **BOARD:**
  - CC goes through **TPD4S480 #2**, which gives 63 V short-to-VBUS protection: a 48 V VBUS sits next to CC in the plug.
  - The splice presents **Rp (36 kΩ to 3V3, the "default USB" value)** and reads the CC voltage on an ADC:
    - motor board's 5.1 kΩ Rd → about 0.41 V *(computed)*;
    - open → 3.3 V;
    - another source's Rp → higher than the Rd level.
  - The second TPD4S480 also protects **SBU1/SBU2 (DISCO_BUS)** before they reach MCU GPIOs. Its VBUS-divider and EPR_BLK functions are unused *(check in phase 2 how to tie its VBUS pin)*.

### 4.10 Headers, buttons, LEDs

- **UART:** JST-SH 4-pin (SM04B-SRSS-TB(LF)(SN), JLC C160404 **62,785**): 3V3, TX, RX, GND at 3.3 V levels. Alternative: 2.54 mm 1×4 (Q6).
- **SWD:** Raspberry Pi 3-pin debug connector (JST-SH SM03B-SRSS-TB), which plugs straight into a Pi Debug Probe. JLC has only **5**; DigiKey has 20,738. Either consign it or use 3 test pads.
- **Buttons:** BOOTSEL (on QSPI_SS, as on Pico) and MODE (leave bypass / fault acknowledge). HX 3x4x2 tactile, JLC C49234124, 199,224.
- **LEDs:**
  - 48 V contract (green);
  - OUTPUT ON (red), driven from the TPS48111 gate-enable state so it is *not* firmware-only;
  - status/fault (yellow).
- **ESD:** TPD2E2U06 on HOST D+/D- (JLC C1972959 5,926, DK 74,309). The TPD4S480s cover CC/SBU on POWER IN and BOARD.

### 4.11 Regen clamp: hardware brake chopper + XT30 brake-resistor port

**Why it is needed.**
- v2's ideal diode (Q3 / LM5050) blocks regen from reaching the supply, as requirement 2 asks.
- In v1, regen could at least pump into the supply's output capacitors. Now every joule of deceleration lands on the motor-side bus: the motor board's DC link plus the splice's VBUS_BOARD node.
- That DC link is about 40 µF nominal of 100 V MLCC. At 48 V bias it is much less.
- From 48 V, absorbing E joules raises the bus to √(48² + 2E/C). With C = 20 µF effective *(assumed)*, 2 mJ already reaches about 50 V and about 11 mJ reaches 58.5 V, the cold breakdown of the motor board's IQE022N06LM5CGSC.
- A 240 W-class deceleration is joules, not millijoules. Without a dump path, the bus walks into the motor board's TVS5200 (54 V min breakdown, about 60 V clamp, 30 A only for 8/20 µs), which is not a continuous absorber.

**Where it sits.** On **VBUS_BOARD**, the node feeding the BOARD port, downstream of the hot-swap and ideal diode, so it sees the motor bus through the C-to-C cable.
- Brake current never flows through the 5 mΩ input shunt, so the INA237 does not see it directly (see telemetry below).
- If VBUS_PWR ever exceeds the chopper threshold (a faulty source above 53 V), the chopper would load the supply through Q3. Firmware and the TPS26750 OVP catch this; see the fault rules.

**Topology:** low-side switch with an off-board resistor.

```
VBUS_BOARD ──F1 (5 A slow-blow)──┬── J6 XT30 "+" ──────┐
                                 │                      R_brake (off-board, ~10 Ω, wirewound OK)
                     D6 (K) ─────┘                      │
                     D6 (A) ─────┬── J6 XT30 "−" ──────┘   (BRAKE_DRN)
                                 └── Q4 drain;  Q4 source ── GND (Kelvin to the bus GND return)
```

#### Control (no firmware in the loop)

- **Gate rail, +12V_BRK:** a TPS7A4001 (100 V-input LDO, 50 mA) powered from VBUS_BOARD itself.
  - The chopper is therefore **self-powered and armed whenever VBUS_BOARD is above about 14 V**. That covers output on, output off with a back-driven motor pumping the bus through its FET body diodes, and even a fully unpowered splice (no laptop, no PD).
  - At 5 V (laptop-only flashing) the rail is under the UCC27517 UVLO (about 4.2 V), so the gate is held low.
  - Load is about 1 mA (comparators, reference, gate charge 16 nC × about 15 kHz), so 36 mW in the LDO at 48 V.
- **Sense:** VBUS_BOARD goes through a 0.1 % divider and an RC filter (τ about 3 µs, to reject cable ringing) into a **TLV1805** (3.3-40 V, push-pull, 250 ns). The reference is a **TLV431B** (1.24 V, ±0.5 %). Hysteresis comes from output-to-input positive feedback.
- **Driver:** a **UCC27517** (4 A/4 A, SOT-23-5).
  - IN+ is the comparator output, OR'ed with the time-limited MCU test pulse.
  - **IN− is the inhibit from the duty limiter.**
  - It drives Q4 with Rg about 4.7 Ω for edges around 20 ns.
- **Thresholds: ON 53.0 V, OFF 51.5 V** (1.5 V hysteresis, about ±1 % total tolerance).
  - **Floor:** the 48 V EPR contract tolerance is ±5 %, so 50.4 V maximum. The OFF threshold minimum (about 51.0 V) stays above that, so a healthy supply never makes the chopper load it.
  - **Ceiling:** the ON threshold maximum (about 53.5 V) stays below the TVS5200 minimum breakdown (54 V at 1 mA). The TVS on both boards then only sees fast transients the chopper cannot follow.
  - **Worst-case motor-bus peak:** about 53.5 V + filter and driver delay overshoot (5 A into about 20 µF over about 3.5 µs ≈ 0.9 V) + cable drop (about 0.1 Ω × 5 A ≈ 0.5 V) ≈ **55 V**. That is 3.5 V under the 58.5 V cold FET breakdown.
  - The owner's suggested "start about 53-54 V, release about 52 V" is met. I chose the low end so the TVS5200 (54 V min) never shares steady-state duty.
- **Switching frequency:** hysteretic, so it self-sets. Example: 5.3 A brake current against 2 A regen into about 50 µF total gives about 25 µs on and 37 µs off, about 15 kHz *(estimate)*.
- **Cable LC:** the chopper is at the splice end and most of the bus capacitance is at the motor end, with the cable inductance (about 0.5-1 µH per metre *(unverified)*) between them. Mitigations:
  - local VBUS_BOARD ceramics (2 × 2.2 µF 100 V);
  - a footprint for a damped bulk capacitor (22-47 µF, 100 V aluminium electrolytic or polymer; height to be checked in phase 2);
  - the sense RC;
  - keeping the splice-to-motor cable short.

  Simulate in phase 2.

#### Brake resistor sizing (off-board)

- To absorb P<sub>regen</sub> at the **lowest** ON threshold (52.5 V) with 15-20 % margin: R ≤ 52.5² / (1.2 × 240 W) ≈ **9.6 Ω**.
- **Recommend 10 Ω** (276 W at 52.5 V, peak 5.3 A) or **8.2 Ω** for more margin (336 W, 6.5 A). **Do not go below about 6.8 Ω** (7.8 A peak, which stresses F1, Q4 and the cable).
- **Power rating** is set by **energy and duty**, not by the peak:
  - one 240 W deceleration of 0.5 s is 120 J;
  - a short-burst bench resistor can be a 10 Ω 50 W aluminium-housed wirewound (e.g. Arcol HS50 class *(unverified part)*) bolted to a plate;
  - continuous regen (e.g. lowering a load) needs a resistor rated for the full 240-300 W.

  The duty limiter below should be set to match whatever resistor the owner fits.
- **Wiring:** 16-18 AWG silicone, the standard XT30 lead.
- **Inductive (wirewound) resistors are fine.** D6 (PMEG10030ELP, 100 V 3 A, SOD-128) freewheels the resistor's inductance at turn-off.
  - With L about 5 µH and R = 10 Ω, τ = 0.5 µs, so the average diode current is about 40 mA and the dissipation is tens of mW.
  - Q4 sees about bus + 0.8 V at turn-off.

#### Q4 and parts dissipation at full brake current (5.3 A, 10 Ω)

- **Q4 = CSD19537Q3** (100 V, 12.1 mΩ at 25 °C, about 20 mΩ hot), the same part as Q1/Q3.
  - Conduction loss: 5.3² × 0.02 = **0.56 W at 100 % duty**.
  - Switching loss: about 0.5 × 53 V × 5.3 A × 40 ns × 15 kHz ≈ **0.1 W**.
  - That is below 0.7 W, in the same thermal class as Q1/Q3, with a copper pour on L1/L3.
- F1 dissipates about 0.4 W at 5 A (13.6 mΩ).
- D6 is negligible.

#### Stuck-chopper and resistor protection (layered)

1. **Hardware duty/energy limiter.** An RC integrator (τ ≈ 2 s) on the gate-drive signal feeds a second TLV1805 set to trip at 50 % average duty. That is about 140 W into 10 Ω, or 1.4 s of continuous 100 % on-time, or about 1.8 s of a full 240 W brake.
   - Once tripped, it **latches** (positive feedback) and does three things:
     - pulls UCC27517 IN− (chopper inhibited);
     - pulls TPS48111 INP low through a 2N7002, so the 48 V output turns off and the source stops feeding the bus;
     - asserts BRK_FAULT to the MCU.
   - It is reset only by an AC-coupled MCU edge (BRK_RST; a stuck pin cannot hold it reset) or by the 12 V rail collapsing.
   - τ and the threshold are two resistors, set from the owner's resistor energy rating (Q13).
2. **Drain sense** (BRAKE_DRN through a divider to a GPIO, plus a 100 kΩ pull-up from "+"). This detects two failures:
   - gate off but drain low → **Q4 shorted**;
   - gate on but drain high → **resistor missing or F1 open**.

   The MCU then turns the output off and refuses `output on`.
3. **F1 = 0452005.MRL** (Littelfuse Nano2 452, 5 A slow-blow, 2410, 125 V). This is the last resort for a shorted Q4 while a source is still feeding the bus.
   - It is sized to pass legitimate bursts (≤ 5.3 A, duty-limited to about 2 s).
   - It will **not** open quickly at 5.3 A, so layers 1-2 are the real protection.
   - Coordinate the fuse I²t against the duty limiter in phase 2.
4. **Firmware:** if BRK_ACTIVE is set while the INA237 shows forward supply current of about V/R, VIN itself is above the threshold (a faulty source). Firmware turns the output off and hard-resets the PD contract.

**What happens after a duty fault:** the output is cut, so the motor board loses supply and stops commanding regen. Any remaining back-driven energy goes into the motor board's TVS5200. That is a last-ditch path, acceptable for a fault state.

#### MCU interface (telemetry only, plus a time-limited self-test)

| Signal | Direction | Purpose |
|---|---|---|
| BRK_ACTIVE | in (divider from the 12 V domain) | PIO/PWM-input measures duty and count. Firmware estimates brake energy as ∫ V<sub>BUS</sub>²/R · duty. |
| BRK_FAULT | in | Duty-limiter latch state. |
| BRK_DRN | in | Drain sense (see above). |
| BRK_TEST | out, **AC-coupled one-shot ≤ 2 ms** | Self-test. With the output on at 48 V, pulse Q4 on. The INA237 sees about 4.8 A from the supply and VBUS_BOARD dips, which confirms Q4, F1 and the resistor value (R = V/ΔI). A stuck-high pin cannot hold Q4 on. |
| BRK_RST | out, AC-coupled edge | Clears the duty-limiter latch. |

**There is no persistent MCU disable.** The chopper cannot be disarmed by firmware; only the hardware duty limiter can inhibit it. (The owner's "MCU disable only for a self-test" is met by the pulse-limited BRK_TEST; a test of the duty limiter itself is done by sustained BRK_TEST pulses at high duty.)

**GPIO budget:** this adds 5 pins. RP2354A had 4 spare; driving the OUTPUT ON LED from hardware frees one more, leaving **0 spare**. Moving to **RP2354B** (QFN-80, JLC 3,249) is now the likely outcome in phase 2.

#### Attachment point: Amass XT30, right-angle female (owner decision)

- **Part: XT30PW-F** (right-angle PCB, female). JLC **C2913282** (XT30PW-F20.G.Y, **17,681**, $0.34); alternative C30170176 (XT30PW-F30.G.Y, 6,755). Not at DigiKey or Mouser.
  - **Rated 15 A continuous, 30 A peak, 500 V DC** (JLC listing and distributor pages *(Amass datasheet not read)*).
  - The chopper's peak is 5.3 A (10 Ω) to 6.5 A (8.2 Ω), and its RMS is ≤ 5 A, so the margin is more than 2×.
- **Why right-angle (PW) and not vertical (UPB-F, C108769, 42,850):**
  - the cable exits the board edge like the three USB-C ports;
  - it keeps the board low for an enclosure;
  - it does not load the board vertically when the lead is pulled.

  The vertical UPB uses less edge length but stands about 10 mm or more tall *(dimensions unverified)*. Owner can choose (Q12).
- **Why female on the board:** RC convention puts the **female (shrouded contacts) on the energised source side**, so live metal cannot be touched or shorted. The splice end of the brake lead is energised (pin "+" sits at bus voltage whenever VBUS_BOARD is up). The resistor lead therefore carries the male XT30 (XT30U-M, JLC C99101).
- **Polarity:** the resistor is non-polar but the XT30 is keyed.
  - **Pin "+" = VBUS_BOARD (through F1).**
  - **Pin "−" = BRAKE_DRN (Q4 drain), NOT ground.**

  A standard red/black XT30 lead then maps red to bus+. Silkscreen "BRAKE R ONLY / − ≠ GND". Which housing side is "+" is to be checked against the Amass drawing *(unverified)*.
- **Mis-plug hazard (new):** XT30 is a common battery connector.
  - A battery plugged into J6 feeds VBUS_BOARD through Q4's body diode, bypassing the hot-swap path but not the ideal diode toward the supply.
  - When the chopper fires, it shorts the battery through Q4, and F1 opens.
  - The laptop is still protected (D1 and the 100 V Schottkys).
  - This is non-destructive for the splice, assuming F1 opens before Q4 is damaged; to be checked in phase 2. Label it, and see Q14.

#### Size impact

Added parts:
- Q4 3.3 × 3.3;
- D6 SOD-128;
- F1 2410;
- TPS7A4001 MSOP-8;
- UCC27517 SOT-23-5;
- 2 × TLV1805 SOT-23-6;
- TLV431B, 2N7002;
- about 20 passives;
- optional bulk capacitor.

That is about 12 × 10 mm, plus the XT30PW-F at the board edge (about 10 × 16 mm *(unverified)*). The new board estimate is about **55 × 34 mm, 4 layers** (§8).

**Datasheets:**
- TLV1805: https://www.ti.com/lit/ds/symlink/tlv1805.pdf
- UCC27517: https://www.ti.com/lit/ds/symlink/ucc27517.pdf
- TPS7A4001: https://www.ti.com/lit/ds/symlink/tps7a4001.pdf
- TLV431: https://www.ti.com/lit/ds/symlink/tlv431.pdf
- TVS5200 (54 V V<sub>BR</sub> min, 60 V clamp max): https://www.ti.com/lit/ds/symlink/tvs5200.pdf
- XT30PW-F distributor page: https://www.tme.eu/en/details/xt30pw-f/dc-power-connectors/amass/

---

## 5. Part table (live stock, 2026-10-15)

| Function | MPN | Package | JLC (C#, stock, $@1) | DigiKey / Mouser stock |
|---|---|---|---|---|
| PD 3.1 EPR controller | TPS26750SRSMR | VQFN-32 4×4 | C42166327, **148**, $2.99 | 6,184 / 820 |
| 48 V port protector (×2) | TPD4S480RUKR | WQFN-20 3×3 | C43131250, 2,866, $1.64 | 4,524 / 8,330 |
| *Alt PD sink* | HUSB238A-BB001-QN16R | QFN-16 3×3 | C24833806, 3,134, $0.64 | – / – |
| Smart high-side driver (hot-swap) | TPS48111LQDGXRQ1 | VSSOP-19 | C17558994, 6,637, $2.96 | 7,019 / 9,982 |
| Ideal-diode controller | LM5050MKX-1/NOPB | TSOT-23-6 | C473393, 20,026, $0.96 | 0 / 0 (MK-1: 1,456 / 77) |
| Main / ORing FET (×2) | CSD19537Q3 | VSON 3.3×3.3 | C478469, 2,954, $0.84 | 65,671 / 0 |
| Pre-charge FET | AP5N10S (or BSS123) | SOT-23 | C2849571, 90,171, $0.05 | – |
| Shunt 5 mΩ 1 % 3 W | RLP25FEGMR005 | 2512 | C393074, 218,901, $0.07 | – |
| Power monitor | INA237AIDGSR | VSSOP-10 | C2864837, 3,841, $1.94 | 13,869 / 12,517 |
| Surge clamp (POWER IN) | TVS5200VEBR | DFN1616-6 | not stocked; via JLC Global Sourcing (as the motor board) | 2,182 / 0 |
| *Alt clamp* | SMAJ51A-13-F | SMA | C134994, 4,660, $0.18 | 10,449 / 11,795 |
| MCU | RP2354A | QFN-60 7×7 | C41378174, 11,375, $1.28 | not listed |
| Crystal 12 MHz | ABM8-272-T3 | 3225 | C20625731, 6,233, $0.62 | 27,653 / 10,381 |
| Core-SMPS inductor 3.3 µH | AFE201610S3R3MBT | 2016 | C22459316, 3,755, $0.04 | – |
| USB 2.0 mux (×2) | TS3USB221ERSER | UQFN-10 1.5×2 | C129313, 6,910, $0.37 | 20,761 / 5,850 |
| USB ESD (HOST) | TPD2E2U06DRLR | SOT-553 | C1972959, 5,926, $0.32 | 74,309 / 40,795 |
| 5 V board switch | TPS2553DBVR | SOT-23-6 | C55266, 54,201, $0.54 | 5,759 / 0 |
| 100 V Schottky (D1, D4, D5) | PMEG10010ELRX | SOD-123W | C179426, 22,791, $0.34 | 71,929 / 167,799 |
| 3.3 V buck, 4.2-80 V | LMR38020FDDAR | SO-PowerPAD-8 | C5149193, 20,456, $1.04 | 0 / 50 |
| USB-C receptacle (×3) | USB4110-GF-A | SMD | C5143397, 4,777, $1.48 | 132,728 / 236,256 |
| UART header | SM04B-SRSS-TB(LF)(SN) | JST-SH 4p | C160404, 62,785, $0.21 | 117,921 (SM04B-SRSS-TB) |
| SWD header | SM03B-SRSS-TB(LF)(SN) | JST-SH 3p | C160403, **5** | 20,738 |
| Buttons (×2) | HX 3x4x2-2P-1.6N | SMD 3×4 | C49234124, 199,224 | – |
| **Regen clamp (§4.11)** | | | | |
| Brake-resistor port | XT30PW-F20.G.Y (Amass, right-angle female) | THT, right angle | C2913282, 17,681, $0.34 (alt C30170176, 6,755) | – / – |
| *Alt vertical port* | XT30UPB-F30.G.Y | THT, vertical | C108769, 42,850, $0.23 | – / – |
| Mating lead plug (on resistor) | XT30U-M | cable | C99101, 50,097, $0.23 | – / – |
| Brake FET Q4 | CSD19537Q3 | VSON 3.3×3.3 | C478469, 2,954, $0.84 (3 per board total) | 65,671 / 0 |
| Flyback diode D6 | PMEG10030ELPX (100 V 3 A) | SOD-128 | C5260346, 44,594, $0.23 | 111,508 / 155,867 |
| Brake fuse F1 | 0452005.MRL (Nano2 5 A slow, 125 V) | 2410 | C66503, 17,147, $0.30 | 34,638 / 87,471 |
| Comparator (×2: threshold, duty limiter) | TLV1805DBVR | SOT-23-6 | C702104, 5,498, $0.77 | 8,176 / 19,240 |
| Gate driver | UCC27517DBVR | SOT-23-5 | C99395, 42,909, $0.32 | 1,276 / 29,678 |
| Reference 1.24 V ±0.5 % | TLV431BIDBZR | SOT-23-3 | C398375, 14,822, $0.48 | 18,806 / 6,499 |
| 12 V gate-rail LDO (100 V in) | TPS7A4001DGNR | MSOP-8-EP | C55006, 4,376, $2.20 (also C5144144, 2,772, $1.11) | 0 / 0 |
| Fault-to-INP pull-down | 2N7002 | SOT-23 | C8545, 2,595,346 (basic) | – |

Not yet selected: passives, LEDs, the buck inductor and the bulk input capacitance (phase 2).

The regen clamp adds about $6, the XT30 included. Rough BOM about $30-35 at qty 1. The connectors, TPS26750, TPS48111, 2 × TPD4S480 and INA237 dominate.

---

## 6. Power and safety state machine

Hardware enforces the "never" items. The MCU enforces policy. The PC commands transitions.

| State | Entered when | VBUS_BOARD | 5 V switch (TPS2553) | 48 V path (Q1/Q2/Q3) | PD (TPS26750) | MCU | Who leaves the state | Brake chopper (§4.11) |
|---|---|---|---|---|---|---|---|---|
| **S0 No power** | nothing attached | 0 V | off (unpowered) | off (Q1 off, Q3 body diode blocks) | unpowered; TPD4S480 dead-battery Rd present | off | hardware: a source appears | armed if the motor side holds VBUS_BOARD > about 14 V (self-powered); otherwise unpowered |
| **S1 USB only** | HOST VBUS, no POWER IN | off by default; 5 V on command | **off**; PC may turn on after the BOARD CC check | off (no VIN) | idle | on (from laptop 5 V via D4) | PC: `board5v on/off`, `bypass` | disarmed: at 5 V the 12 V rail is under the UVLO, so the gate is held low |
| **S2 PD attached, 5 V** | EPR source plugged, vSafe5V | as S1 (5 V only from laptop, if commanded) | as S1 | off. Hardware UVLO (about 40 V) holds the TPS48111 off | **SafeMode: Rd only, no PD traffic, no sink path** | on (from either source) | PC: `pd negotiate` → MCU loads the config | as S1, or armed by motor-side energy alone |
| **S3 PD negotiating** | config loaded | as S2 | as S2 | off | negotiates SPR, enters EPR, requests 48 V / 5 A | waits for the IRQ, checks the contract (48 V EPR, ≥ 5 A, or a lower agreed limit) | TPS26750: contract or failure. Failure → S2 + report | as S2 |
| **S4 48 V ready, output off** | explicit EPR 48 V contract, VIN about 48 V | **off (cold)** | **forced off** by the MCU before leaving S3 (D1 also blocks in hardware) | off: INP = 0, INP_G = 0, LM5050 OFF = high. EN/UVLO is released only now | EPR keep-alive autonomous | monitors VIN, contract, CC | PC: `output on`, gated by the checks below | armed whenever the motor side is above about 14 V (e.g. back-driven motor); idle otherwise |
| **S5 Pre-charge** | `output on` and the checks pass | rising through Rpre | off | Q2 on, Q1 off, Q3 enabled | contract held | watches VBUS_BOARD (INA237); timeout about 50 ms | MCU: V<sub>OUT</sub> ≥ V<sub>IN</sub> - 1 V → S6; timeout → S7 | armed (VBUS_BOARD rising); ON at 53.0 V, not reached |
| **S6 Output on** | pre-charge done | about 48 V, up to 5 A | off | Q1 on, Q2 off, Q3 ideal diode | contract held | logs V, I, P, temperature; enforces I ≤ contract; heartbeat to PC | PC `output off` → S4. Any fault → S7 | **armed**: dumps regen above 53.0 V. The MCU logs duty and energy; BRK_TEST self-test allowed here only |
| **S7 Fault (latched)** | TPS48111 FLT_I (OCP/SCP latch), INA237 ALERT (over/under-current, OV), LM5050 reverse event (seen as negative current), PD Hard Reset / detach / VIN < UVLO, BOARD CC detach, pre-charge timeout, TPS2553 FAULT, **brake duty-limiter latch (BRK_FAULT, also cuts INP in hardware)**, brake drain-sense mismatch (Q4 short / resistor open), BRK_ACTIVE with forward supply current (source above 53 V) | off (hardware cut first, then the MCU confirms) | off | off: hardware cut first, then the MCU drives INP/INP_G low and OFF high | may renegotiate or drop to 5 V | reports the cause to the PC and the LED | PC `fault clear` → S4 (if the contract is still valid) or S2 | still armed, unless the fault *is* the duty-limiter latch (then inhibited until BRK_RST) |

**Checks before `output on`, all in firmware:**
1. The contract is EPR 48 V and VIN is within 44-52 V.
2. BOARD CC shows Rd and not Rp.
3. The downstream device enumerated on the PIO host as an expected motor-board VID/PID, or the PC sends an explicit override.
4. The TPS2553 is off.
5. No latched faults.
6. The brake chopper is healthy: BRK_FAULT clear, and drain sense shows "+" present with Q4 off (resistor connected, F1 intact). The first `output on` after power-up also runs a BRK_TEST pulse in S6 and checks R ≈ V/ΔI. Running without a brake resistor needs an explicit PC override (Q15).

**What hardware guarantees whatever firmware does:**
- The output stays off below about 40 V VIN (TPS48111 UVLO).
- No reverse current through the 48 V path (LM5050 / Q3 body diode).
- Over-current and short-circuit latch-off (TPS48111).
- Fast INA237 ALERT cut (ALERT is wired onto INP).
- 48 V never reaches HOST VBUS: D1 and D4 are 100 V blocking, and no other path exists.
- LM5050 off by default (pull-up).
- **Regen clamp:** VBUS_BOARD is chopped into the brake resistor above 53.0 V (released at 51.5 V) by a self-powered comparator with no firmware involvement. A hardware duty limiter latches it off, and cuts the 48 V output, before the resistor overheats.

**Mis-plug cases:**

| Mis-plug | What happens |
|---|---|
| Laptop in **POWER IN** | The laptop sees Rd and supplies 5 V. The TPS26750 negotiates (if commanded), but a laptop offers no EPR 48 V, so S4 is never reached. The UVLO keeps the output off. Nothing flows back to the laptop: Q1 is off and Q3 blocks. **Safe.** |
| Laptop in **BOARD** | BOARD VBUS is cold. If the laptop acts as a source, it sees our Rp and stays a source too: no Rd, so the MCU refuses `board5v` and `output on`. If it acts as a sink (DRP), it presents Rd, and 5 V via `board5v` is harmless. 48 V is additionally gated on the downstream USB identity (check 3), which a laptop cannot pass. **Safe**, as long as check 3 is not overridden. |
| PD/EPR source in **HOST** | It sees Rd, gives vSafe5V only, and never 48 V because HOST has no PD. **Safe.** |
| PD/EPR source in **BOARD** | It sees our Rp, so both ends are sources and it outputs nothing. **Safe.** |
| **Non-PD, always-on 48 V supply** (v1-style brick) in **HOST** | It would exceed the TPS2553's 7 V abs and destroy it. D4, the buck and the MCU survive (80 V parts). An OVP front end (LM74502 + 2 FETs, 65 V; JLC 7,538) would make this non-destructive. **Owner decision, Q9.** |
| **Battery (or any source) in the XT30 brake port** | It feeds VBUS_BOARD through Q4's body diode, bypassing the hot-swap; the ideal diode still protects the supply. The laptop is protected by D1/D4. If the battery is above 53 V, or when BRK_TEST fires, Q4 shorts it and F1 opens. Non-destructive for the splice if F1 clears before Q4's limits *(phase-2 check)*. Mitigated by the female-on-board convention and the "BRAKE R ONLY" silkscreen; see Q14. |
| Non-PD 48 V in **POWER IN** | No contract, so the MCU never loads EPR. VIN about 48 V would pass the UVLO, though, so firmware check 1 (an EPR contract is required) is what stops the output. Survivable: the TPD4S480/TPS26750 are rated for 48 V on VBUS when VPWR is up. |

---

## 7. Firmware responsibilities (splice RP2354)

1. **USB device** (native): composite CDC-ACM (console/commands) + vendor interface (binary protocol for tools) + the Pico reset interface, so `picotool` can reboot the splice into BOOTSEL.
2. **USB host** (Pico-PIO-USB on core 1, clk_sys 120, 144 or 240 MHz):
   - enumerate the motor board;
   - check its identity (gate for 48 V);
   - later, proxy its CDC and bridge picoboot (flashing approach (a)).
3. **PD:**
   - at the PC's command, load the TPS26750 config bundle (stored in RP2354 flash) over I2C;
   - service the IRQs;
   - read the source PDOs, active contract and EPR status;
   - expose them to the PC; request Hard Reset or renegotiation on command.
4. **Power state machine** (§6):
   - sequence pre-charge;
   - mutual exclusion of 5 V and 48 V;
   - latch faults and report them;
   - drive the LEDs.
5. **Telemetry:** INA237 configuration (ALERT limits: I > contract or 5.5 A; I < -0.2 A; V<sub>BUS</sub> > **56 V**, which is above the chopper's worst-case peak of about 55 V, so a working chopper never trips it and the alert means the clamp has failed), plus V/I/P/energy/temperature streaming to the PC.
6. **Mux control:** bypass with timeout, button exit and HOST-detach exit.
7. **DISCO_BUS:** be the head of the chain on BOARD SBU1/SBU2 (protocol to be defined by the owner).
8. **UART:** console mirror and/or a command channel when no PC is connected (see Q1).
9. **Host CC monitoring:** the laptop's current advertisement, to limit `board5v`.
10. **Regen clamp supervision.** The clamp itself needs no firmware. Firmware only:
    - measures BRK_ACTIVE duty and count (PIO), and integrates brake energy ≈ Σ V<sub>BUS</sub>² / R · t<sub>on</sub>;
    - streams it to the PC, and warns before the hardware duty limiter would trip;
    - runs the BRK_TEST self-test (≤ 2 ms hardware-limited pulse) at the first `output on`, and measures R = V/ΔI with the INA237;
    - checks drain sense for a shorted Q4 or a missing resistor or open F1;
    - turns the output off and hard-resets PD when BRK_ACTIVE coincides with forward supply current (source above 53 V);
    - reports BRK_FAULT and clears it with an AC-coupled BRK_RST edge only on PC command.

    It has no way to disarm the chopper.

---

## 8. Board size and layers (estimate)

**Major footprints:**
- 3 × USB-C (about 9 × 7.5 mm each);
- RP2354A 7 × 7 plus decoupling;
- TPS26750 4 × 4;
- 2 × TPD4S480 3 × 3;
- TPS48111 5 × 5 (with leads);
- 3 FETs (3.3 × 3.3, 2 × 2 SOT-23);
- 2512 shunt;
- INA237 3 × 5;
- LMR38020 5 × 6 plus a 4 × 4 inductor;
- 2 muxes, TPS2553, 3 Schottkys, TVS, crystal, 2 JST-SH, 2 buttons;
- **regen clamp:** Q4, D6, F1 (2410), TPS7A4001, UCC27517, 2 × TLV1805, TLV431B, 2N7002, about 20 passives (about 12 × 10 mm), plus the **XT30PW-F** on a board edge (about 10 × 16 mm *(unverified)*) and an optional damped bulk capacitor;
- if the GPIO count forces RP2354B: 10 × 10 instead of 7 × 7.

**Estimate: about 55 × 34 mm, 4 layers, 1.6 mm, 1 oz outer** (was 45 × 32 mm before the regen clamp). The XT30 goes on the edge opposite or beside BOARD, so the brake current loop (VBUS_BOARD → F1 → J6 → resistor → J6 → Q4 → GND) stays short and on the L1/L3 pours.
- L1: signals and 5 A pours.
- L2: solid GND.
- L3: 48 V / VBUS_BOARD pours and 3V3.
- L4: signals and GND.

**Why 4 layers:** the 0.4 mm-pitch QFN-60 fan-out, two USB pairs plus the bypass pair, 5 A copper, and a solid reference plane under USB.

The 2-layer v1 (28 × 24 mm) cannot hold this. A 2-layer v2 might fit at about 50 × 40 mm, with worse USB return paths. Same 5 A copper rules as v1 (≥ 2.8 mm at 10 °C rise on outer 1 oz).

**Heat at 5 A** (about 1.2 W total, spread out):
- shunt 0.13 W;
- Q1 + Q3 0.6-1.0 W;
- connectors;
- during braking, Q4 up to about 0.7 W and F1 about 0.4 W (intermittent, duty-limited). The resistor's own heat is off-board.

---

## 9. Risks

1. **TPS26750 JLC stock is 148.** Consign from DigiKey (6,184), or switch to the HUSB238A, which carries the undocumented-register risk and an unspecified 48 V VBUS clamp.
2. **TPS26750 config workflow.** It needs TI's Application Customization Tool and Host Interface TRM (patch-bundle load over I2Ct). Firmware effort is moderate and documented, but not yet read in detail.
3. **EPR ecosystem.** The supply must offer a 48 V EPR PDO, and the cable must be a 240 W EPR e-marked cable. Otherwise the contract stays at SPR (≤ 20 V) or 28/36 V EPR, and the UVLO (about 40 V) keeps the output off by design.
4. **Regen.** The ideal diode stops regen from reaching the supply, so it must be dumped in the splice's brake chopper (§4.11). The motor board's TVS5200 is fitted since D73 (c6c9ed5) and is the last-ditch transient clamp.
   - **Remaining risks:**
     - margin: about 55 V worst-case peak vs 58.5 V FET breakdown;
     - LC ringing between the splice-side chopper and the motor-side capacitors over the cable;
     - running with no resistor plugged in (drain sense plus the `output on` check catch it);
     - a resistor sized too small for the owner's regen energy (the duty limiter latches off and cuts the output).
   - Motor firmware should still limit regen current where it can.
5. **Clamp vs ratings.** The SMAJ51A (82 V) exceeds the TPD4S480 (63 V) and the motor FETs (60 V). The TVS5200 fixes this; it is not in JLC's own stock but comes through JLC Global Sourcing (as on the motor board).
6. **Brake chopper details to close in phase 2:**
   - sense-filter vs overshoot trade-off;
   - fuse I²t vs the duty limiter;
   - drain-sense thresholds;
   - XT30PW-F footprint, dimensions and pin polarity against the Amass drawing;
   - a damped bulk-capacitor option for the cable LC.

   **Closed (phase 2, 2026-10-18; as built, see DESIGN.md):**
   - **Threshold network.** The reference is now an LM4040A-2.5 (0.1 %, JLC 24,420) instead of the TLV431B: a higher reference cuts the effect of the comparator offset and its internal 14 mV hysteresis by 2×. Divider 180 k + 301 k (0.1 %, 25 ppm, 0603) over 24.0 k (0.1 %), hysteresis 4.87 MΩ from the comparator output (0/12.09 V). Nominal ON 53.00 V / OFF 51.51 V. Spread: 52.75–53.25 V / 51.20–51.79 V at 25 °C; 52.40–53.61 V / 50.85–52.14 V over 0–70 °C (reference 0.55 %, V<sub>OS</sub> 6.5 mV, internal hysteresis 7–21 mV, rail 11.76–12.44 V). OFF stays above the 50.4 V contract maximum; ON stays below the TVS5200's 54 V. Divider load 104 µA (5.5 mW).
   - **Sense filter vs overshoot.** Thevenin resistance at the comparator input is 22.75 kΩ; with 150 pF C0G, τ = 3.4 µs (corner 47 kHz, rejects MHz cable ringing). Filter lag on a ramp is τ·dV/dt: 5 A net regen into 20 µF effective is 0.25 V/µs, so lag ≈ 0.85 V; comparator + driver + FET edge add ≈ 0.3 µs ≈ 0.08 V. Worst-case motor-bus peak ≈ 53.61 + 0.85 + 0.08 + 0.5 (cable 0.1 Ω × 5 A) ≈ **55.0 V**, 3.5 V under the 58.5 V cold breakdown of the motor-board FETs. The TVS5200 may conduct briefly during that lag; it is rated for it (30 A 8/20 µs).
   - **Fuse I²t vs the duty limiter.** F1 is now a **7 A** Nano2 452 (0452007.MRL, melting I²t 123.8 A²s; Global Sourcing, JLC stock 0) instead of 5 A: at a sustained 50 % duty into 10 Ω the RMS is 3.75 A, exactly the 75 % derating limit of a 5 A part and over it for an 8.2 Ω resistor. The limiter (1 MΩ, 2.2 µF ≈ 1.9 µF at bias, τ ≈ 1.9–2.2 s, trips at 50 % of the 12 V rail) trips after 1.3–1.5 s at 100 % duty, 2.1–2.4 s at 75 %, 3.4–3.9 s at 60 %. The worst legitimate burst (5.3 A for 1.5 s) is 42 A²s and 0.76 × rating: the fuse does not age. A hard short through the port (battery mis-plug) is tens of amps: the fuse opens in ≈ 20–100 ms (Littelfuse curve), with Q4 fully enhanced at ≈ 1–2 V (inside its 10 ms SOA; the 20–100 ms part is *unverified*, the CSD19537Q3 has no 100 ms SOA curve).
   - **Drain-sense thresholds.** BRK_DRN = V<sub>drain</sub> × 10/190 (180 k 0603 / 10 k): 2.79 V at 53 V, 2.53 V at 48 V, 2.11 V at 40 V, 3.16 V at the 60 V clamp (below the 3.6 V GPIO abs max). Q4 on reads ≈ 0 V; resistor missing or F1 open reads 0 V (no pull-up from "+", which the proposal had; it would have hidden a missing resistor). Checked by firmware only when the bus is ≥ 40 V, i.e. at the end of pre-charge, before the main FET closes: gate off + drain low = resistor/F1 open or Q4 shorted → refuse `output on`.
   - **XT30PW-F:** footprint matches the Amass drawing (see §10 Q12); polarity is not marked on the drawing (*unverified*).
   - **Bulk capacitor:** *not fitted* (deviation, see DESIGN.md). A 22 µF 100 V electrolytic (6.3 × 7.7 mm) did not fit near the chopper/J3 without growing the board again; VBUS_BOARD has 2 × 2.2 µF 100 V at J3 plus the motor board's DC link. The cable-LC damping question stays open for a bench test.
7. **XT30 is a common battery connector.** A battery mis-plugged into the brake port back-feeds VBUS_BOARD through Q4's body diode, and F1 opens when Q4 fires.
8. **Pre-charge resistor and FET pulse ratings, and the pre-charge-into-short timeout.** To be sized in phase 2.

   **Closed (phase 2, 2026-10-18):** R<sub>pre</sub> = one 100 Ω 2 W anti-surge 2512 (UNI-ROYAL AS122WJ0101T4E, JLC 7,489). Load 45–65 µF (motor board ≈ 20 µF effective + 22 µF bulk + 2 × 2.2 µF + 1 µF): τ = 4.5–6.5 ms, peak 0.50 A / 25 W at 50.4 V, energy in R<sub>pre</sub> ½CV² = 57–83 mJ, within 0.3 V of VIN after 23–33 ms. Firmware: abort if VBUS_BOARD < 40 % of VIN at 10 ms (a healthy load is at ≥ 78 %) or not within 0.3 V by 50 ms; a hard short then costs 25 W × 10 ms = 0.25 J in R<sub>pre</sub> (anti-surge 2512 single-pulse rating at 10 ms: *unverified*, typical ≥ 1 J). Q2 = DMN10H220L-7 (100 V, 0.22 Ω, I<sub>DM</sub> 8 A; the BSS123 proposed earlier is outside its SOA at 0.5 A): 0.06 W while conducting, ≈ 6 W for ≈ 20 µs while switching, inside its 100 µs SOA. Q1 closes only when V<sub>OUT</sub> is within 0.3 V of V<sub>IN</sub>: ≤ 6 A through ≈ 50 mΩ of loop, below the ≈ 9 A short-circuit trip. TPS48111 set-points: R<sub>SET</sub> 100 Ω, OCP 39.2 kΩ → 6.07 A, SCP 2.43 kΩ → 9.0 A (7.9–10.2 A), timer 100 nF + 100 kΩ (latch-off, ≈ 1.5 ms), C<sub>BST</sub> 220 nF.
9. **Pico-PIO-USB on RP2350:** timing at the chosen clk_sys, a dedicated core, maturity of TinyUSB dual-role. Bring it up early on a Pico 2 + motor board.
10. **5 V brown-out margin.** The motor board sees about 4.4-4.6 V from a laptop (same as v1, unverified).
11. **Ground loop.** Laptop GND and supply GND are tied (as in v1). Use a floating-output EPR supply; most USB-C bricks are floating *(unverified for the chosen unit)*.
12. **Board size** grows from 28 × 24 mm 2L to about 55 × 34 mm 4L (regen clamp and XT30 included). The GPIO budget is now exhausted on RP2354A, so RP2354B (10 × 10 mm) is likely.

---

## 10. Open questions for the owner (answered: owner: defaults, 2026-10-18)

1. **Standalone operation.** Should the 48 V output ever be enabled without a PC, for example via a stored "auto-on" setting or a UART command? And if the PC disconnects while the output is on, should the output turn **off** (safe default proposed) or stay on?
   **Answer (owner: defaults, 2026-10-18):** no standalone output. The output only turns on by PC command and turns **off** when the PC disconnects (USB suspend/detach or heartbeat loss).
2. **Allowed contracts.** Output only on a 48 V EPR contract (UVLO about 40 V, proposed), or also 28/36 V EPR or 20 V SPR (lower UVLO, and the motor board must accept them)?
   **Answer (owner: defaults, 2026-10-18):** 48 V EPR contract only. TPS48111 UVLO set to 40.3 V rising / 37.9 V falling (2.00 M / 60.4 k).
3. **PD controller.** TPS26750 + TPD4S480 (recommended: documented and certified, but consign from DigiKey) or HUSB238A (cheap and at JLC, but an undocumented register map and its 48 V clamp circuit is unspecified)?
   **Answer (owner: defaults, 2026-10-18):** TPS26750 + TPD4S480. The TPS26750 is bought through JLC Global Sourcing (`Sourcing` = global; JLC has 144); the TPD4S480 is in JLC stock (2,862).
4. **Surge clamp.** TVS5200 (≤ 60 V clamp, through JLC Global Sourcing like the motor board) or SMAJ51A (JLC stock, 82 V clamp)? Recommended: TVS5200, which also keeps the clamp ordering below 60 V with the brake chopper.
   **Answer (owner: defaults, 2026-10-18):** TVS5200, through JLC Global Sourcing (`Sourcing` = global).
5. **Bypass exit.** Is a MODE button + HOST unplug + optional timeout enough?
   **Answer (owner: defaults, 2026-10-18):** yes: MODE button + HOST unplug + timeout all leave bypass.
6. **UART header.** JST-SH 4-pin (3V3/TX/RX/GND, 3.3 V logic) or 2.54 mm 1×4? Is SWD as a Raspberry Pi 3-pin JST-SH OK (consigned), or should it be bare pads?
   **Answer (owner: defaults, 2026-10-18):** UART on a JST-SH 4-pin (1 = 3V3, 2 = TX, 3 = RX, 4 = GND, 3.3 V logic, 100 Ω series). SWD on bare test pads (SWCLK, SWDIO, RUN, GND, 3V3).
7. **DISCO_BUS.** What are the electrical spec (levels, speed, open-drain?) and the splice's role (chain head? pass-through to POWER IN SBU)? This proposal routes BOARD SBU1/SBU2 through a TPD4S480 to MCU GPIOs.
   **Answer (owner: defaults, 2026-10-18):** BOARD SBU1/SBU2 go through TPD4S480 #2 and 1 kΩ to MCU GPIO8/GPIO9. The DISCO_BUS electrical spec is still unknown (new question in DESIGN.md).
8. **Mechanics.** About 55 × 34 mm, 4-layer acceptable (regen clamp and XT30 included)? Mounting holes or enclosure? Which edge should the XT30 go on?
   **Answer (owner: defaults, 2026-10-18):** about 55 × 34 mm, 4 layers, 1.6 mm, M2/M3 holes in the corners, XT30 on an edge beside or opposite BOARD. *As built the board is larger; see DESIGN.md (deviations).*
9. **Always-on 48 V bricks.** Will any non-PD 48 V supply ever be plugged in? If yes, add HOST-side OVP (LM74502 + FETs) so a mis-plug into HOST is non-destructive.
   **Answer (owner: defaults, 2026-10-18):** no non-PD bricks are expected. No HOST OVP front end; the silkscreen says **PD ONLY** at POWER IN.
10. **Motor-board identity gate.** Gate 48 V on the motor board's USB VID/PID (or a handshake over USB or DISCO_BUS)? Which VID/PID or product string should the splice expect?
   **Answer (owner: defaults, 2026-10-18):** VID/PID gating is firmware-only; no hardware.
11. **Laptop power budget.** Is drawing up to about 1 A from the laptop acceptable (MCU plus motor board), or should the splice cap it at 500 mA unless the laptop advertises 1.5 A / 3 A?
   **Answer (owner: defaults, 2026-10-18):** cap the laptop draw at 500 mA unless the laptop advertises 1.5 A / 3 A. TPS2553 R<sub>ILIM</sub> = 66.5 kΩ: 351 / 397 / 449 mA (min/typ/max), so worst case 449 mA to the motor board + about 45 mA for the splice ≤ 500 mA. Firmware keeps the 5 V switch off unless the HOST CC ADC reads the advertisement.
12. **XT30 orientation.** Right-angle XT30PW-F (proposed: cable exits the edge, low profile) or vertical XT30UPB-F (less edge, taller)? Board-side female is proposed, per the "energised side is female" convention.
   **Answer (owner: defaults, 2026-10-18):** XT30PW-F right-angle female, JLC C2913282. Footprint checked against the Amass drawing (V1.2): contacts 5.00 mm apart with Ø1.7 holes, pegs Ø1.0 11.00 mm apart and 5.00 mm in front of the contact row, 6.00 mm mating section overhanging the edge. The drawing does not mark polarity; pad 1 (square) is "+", see DESIGN.md.
13. **Brake resistor and duty limit.** Which resistor will you fit? 10 Ω is proposed (8.2 Ω for more margin; not below 6.8 Ω). What power and energy rating? The worst case to plan for: a full 240 W deceleration lasting how many seconds, and how often? That sets the duty-limiter trip point, proposed at 50 % average duty with τ ≈ 2 s (about 1.8 s of a full 240 W brake).
   **Answer (owner: defaults, 2026-10-18):** 10 Ω resistor assumed; duty limiter at 50 % average with τ ≈ 2 s (1 MΩ × 2.2 µF).
14. **Brake-port mis-plug.** Is the battery-in-XT30 hazard acceptable with silkscreen plus F1? Or should the port carry a different keyed connector or an added series blocking element (costs about 0.5 V and heat at 5 A)?
   **Answer (owner: defaults, 2026-10-18):** silkscreen "BRAKE R ONLY" plus F1 is acceptable.
15. **Running with no brake resistor.** Should `output on` be refused when drain sense shows no resistor (proposed), or allowed with a PC override for bench use with a light, non-regenerating load?
   **Answer (owner: defaults, 2026-10-18):** `output on` is refused without a resistor detected (drain sense during pre-charge); a PC override is allowed in firmware.
16. **Thresholds.** Brake ON 53.0 V / OFF 51.5 V proposed (above the 50.4 V contract maximum, below the TVS5200's 54 V). OK, or do you want them closer to the 53-54 / 52 V suggested in review?
   **Answer (owner: defaults, 2026-10-18):** brake ON 53.0 V / OFF 51.5 V.

---

## 11. Sources

- TI TPS26750 datasheet (SLVSH67): https://www.ti.com/lit/ds/symlink/tps26750.pdf
- TI TPS26750EVM user's guide: https://www.ti.com/lit/ug/slvucp8a/slvucp8a.pdf
- TI TPD4S480 datasheet (SLVSH00): https://www.ti.com/lit/ds/symlink/tpd4s480.pdf
- TI TVS5200 datasheet (SLVSIH0): https://www.ti.com/lit/ds/symlink/tvs5200.pdf
- TI TPS4811-Q1 datasheet (SLUSEE5E): https://www.ti.com/lit/ds/symlink/tps4811-q1.pdf
- TI LM5050-1: https://www.ti.com/lit/ds/symlink/lm5050-1.pdf
- TI LM5069: https://www.ti.com/lit/ds/symlink/lm5069.pdf
- TI LM74912-Q1: https://www.ti.com/lit/ds/symlink/lm74912-q1.pdf
- TI INA237: https://www.ti.com/lit/ds/symlink/ina237.pdf
- TI TS3USB221: https://www.ti.com/lit/ds/symlink/ts3usb221.pdf
- TI TPS2553: https://www.ti.com/lit/ds/symlink/tps2553.pdf
- TI LMR38010/LMR38020: https://www.ti.com/lit/ds/symlink/lmr38010.pdf, https://www.ti.com/lit/ds/symlink/lmr38020.pdf
- Hynetek HUSB238A: https://www.hynetek.com/uploadfiles/site/219/news/ebc04ecb-03e3-4e21-bf36-24dd12fb4448.pdf
- HUSB238A community register notes: https://github.com/sonocotta/esphome-husb238a
- WCH CH224A/Q (28 V EPR max): https://www.lcsc.com/datasheet/C46061833.pdf
- Diodes AP33772S (28 V EPR max): https://www.diodes.com/part/view/AP33772S
- Pico-PIO-USB: https://github.com/sekigon-gonnoc/Pico-PIO-USB
- TinyUSB RP2350 host discussion: https://github.com/hathach/tinyusb/discussions/3329
- TI TLV1805: https://www.ti.com/lit/ds/symlink/tlv1805.pdf
- TI UCC27517: https://www.ti.com/lit/ds/symlink/ucc27517.pdf
- TI TPS7A4001: https://www.ti.com/lit/ds/symlink/tps7a4001.pdf
- TI TLV431: https://www.ti.com/lit/ds/symlink/tlv431.pdf
- Amass XT30PW-F (15 A continuous / 30 A peak, 500 V DC, distributor page): https://www.tme.eu/en/details/xt30pw-f/dc-power-connectors/amass/, https://www.electrokit.com/en/xt30-power-connector-angled-2-pin-1530a-pcb-female
- RP2350 A4 / E9 fix: https://www.cnx-software.com/2025/07/29/raspberry-pi-rp2350-a4-stepping-fixes-e9-gpio-erratum-9-glitching-bugs-introduces-2mb-flash-variants/
