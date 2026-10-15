# Splice board v2: architecture proposal (phase 1)

Status: **proposal for owner approval.** No schematic or PCB has been drawn. Version 1 (`DESIGN.md`, `splice.kicad_*`) stays in place until this is approved.

Stock figures are live from `pcbstudio parts` on 2026-10-15. Anything marked *(unverified)* comes from memory, a distributor listing, or a block diagram rather than a datasheet table.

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

**What v1 has that still applies:** the three-port layout (HOST / POWER IN / BOARD) on USB4110-GF-A receptacles; separate 5.1 kΩ Rd per CC pin on HOST; a 100 V Schottky (PMEG10010ELR) as the barrier between the laptop's 5 V and the bus; an LM5050-1 ideal diode on the 48 V path; laptop and supply grounds tied (with the ground-loop caveat).

**Facts about the motor board** (`hardware/compact`, read only):
- J1 is a USB4110-GF-A. CC1 and CC2 each have a 5.1 kΩ Rd; there is no PD.
- D+/D- go to the RP2354's native USB (Full-Speed). SBU1/SBU2 carry DISCO_BUS.
- It boots from about 5 V on VBUS (TPSM365R6, EN = VIN).
- About 40 µF of MLCC bulk capacitance.
- 60 V FETs (IQE022N06LM5).
- TVS5200 flat-clamp on VBUS, DNP in the JLC variant.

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
                       +------------------------------------------------------------------------------+
```

**Ports:**
- **HOST:** data plus 5 V.
- **POWER IN:** VBUS, CC and GND. D+/D- and SBU are not connected.
- **BOARD:** VBUS, CC, D+/D- and SBU.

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

**Stock:** DigiKey **2,182**; **not at JLC, Mouser 0**. Consign it, or fit the SMAJ51A (JLC C134994, 4,660) and accept the higher clamp. **Owner decision, Q4.**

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

  This is tight but it fits. RP2354B (QFN-80, 48 GPIO, 8 ADC; JLC 3,249) is the fallback if the schematic grows.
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
| Surge clamp (POWER IN) | TVS5200VEBR | DFN1616-6 | **not stocked** | 2,182 / 0 |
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

Not yet selected: passives, LEDs, the buck inductor and the bulk input capacitance (phase 2).

Rough BOM about $25-30 at qty 1. The connectors, TPS26750, TPS48111, 2 × TPD4S480 and INA237 dominate.

---

## 6. Power and safety state machine

Hardware enforces the "never" items. The MCU enforces policy. The PC commands transitions.

| State | Entered when | VBUS_BOARD | 5 V switch (TPS2553) | 48 V path (Q1/Q2/Q3) | PD (TPS26750) | MCU | Who leaves the state |
|---|---|---|---|---|---|---|---|
| **S0 No power** | nothing attached | 0 V | off (unpowered) | off (Q1 off, Q3 body diode blocks) | unpowered; TPD4S480 dead-battery Rd present | off | hardware: a source appears |
| **S1 USB only** | HOST VBUS, no POWER IN | off by default; 5 V on command | **off**; PC may turn on after the BOARD CC check | off (no VIN) | idle | on (from laptop 5 V via D4) | PC: `board5v on/off`, `bypass` |
| **S2 PD attached, 5 V** | EPR source plugged, vSafe5V | as S1 (5 V only from laptop, if commanded) | as S1 | off. Hardware UVLO (about 40 V) holds the TPS48111 off | **SafeMode: Rd only, no PD traffic, no sink path** | on (from either source) | PC: `pd negotiate` → MCU loads the config |
| **S3 PD negotiating** | config loaded | as S2 | as S2 | off | negotiates SPR, enters EPR, requests 48 V / 5 A | waits for the IRQ, checks the contract (48 V EPR, ≥ 5 A, or a lower agreed limit) | TPS26750: contract or failure. Failure → S2 + report |
| **S4 48 V ready, output off** | explicit EPR 48 V contract, VIN about 48 V | **off (cold)** | **forced off** by the MCU before leaving S3 (D1 also blocks in hardware) | off: INP = 0, INP_G = 0, LM5050 OFF = high. EN/UVLO is released only now | EPR keep-alive autonomous | monitors VIN, contract, CC | PC: `output on`, gated by the checks below |
| **S5 Pre-charge** | `output on` and the checks pass | rising through Rpre | off | Q2 on, Q1 off, Q3 enabled | contract held | watches VBUS_BOARD (INA237); timeout about 50 ms | MCU: V<sub>OUT</sub> ≥ V<sub>IN</sub> - 1 V → S6; timeout → S7 |
| **S6 Output on** | pre-charge done | about 48 V, up to 5 A | off | Q1 on, Q2 off, Q3 ideal diode | contract held | logs V, I, P, temperature; enforces I ≤ contract; heartbeat to PC | PC `output off` → S4. Any fault → S7 |
| **S7 Fault (latched)** | TPS48111 FLT_I (OCP/SCP latch), INA237 ALERT (over/under-current, OV), LM5050 reverse event (seen as negative current), PD Hard Reset / detach / VIN < UVLO, BOARD CC detach, pre-charge timeout, TPS2553 FAULT | off (hardware cut first, then the MCU confirms) | off | off: hardware cut first, then the MCU drives INP/INP_G low and OFF high | may renegotiate or drop to 5 V | reports the cause to the PC and the LED | PC `fault clear` → S4 (if the contract is still valid) or S2 |

**Checks before `output on`, all in firmware:**
1. The contract is EPR 48 V and VIN is within 44-52 V.
2. BOARD CC shows Rd and not Rp.
3. The downstream device enumerated on the PIO host as an expected motor-board VID/PID, or the PC sends an explicit override.
4. The TPS2553 is off.
5. No latched faults.

**What hardware guarantees whatever firmware does:**
- The output stays off below about 40 V VIN (TPS48111 UVLO).
- No reverse current through the 48 V path (LM5050 / Q3 body diode).
- Over-current and short-circuit latch-off (TPS48111).
- Fast INA237 ALERT cut (ALERT is wired onto INP).
- 48 V never reaches HOST VBUS: D1 and D4 are 100 V blocking, and no other path exists.
- LM5050 off by default (pull-up).

**Mis-plug cases:**

| Mis-plug | What happens |
|---|---|
| Laptop in **POWER IN** | The laptop sees Rd and supplies 5 V. The TPS26750 negotiates (if commanded), but a laptop offers no EPR 48 V, so S4 is never reached. The UVLO keeps the output off. Nothing flows back to the laptop: Q1 is off and Q3 blocks. **Safe.** |
| Laptop in **BOARD** | BOARD VBUS is cold. If the laptop acts as a source, it sees our Rp and stays a source too: no Rd, so the MCU refuses `board5v` and `output on`. If it acts as a sink (DRP), it presents Rd, and 5 V via `board5v` is harmless. 48 V is additionally gated on the downstream USB identity (check 3), which a laptop cannot pass. **Safe**, as long as check 3 is not overridden. |
| PD/EPR source in **HOST** | It sees Rd, gives vSafe5V only, and never 48 V because HOST has no PD. **Safe.** |
| PD/EPR source in **BOARD** | It sees our Rp, so both ends are sources and it outputs nothing. **Safe.** |
| **Non-PD, always-on 48 V supply** (v1-style brick) in **HOST** | It would exceed the TPS2553's 7 V abs and destroy it. D4, the buck and the MCU survive (80 V parts). An OVP front end (LM74502 + 2 FETs, 65 V; JLC 7,538) would make this non-destructive. **Owner decision, Q9.** |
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
5. **Telemetry:** INA237 configuration (ALERT limits: I > contract or 5.5 A; I < -0.2 A; V<sub>BUS</sub> > 53 V), plus V/I/P/energy/temperature streaming to the PC.
6. **Mux control:** bypass with timeout, button exit and HOST-detach exit.
7. **DISCO_BUS:** be the head of the chain on BOARD SBU1/SBU2 (protocol to be defined by the owner).
8. **UART:** console mirror and/or a command channel when no PC is connected (see Q1).
9. **Host CC monitoring:** the laptop's current advertisement, to limit `board5v`.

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
- 2 muxes, TPS2553, 3 Schottkys, TVS, crystal, 2 JST-SH, 2 buttons.

**Estimate: about 45 × 32 mm, 4 layers, 1.6 mm, 1 oz outer.**
- L1: signals and 5 A pours.
- L2: solid GND.
- L3: 48 V / VBUS_BOARD pours and 3V3.
- L4: signals and GND.

**Why 4 layers:** the 0.4 mm-pitch QFN-60 fan-out, two USB pairs plus the bypass pair, 5 A copper, and a solid reference plane under USB.

The 2-layer v1 (28 × 24 mm) cannot hold this. A 2-layer v2 might fit at about 50 × 40 mm, with worse USB return paths. Same 5 A copper rules as v1 (≥ 2.8 mm at 10 °C rise on outer 1 oz).

**Heat at 5 A** (about 1.2 W total, spread out):
- shunt 0.13 W;
- Q1 + Q3 0.6-1.0 W;
- connectors.

---

## 9. Risks

1. **TPS26750 JLC stock is 148.** Consign from DigiKey (6,184), or switch to the HUSB238A, which carries the undocumented-register risk and an unspecified 48 V VBUS clamp.
2. **TPS26750 config workflow.** It needs TI's Application Customization Tool and Host Interface TRM (patch-bundle load over I2Ct). Firmware effort is moderate and documented, but not yet read in detail.
3. **EPR ecosystem.** The supply must offer a 48 V EPR PDO, and the cable must be a 240 W EPR e-marked cable. Otherwise the contract stays at SPR (≤ 20 V) or 28/36 V EPR, and the UVLO (about 40 V) keeps the output off by design.
4. **Regen.** The ideal diode now stops regen from reaching the supply, so the **motor board's DC link absorbs all regen**. Its 60 V FETs and about 40 µF ceramic bulk need firmware regen limiting or a brake/clamp. Its TVS5200 is **DNP in the JLC variant**: fit it.
5. **Clamp vs ratings.** The SMAJ51A (82 V) exceeds the TPD4S480 (63 V) and the motor FETs (60 V). The TVS5200 fixes this but is not at JLC.
6. **Pre-charge resistor and FET pulse ratings, and the pre-charge-into-short timeout.** To be sized in phase 2.
7. **Pico-PIO-USB on RP2350:** timing at the chosen clk_sys, a dedicated core, maturity of TinyUSB dual-role. Bring it up early on a Pico 2 + motor board.
8. **5 V brown-out margin.** The motor board sees about 4.4-4.6 V from a laptop (same as v1, unverified).
9. **Ground loop.** Laptop GND and supply GND are tied (as in v1). Use a floating-output EPR supply; most USB-C bricks are floating *(unverified for the chosen unit)*.
10. **Board size** grows from 28 × 24 mm 2L to about 45 × 32 mm 4L.

---

## 10. Open questions for the owner

1. **Standalone operation.** Should the 48 V output ever be enabled without a PC, for example via a stored "auto-on" setting or a UART command? And if the PC disconnects while the output is on, should the output turn **off** (safe default proposed) or stay on?
2. **Allowed contracts.** Output only on a 48 V EPR contract (UVLO about 40 V, proposed), or also 28/36 V EPR or 20 V SPR (lower UVLO, and the motor board must accept them)?
3. **PD controller.** TPS26750 + TPD4S480 (recommended: documented and certified, but consign from DigiKey) or HUSB238A (cheap and at JLC, but an undocumented register map and its 48 V clamp circuit is unspecified)?
4. **Surge clamp.** TVS5200 (≤ 60 V clamp, DigiKey only, consign) or SMAJ51A (JLC, 82 V clamp)?
5. **Bypass exit.** Is a MODE button + HOST unplug + optional timeout enough?
6. **UART header.** JST-SH 4-pin (3V3/TX/RX/GND, 3.3 V logic) or 2.54 mm 1×4? Is SWD as a Raspberry Pi 3-pin JST-SH OK (consigned), or should it be bare pads?
7. **DISCO_BUS.** What are the electrical spec (levels, speed, open-drain?) and the splice's role (chain head? pass-through to POWER IN SBU)? This proposal routes BOARD SBU1/SBU2 through a TPD4S480 to MCU GPIOs.
8. **Mechanics.** About 45 × 32 mm, 4-layer acceptable? Mounting holes or enclosure?
9. **Always-on 48 V bricks.** Will any non-PD 48 V supply ever be plugged in? If yes, add HOST-side OVP (LM74502 + FETs) so a mis-plug into HOST is non-destructive.
10. **Motor-board identity gate.** Gate 48 V on the motor board's USB VID/PID (or a handshake over USB or DISCO_BUS)? Which VID/PID or product string should the splice expect?
11. **Laptop power budget.** Is drawing up to about 1 A from the laptop acceptable (MCU plus motor board), or should the splice cap it at 500 mA unless the laptop advertises 1.5 A / 3 A?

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
- RP2350 A4 / E9 fix: https://www.cnx-software.com/2025/07/29/raspberry-pi-rp2350-a4-stepping-fixes-e9-gpio-erratum-9-glitching-bugs-introduces-2mb-flash-variants/
