# Splice board v2: USB-C PD 48 V splice with brake chopper

Status (2026-10-18): **schematic complete, layout partially routed.** v1 (2-layer, 28 × 24 mm, plain 48 V input) is in git history (b4218b1 and earlier). The architecture and every decision behind this board are in `ARCHITECTURE_v2.md`; the owner accepted all defaults (§10, "owner: defaults, 2026-10-18").

## Ports

| Port | Ref | Connector | Carries |
|---|---|---|---|
| **HOST USB** | J1 | USB4110-GF-A | Laptop USB 2.0 + 5 V (sink, 5.1 k Rd per CC) |
| **PWR IN - PD ONLY** | J2 | USB4110-GF-A | USB PD 3.1 EPR source, 48 V / 5 A contract only |
| **TO BOARD** | J3 | USB4110-GF-A | Motor board: VBUS_BOARD, D+/D-, CC (Rp 36 k), SBU (DISCO_BUS) |
| **BRAKE R** | J6 | Amass XT30PW-F (female, right angle) | Off-board brake resistor, ~10 Ω. Pin 1 "+" = VBUS_BOARD via F1, pin 2 "-" = chopper drain, **not GND** |
| UART | J4 | JST-SH 4 (SM04B-SRSS-TB) | 1 3V3, 2 TX, 3 RX, 4 GND (100 Ω series) |
| SWD | TP1-TP5 | 1 mm pads | C = SWCLK, D = SWDIO, R = RUN, G = GND, V = 3V3 |

Buttons: SW1 BOOT (QSPI_SS), SW2 MODE (leave bypass / acknowledge). LEDs: D10 green (contract, MCU), D11 yellow (status, MCU), D12 red (bus above ~14 V, hardware).

## What is on the board (as built)

- **PD sink:** TPD4S480 #1 (U5) + TPS26750 (U6) strapped to SafeMode, I2C 0x20; the MCU loads the config on PC command. TVS5200 (D7) on VBUS_PWR.
- **48 V path:** 5 mΩ shunt R26 with Kelvin net ties NT1/NT2 → Q1 (TPS48111 U7 main switch, OCP 6.07 A, SCP ~9 A, latch-off, UVLO 40.3 V/37.9 V) → Q3 (LM5050-1 U8 ideal diode) → VBUS_BOARD. Pre-charge Q2 (DMN10H220L) + R39 100 Ω 2 W anti-surge. EN/UVLO is held low by Q5 until the MCU releases it; INA237 (U9, 0x40) ALERT and the brake duty fault (Q6) pull INP low in hardware.
- **USB data:** RP2354A (U11) native USB = device to HOST through TS3USB221 U1; Pico-PIO-USB host on GPIO16/17 to BOARD through TS3USB221 U2 (15 k pull-downs); one SEL line (GPIO5, default low = normal) flips both muxes to the bypass pair for flashing the motor board with stock picotool. ESD: TPD2E2U06 on HOST (D2) and BOARD (D3).
- **BOARD CC/SBU:** TPD4S480 #2 (U3), RPD_G grounded (no Rd), VBUS pin grounded (24 V abs max unpowered); Rp 36 k to 3V3 per CC, CC to ADC (GPIO26/27); SBU1/2 through 1 k to GPIO8/9.
- **Laptop 5 V to BOARD:** TPS2553 (U4, ILIM 66.5 k: 351/397/449 mA) + PMEG10010 D1 (100 V barrier), 22 k bleed on its output.
- **3.3 V:** D4/D5 diode-OR (laptop 5 V or PD VBUS) into LMR38020 (U10, 400 kHz, FPWM, 10 µH, 3 × 22 µF).
- **Brake chopper:** TPS7A4001 12 V rail from VBUS_BOARD; TLV1805 U13 + LM4040A-2.5 U14, divider 180 k + 301 k / 24.0 k (0.1 %), hysteresis 4.87 M, 150 pF → ON 53.0 V / OFF 51.5 V; UCC27517 U15 → Q4 CSD19537Q3 via 4.7 Ω; duty limiter U16 (1 M / 2.2 µF, 50 %, latching, reset by AC-coupled BRK_RST on SHDN); BRK_TEST AC-coupled (≤ 1.1 ms) through BAT54C; D6 PMEG10030 freewheel; F1 0452007 7 A slow; drain sense 180 k / 10 k.

## GPIO map (RP2354A)

| GPIO | Net |
|---|---|
| GPIO0 | UART_TX |
| GPIO1 | UART_RX |
| GPIO2 | LED_GRN |
| GPIO3 | LED_YEL |
| GPIO4 | MODE_BTN |
| GPIO5 | USB_SEL |
| GPIO6 | BOARD5V_EN |
| GPIO7 | FAULT_N |
| GPIO8 | SBU1_MCU |
| GPIO9 | SBU2_MCU |
| GPIO10 | BRK_RST |
| GPIO11 | spare |
| GPIO12 | BRK_ACTIVE |
| GPIO13 | BRK_FAULT |
| GPIO14 | BRK_DRN |
| GPIO15 | BRK_TEST |
| GPIO16 | PIO_DP |
| GPIO17 | PIO_DN |
| GPIO18 | ORING_OFF |
| GPIO19 | PD_IRQ_N |
| GPIO20 | I2C_SDA |
| GPIO21 | I2C_SCL |
| GPIO22 | MCU_INP |
| GPIO23 | HS_INPG |
| GPIO24 | HS_DIS |
| GPIO25 | HS_FLT_N |
| GPIO26 | BOARD_CC1 |
| GPIO27 | BOARD_CC2 |
| GPIO28 | ADC_HCC1 |
| GPIO29 | ADC_HCC2 |

FAULT_N is a wired-OR of TPS2553 FAULT and TPD4S480 #2 FLT. The INA237 ALERT is not on a GPIO (it cuts INP directly; firmware reads DIAG_ALRT over I2C). GPIO11 is spare.

## Decisions (beyond ARCHITECTURE_v2.md)

1. **Board 70 × 46 mm, 4 layers** (target was ~55 × 34). 199 parts with three USB-C, an XT30 and 0402 passives did not fit 55 × 34 with HV clearances; see deviations.
2. **Stackup:** F.Cu signals + 48 V pours, In1 solid GND (no signals), In2 power regions (+3V3, VBUS_PWR, HS_SNS, HS_X, VBUS_BOARD band), B.Cu signals + a VBUS_BOARD strap from the right-edge column to J3.
3. **Net classes:** HV (48 V nets) 0.2 mm clearance, 0.3 mm tracks; USB 0.25 mm / 0.15 mm gap (≈ 91 Ω differential over In1, 2D field solve, JLC 7628 prepreg 0.21 mm — not a fab-verified stackup); Default 0.15 / 0.2.
4. **Project rules (`splice.kicad_dru`, not vendor exceptions):** CSD19537Q3 own pads 0.12 mm (TI land pattern, Vgs ≤ 13 V); fine-pitch ICs carrying 48 V nets (U3, U5, U6, U7, U9, U10, U12) own pads 0.14 mm (package pitch; IPC-2221 B4 0.13 mm at 31-100 V).
5. **Reference** LM4040A-2.5 instead of TLV431B, **F1 7 A** instead of 5 A, **pre-charge** single 100 Ω anti-surge 2512 + DMN10H220L instead of 100 Ω + BSS123 (SOA). Calculations in ARCHITECTURE_v2.md §9.6 / §9.8.
6. **Removed:** R37/R38 gate placeholders (TPS4811 allows direct PU/PD and G), the 22 µF bulk electrolytic (no room near J3/chopper).
7. **3D models:** stock KiCad STEP files copied to `splice.pretty/3d`; parts with no upstream model use box models from datasheet dimensions (`splice.pretty/3d/make_boxes_step.py`): TPS48111 DGX, TPD4S480 RUK, TS3USB221 RSE, Nano2 2410 fuse, XT30PW-F, HX tactile switch. RP2354A uses the RP2350 QFN-60 model.

## BOM (live stock 2026-10-18; JLC via pcb-studio's DB + live overlay, DigiKey/Mouser via their APIs)

| Refs | Qty | Value | MPN | Mfr | JLC | JLC stock | JLC type | DigiKey | Mouser | Sourcing |
|---|---|---|---|---|---|---|---|---|---|---|
| D1, D4, D5 | 3 | PMEG10010ELR | PMEG10010ELRX | Nexperia | C179426 | 22637 | ext | 71779 | 333350 |  |
| D10 | 1 | Green | LTST-C190KGKT | Lite-On | C125094 | 233519 | ext | 1456967 | 1484184 |  |
| D11 | 1 | Yellow | LTST-C190KSKT | Lite-On | C125095 | 86224 | ext | 198498 | 272240 |  |
| D12 | 1 | Red | LTST-C190KRKT | Lite-On | C94869 | 253139 | ext | 1053228 | 1553658 |  |
| D2, D3 | 2 | TPD2E2U06 | TPD2E2U06DRLR | Texas Instruments | C1972959 | 5628 | ext | 74139 | 40730 |  |
| D6 | 1 | PMEG10030ELP | PMEG10030ELPX | Nexperia | C5260346 | 44604 | ext | 111508 | 155867 |  |
| D7 | 1 | TVS5200 | TVS5200VEBR | Texas Instruments |  |  | ext | 2182 | 0 | global |
| D8 | 1 | BAT54C | BAT54C,215 | Nexperia | C37704 | 294385 | ext | 49329 | 0 |  |
| D9 | 1 | BAS16 | BAS16,215 | Nexperia | C79997 | 328302 | ext | 185958 | 764881 |  |
| F1 | 1 | 7A slow | 0452007.MRL | Littelfuse | C72975 | 0 | ext | 15148 | 11578 | global |
| FB1 | 1 | 120R@100MHz | BLM18PG121SN1D | Murata | C14709 | 2701897 | basic | 1886824 | 1484197 |  |
| J1, J2, J3 | 3 | USB4110-GF-A | USB4110-GF-A | GCT | C5143397 | 4533 | ext | 132371 | 236056 |  |
| J4 | 1 | UART | SM04B-SRSS-TB(LF)(SN) | JST | C160404 | 60068 | ext | – | 38390 |  |
| J6 | 1 | XT30PW-F | XT30PW-F20.G.Y | Amass | C2913282 | 17315 | ext | – | – |  |
| L1 | 1 | 10uH | FNR4030S100MT | Changjiang | C167879 | 95410 | ext | – | – |  |
| L2 | 1 | 3.3uH | AOTA-B201610S3R3-101-T | Abracon | C42411119 | 3 | ext | 16314 | 9010 | global |
| Q1, Q3, Q4 | 3 | CSD19537Q3 | CSD19537Q3 | Texas Instruments | C478469 | 2339 | ext | 65365 | 0 |  |
| Q2 | 1 | DMN10H220L | DMN10H220L-7 | Diodes Incorporated | C102615 | 16697 | ext | 0 | 0 |  |
| Q5, Q6 | 2 | 2N7002 | 2N7002 | Jiangsu Changjing | C8545 | 2597654 | basic | – | 465354 |  |
| U1, U2 | 2 | TS3USB221 | TS3USB221ERSER | Texas Instruments | C129313 | 6902 | ext | 20759 | 5775 |  |
| U10 | 1 | LMR38020F | LMR38020FDDAR | Texas Instruments | C5149193 | 20389 | ext | 0 | 46 |  |
| U11 | 1 | RP2354A | RP2354A | Raspberry Pi | C41378174 | 10815 | ext | – | – |  |
| U12 | 1 | TPS7A4001 | TPS7A4001DGNR | Texas Instruments | C55006 | 4376 | ext | 0 | 0 |  |
| U13, U16 | 2 | TLV1805 | TLV1805DBVR | Texas Instruments | C702104 | 5498 | ext | 8176 | 19240 |  |
| U14 | 1 | LM4040A-2.5 | LM4040AIM3X-2.5/NOPB | Texas Instruments | C111866 | 24420 | ext | 20128 | 14781 |  |
| U15 | 1 | UCC27517 | UCC27517DBVR | Texas Instruments | C99395 | 42877 | ext | 1276 | 29678 |  |
| U3, U5 | 2 | TPD4S480 | TPD4S480RUKR | Texas Instruments | C43131250 | 2862 | ext | 4522 | 8057 |  |
| U4 | 1 | TPS2553 | TPS2553DBVR | Texas Instruments | C55266 | 53155 | ext | 2398 | 0 |  |
| U6 | 1 | TPS26750 | TPS26750SRSMR | Texas Instruments | C42166327 | 144 | ext | 6184 | 1001 | global |
| U7 | 1 | TPS48111 | TPS48111LQDGXRQ1 | Texas Instruments | C17558994 | 6572 | ext | 7019 | 9982 |  |
| U8 | 1 | LM5050-1 | LM5050MKX-1/NOPB | Texas Instruments | C473393 | 19791 | ext | 0 | 0 |  |
| U9 | 1 | INA237 | INA237AIDGSR | Texas Instruments | C2864837 | 3756 | ext | 13591 | 12493 |  |
| C1, C5, C10, C59 | 4 | 1uF | CL05A105KA5NQNC | Samsung Electro-Mechanics | C52923 | 9015317 | basic | 1989673 | 120365 |  |
| C13, C14 | 2 | 220pF | GRM1555C1H221JA01D | Murata | C71693 | 1234103 | ext | 747103 | 272943 |  |
| C15, C16, C17, C46 | 4 | 10uF | CL10A106MA8NRNC | Samsung Electro-Mechanics | C96446 | 4541947 | basic | 0 | 2562 |  |
| C18, C54 | 2 | 1uF 100V | HMK212BC7105KGHTE | Taiyo Yuden | C385977 | 311297 | ext | 105 | 583 |  |
| C19 | 1 | 1nF | 0402B102K500NT | FH (Guangdong Fenghua) | C1523 | 2946020 | basic | – | – |  |
| C2, C3, C6, C11, C12, C20, C24, C25, C32, C36, C37, C38, C39, C40, C41, C42, C43, C44, C50, C51, C56, C60, C61 | 23 | 100nF | CL05B104KB54PNC | Samsung Electro-Mechanics | C307331 | 23929873 | basic | 502766 | 478361 |  |
| C21, C63, C64 | 3 | 10nF | CL05B103KB5NNNC | Samsung Electro-Mechanics | C15195 | 6119622 | basic | 4278462 | 1379434 |  |
| C22 | 1 | 220nF | GRM155R61H224KE01D | Murata | C5159775 | 323343 | ext | 236781 | 69772 |  |
| C33, C34, C35 | 3 | 22uF | CL21A226MAQNNNE | Samsung Electro-Mechanics | C45783 | 3755817 | basic | – | – |  |
| C4, C8, C9, C23, C31 | 5 | 100nF 100V | CL10B104KC8NNNC | Samsung Electro-Mechanics | C15725 | 103106 | ext | 0 | 17854 |  |
| C45, C47, C48, C49 | 4 | 4.7uF | CL05A475MP5NRNC | Samsung Electro-Mechanics | C23733 | 2091456 | basic | 0 | 0 |  |
| C52, C53 | 2 | 15pF | 0402CG150J500NT | FH (Guangdong Fenghua) | C1548 | 1182431 | basic | – | – |  |
| C55 | 1 | 10uF 25V | CL31B106KAHNNNE | Samsung Electro-Mechanics | C14860 | 955159 | ext | 0 | 0 |  |
| C57 | 1 | 150pF | CC0402JRNPO9BN151 | YAGEO | C106998 | 711521 | ext | 1660000 | 162898 |  |
| C58 | 1 | 22nF | 0402B223K500NT | FH (Guangdong Fenghua) | C1532 | 703770 | basic | – | – |  |
| C62 | 1 | 2.2uF | GRM188Z71E225KE43D | Murata | C415535 | 190935 | ext | 167950 | 131333 |  |
| C7, C26, C27, C29, C30 | 5 | 2.2uF 100V | CC1206KKX7R0BB225 | YAGEO | C577211 | 1141782 | ext | 85966 | 146050 |  |
| R1, R2 | 2 | 5.1k | 0402WGF5101TCE | UNI-ROYAL | C25905 | 5086847 | basic | – | 0 |  |
| R10, R11, R65 | 3 | 15k | 0402WGF1502TCE | UNI-ROYAL | C25756 | 1991019 | basic | – | 170000 |  |
| R12, R18, R31, R34, R46, R66, R67, R71, R72, R74, R75, R77, R78 | 13 | 100k | 0402WGF1003TCE | UNI-ROYAL | C25741 | 9369030 | basic | – | 0 |  |
| R13, R14 | 2 | 36k | FRC0402F3602TS | FOJAN | C2930004 | 1027351 | ext | – | – |  |
| R15, R16, R35, R49, R50, R53, R54 | 7 | 1k | 0402WGF1001TCE | UNI-ROYAL | C11702 | 21685320 | basic | – | 0 |  |
| R17 | 1 | 66.5k | 0402WGF6652TCE | UNI-ROYAL | C29381 | 65197 | ext | – | 0 |  |
| R19 | 1 | 22k | 0402WGF2202TCE | UNI-ROYAL | C25768 | 1519833 | basic | – | 60000 |  |
| R26 | 1 | 5m | RLP25FEGMR005 | TA-I Tech | C393074 | 218596 | ext | – | – |  |
| R27, R28, R41, R55, R56 | 5 | 100 | 0402WGF1000TCE | UNI-ROYAL | C25076 | 7988980 | basic | – | 10000 |  |
| R29 | 1 | 2.43k | RC0402FR-072K43L | YAGEO | C477649 | 18763 | ext | 57486 | 41810 |  |
| R3, R4, R20, R21, R22, R23, R24, R25, R36, R42, R58, R60, R81, R82 | 14 | 10k | 0402WGF1002TCE | UNI-ROYAL | C25744 | 21186244 | basic | – | 0 |  |
| R30 | 1 | 39.2k | 0402WGF3922TCE | UNI-ROYAL | C57106 | 44568 | ext | – | 0 |  |
| R32 | 1 | 2M | 0603WAF2004T5E | UNI-ROYAL | C22976 | 1067964 | basic | – | 70000 |  |
| R33 | 1 | 60.4k | 0402WGF6042TCE | UNI-ROYAL | C25911 | 435666 | ext | – | 0 |  |
| R39 | 1 | 100 | AS122WJ0101T4E | UNI-ROYAL | C2765606 | 7489 | ext | – | 0 |  |
| R43, R44 | 2 | 10 | 0402WGF100JTCE | UNI-ROYAL | C25077 | 3868112 | basic | – | 200000 |  |
| R45 | 1 | 64.9k | 0402WGF6492TCE | UNI-ROYAL | C26984 | 36347 | ext | – | 10000 |  |
| R47 | 1 | 43.2k | 0402WGF4322TCE | UNI-ROYAL | C25894 | 36733 | ext | – | 0 |  |
| R48 | 1 | 33 | 0402WGF330JTCE | UNI-ROYAL | C25105 | 2549373 | basic | – | 0 |  |
| R5 | 1 | 47k | 0402WGF4702TCE | UNI-ROYAL | C25792 | 7055631 | basic | – | 150000 |  |
| R51, R52 | 2 | 2.2k | 0402WGF2201TCE | UNI-ROYAL | C25879 | 4383894 | basic | – | 0 |  |
| R57 | 1 | 4.7 | FRC0402F4R70TS | FOJAN | C2909356 | 1347744 | ext | – | – |  |
| R59 | 1 | 93.1k | RC0402FR-0793K1L | YAGEO | C185386 | 72325 | ext | 96291 | 1470578 |  |
| R6, R7, R8, R9 | 4 | 27 | RC0402FR-0727RL | YAGEO | C138021 | 58176 | ext | 523239 | 517222 |  |
| R61 | 1 | 180k 0.1% | RT0603BRE07180KL | YAGEO | C136958 | 13500 | ext | 0 | 0 |  |
| R62 | 1 | 301k 0.1% | RT0603BRD07301KL | YAGEO | C861309 | 8664 | ext | 545 | 6305 |  |
| R63 | 1 | 24k 0.1% | RT0603BRD0724KL | YAGEO | C326729 | 55485 | ext | 24181 | 29144 |  |
| R64 | 1 | 4.87M | FRC0402F4874TS | FOJAN | C2933101 | 7065 | ext | – | – |  |
| R68, R69 | 2 | 1M | 0402WGF1004TCE | UNI-ROYAL | C26083 | 2880397 | basic | – | 80000 |  |
| R70 | 1 | 470k | RC0402FR-07470KL | YAGEO | C137976 | 891922 | ext | 379034 | 329082 |  |
| R73 | 1 | 4.7k | 0402WGF4701TCE | UNI-ROYAL | C25900 | 16020652 | basic | – | 30000 |  |
| R76, R79 | 2 | 33k | 0402WGF3302TCE | UNI-ROYAL | C25779 | 2692228 | basic | – | 0 |  |
| R80 | 1 | 180k | 0603WAF1803T5E | UNI-ROYAL | C22827 | 172179 | ext | – | 55000 |  |
| SW1, SW2 | 2 | SW_Push | HX 3x4x2-2P-1.6N | HANXIA | C49234124 | 197170 | ext | – | – |  |
| Y1 | 1 | 12MHz | ABM8-272-T3 | Abracon | C20625731 | 6186 | ext | 27483 | 10349 |  |

lines 84 parts 188

**Global Sourcing (JLC variant, `Sourcing` = global):** TPS26750 (JLC 144), TVS5200 (not at JLC), 0452007.MRL (JLC 0), AOTA-B201610S3R3 (JLC 3). Thin JLC stock to watch: ABM8-272-T3 6,186; TPD2E2U06 5,628; TLV1805 5,498; INA237 3,756; TPD4S480 2,862 (2 per board); CSD19537Q3 2,339 (3 per board).

## Verification

- **ERC:** 0 errors / 0 warnings (kicad-cli 10).
- **DRC (`python3 -m pcbstudio drc`, commit 88a4de9):** project rules **0 violations / 41 unconnected / 0 parity**; JLCPCB standard PASS; JLCPCB HDI PASS; PCBWay advanced PASS; PCBWay standard fails on via annular ring (0.1 mm; not targeted). `pcbstudio check`: 0 vendor exceptions.
- **3D:** KiCad renders checked top and bottom; port labels legible and in front of each connector.
- **Not routed (41 open items, 35 nets):** PD_VBUS_LV, +3V3, PWR_CC1_C, HS_X, VBUS_BOARD, USB_DP, MCU_DN_M, TPD1/TPD2_VBIAS, SNS_N, PIO_DP, PD_VBUS_F, PD_IRQ_N, PD_I2CC_SDA, PD_FLT, INA_INN, HS_ISCP, HS_INPG, HS_INP, HS_GPRE, HS_CSP, HS_BST, HOST_DP, HOST_DN, FAULT_N, BRK_TEST, BRK_INH, BRK_G, BRK_FAULT, BRK_DRN, BOARD_SBU1, BOARD_DP, BOARD_DN, BOARD_CC1_C, BOARD_CC1. The hot-swap controller (U7) and PD controller (U5/U6) clusters are the congested areas; routes that broke clearance were removed, not waived.
- **Track style:** 1,518 segments, 0 off-45/90 segments; 130 short jogs and 9 acute pad entries remain from the autorouter (audit script), to clean when the open nets are finished.

## Deviations from ARCHITECTURE_v2.md

- Board 70 × 46 mm instead of ~55 × 34 mm.
- Bulk VBUS_BOARD capacitor not fitted.
- TLV431B → LM4040A-2.5; F1 5 A → 7 A; BSS123 → DMN10H220L; R<sub>pre</sub> single 100 Ω anti-surge.
- RP2354A kept (the proposal expected RP2354B): merging fault flags and leaving INA237 ALERT off the GPIOs leaves one spare GPIO.
- SWD on pads (owner default), no Pi 3-pin connector.

## Not verified

- XT30PW-F polarity: the Amass drawing does not mark it; KiCad's stock footprint labelled the square pad "-". Here pad 1 (square) is "+". Check against the owner's resistor lead.
- TPS26750 behaviour before the config is loaded (CC termination hold time, source tolerance), unused PP5V handling, TPD4S480 #2 unused EPR pins tied as described.
- Anti-surge 2512 single-pulse rating at 10-50 ms; CSD19537Q3 SOA beyond 10 ms (fuse clearing on a battery short).
- USB impedance (solver estimate), thermal behaviour at 5 A and during braking, cable-LC ringing without bulk capacitance, motor-board brown-out at ~4.4 V.

## Open questions for the owner

1. Accept 70 × 46 mm, or trade features (e.g. drop the bypass muxes, move UART/SWD to B side) to shrink?
2. Brake resistor lead polarity: is pad 1 "+" acceptable (KiCad's footprint labels it "-")?
3. Bulk capacitor: fit a 22 µF 100 V electrolytic (needs ~10 × 7 mm near J3), or rely on the motor board's DC link?
4. DISCO_BUS electrical spec (levels, speed, open drain?) for SBU1/SBU2.
5. Finishing the 41 open connections: continue with scripted routing in this layout, or allow the board to grow 4-6 mm to relieve the hot-swap/PD clusters?

## Files

`splice.kicad_sch` (+ `splice_ports/pd/power/supply/mcu/brake.kicad_sch`), `splice.kicad_pcb`, `splice.kicad_pro`, `splice.kicad_dru`, `splice.kicad_sym` (generated symbols), `splice.pretty/` (vendored footprints, `3d/` models and the box-model generator).
