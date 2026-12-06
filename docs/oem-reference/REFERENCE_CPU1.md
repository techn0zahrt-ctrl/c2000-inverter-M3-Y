# M3 DU (stock firmware) — hardware-protection / gate-driver / PMIC reference for c2000-inverter-M3-Y

Read-only static analysis of Damien's OWNED Tesla M3/Y drive-unit firmware. No immobiliser / seed-key work,
no decryption, no signature touch (the big controller images are a signature WRAPPER around plaintext C28x;
only the plaintext was read. The PM_PCBA images are UNSIGNED and plaintext). No firmware or repo modified.

Tags: **[C]** confirmed from code (function @ word address) · **[I]** inferred (strong) · **[H]** hypothesis → bench.
Companion: `REFERENCE.md` (DI-CPU2 current/temp/resolver, already in this package).

---

## 0. Headline: where the protection/gate/PMIC logic actually lives  [C]

The M3/Y drive unit is **not** one processor. Three distinct C28x code images were analysed:

| Image | Role | Load base | CMPSS? | DAC? | SPI? | Notes |
|---|---|---|---|---|---|---|
| **DIR (DI-CPU2)** | Motor FOC, phase-current/temp ADC, PWM | 0x80800 | **none** | 1 stray ref | **none** | the "motor controller" |
| **PMR (DI-CPU1)** | Vehicle interface / supervisor: CAN, oil-pump, thermal | 0x88000 | **none** | none | **none** | Fred's core |
| **PM_PCBA** (power-module PCBA MCU) | Power-stage board: gate-driver link, board CAN, clocks | 0x82000 | **none** | none | **SPI-B present** | small (48 KB), **unsigned** |

**Key result (resolves the brief):**
- The main dual-core drive DSP (DIR CPU2 + PMR CPU1) contains **NO CMPSS, NO comparator DAC, and NO gate-driver/PMIC SPI**. Proven by exhaustive peripheral-frame data-ref scans of both cores (word ranges: CMPSS 0x5C80–0x5D7F, DAC 0x5C00–0x5C2F, SPI 0x6100–0x612F): zero hits on either core, except one isolated DACC write in DIR (`0x093086 → 0x5C29`, not a comparator config). **[C]**
- The **gate-driver SPI lives on a separate power-module microcontroller (PM_PCBA), on SPI-B.** **[C that SPI-B is used; I that it is the gate-driver link]**
- Hardware **over-current/desat is therefore NOT a CMPSS-on-the-FOC-DSP function in the OEM unit.** It is handled by the gate-driver IC itself (STGAP1AS desat — see §4) and reported to the DSP as an **external trip**, which the DSP's EPWM Digital-Compare trip-zone turns into a one-shot PWM shutdown (§1).

**Why this matters for c2000-inverter-M3-Y:** the project (quite reasonably, for its own single-board clean-room build) puts the STGAP1AS gate-driver SPI, the TLF35584 PMIC SPI, and a CMPSS over-current on the *same* DSP that runs FOC. That is a legitimate design choice, but it does **not** mirror the OEM partition. The OEM values that DO transfer are the STGAP1AS register intent (§4) and the EPWM trip-zone shutdown method (§1), which is exactly the open `TODO` in `pwmdriver.cpp::SetOverCurrentLimits()`.

---

## 1. Over-current / fault trip on the FOC DSP = EPWM Digital-Compare trip-zone  [C]

The three motor phase PWMs are **EPWM5 / EPWM6 / EPWM7** (bases 0x4400 / 0x4500 / 0x4600), set up by
`FUN_000a481f` (@0xA481F, called 3× from the init at 0x99B62/64/68 with XAR4 = 0x4400, 0x4600, 0x4500). **[C]**
- Phase master/slave: EPWM TBCTL = **0xC006** (sync master) vs **0xC036** (phase-sync slaves) **[C]**.
- The per-phase trip action registers are written by `FUN_000a481f`: **TZCTLDCA (+0x86)=0, TZCTLDCB (+0x87)=0, TZEINT (+0x8D)=0** → on a Digital-Compare event the action is **0 = force EPWMxA/B to high-impedance (Hi-Z)**, i.e. a safe three-phase gate shut-off; trip-zone interrupt left disabled. **[C action value; I that 0=Hi-Z]**

The trip is **armed/disarmed dynamically** by `FUN_000a8fda` (@0xA8FDA, called from 0xB102D and 0xB3316) which writes, for all three phase EPWMs (TZDCSEL +0x82, DCALTRIPSEL +0xD3, DCBLTRIPSEL +0xD5): **[C]**

| State | TZDCSEL (0x82) | DCALTRIPSEL (0xD3) | DCBLTRIPSEL (0xD5) |
|---|---|---|---|
| **armed** (arg AL==1) | **0x822** | bit6 (0x40) **set** | bit6 (0x40) **set** |
| disarmed (arg AL==0) | 0x8A2 | bit6 cleared | bit6 cleared |

- `DCALTRIPSEL/DCBLTRIPSEL bit6` selects **trip input #7 (TRIPIN7)** as the source for the DCAL / DCBL digital-compare low events. **[C that bit6 is set; I that bit6 = TRIPIN7]**
- `TZDCSEL = 0x822` decodes to **DCAEVT1 = 2, DCAEVT2 = 4, DCBEVT2 = 4** (DCBEVT1 disabled). So a low level on the selected trip input raises DCAEVT1/DCBEVT, which (via TZCTLDCA/DCB=0) tri-states the phase. **[I register-field decode]**
- Neither core writes the **EPWM X-BAR (0x7A00-range) or INPUT X-BAR (0x7900-range)** that would route a CMPSS/GPIO onto TRIPIN7 (scan: no EPWMXBAR/INPUTXBAR writes in DIR). This is consistent with TRIPIN7 being a **fixed external fault pin from the power stage / gate-driver**, not an on-chip comparator. **[C absence of XBAR config; I external-pin conclusion]**

**Maps to the repo:** `platform/c2000/inverter_drivers/pwmdriver.cpp` line ~221
`void PwmDriver::SetOverCurrentLimits(...) { // TODO: Implement possibly via filtered analog compare and EPWM Trip-Zone }`.
The OEM method is: route the gate-driver fault line to a TRIPIN, configure **DCALTRIPSEL/DCBLTRIPSEL + TZDCSEL (DCAEVT1/DCBEVT) + TZCTLDCA/DCB = Hi-Z**, and arm it when the inverter goes active. See `patches/05_overcurrent_tripzone_notes_C.patch` (comment-only).

---

## 2. Software over-current / plausibility latch (FOC DSP)  [C]

There is **no desat/CMPSS software threshold** on the FOC DSP, but there IS a software **current-plausibility
latch** in the FOC ISR `FUN_0000b291` (gated via `DAT_00012158` bits 3/4): the per-phase ADC fraction is
checked against window **x ∈ 0.1439 … 0.8076**, i.e. about **+1086 A … −1109 A** using the DI-CPU2 scale
`I[A] = 1562.5 − 3125·x/xref` (see REFERENCE.md §B). Outside the window → fault. **[C window; I amps]**
This is a sanity/implausibility trip, not the fast hardware over-current — the fast path is the gate-driver desat (§4) + EPWM trip-zone (§1).

---

## 3. DC-link (battery) current  [C absence on DSP]

No DC-link / battery current channel is sensed on **either** DSP core (no additional ADC-result consumer beyond
the phase/Udc/resolver/temp/HVIL set already mapped in REFERENCE.md §A; no SDFM current path on DIR beyond one
stray 0x5EED ref). If the OEM measures pack current it is **not** on these DSP images — likely on the BMS /
power-module side. Project `idc`/DC-link estimation cannot be cross-checked from this firmware. **[C]**

---

## 4. Gate driver — STGAP1AS, on the PM_PCBA power-module MCU via SPI-B  [C SPI-B / I identity]

`PM_PCBA_*-*.bhx` (one per `pm/<id>/`, **49184 bytes, unsigned**, GHDR/SHDR + `C0DECAFE`, SHDR load 0x82000,
len 0xC000, entropy 6.22 = plaintext; byte-swapped C28x, 0x76 LCR high-byte dominant). **[C]**

It configures **SPI-B** (base 0x6110) in `FUN_000851cc` from a config struct copied from program data @0x83ACC: **[C]**
- Word stream @0x83ACC = `f080 02fa | 4b40 004c | 0000 | 0001 | 0001 | 0000 | 0008 | 0000`:
  - `0x02FAF080` = **50 000 000** → LSPCLK 50 MHz; `0x004C4B40` = **5 000 000** → SPI bit clock ≈ **5 MHz** (SPIBRR ≈ 9). **[I]**
  - charlength field = struct[8]−1 = **8 bits/frame** **[C]**; **master** mode (struct[5]) **[C]**; clock phase/polarity from struct[6]/[4] **[C fields]**.
- 8-bit, master, CRC-friendly short frames are exactly how the **ST STGAP1AS** galvanically-isolated gate driver is driven (8-bit CRC-SPI). **[I: SPI-B = the STGAP1AS link]**

This **matches the project's own assumption** in `platform/c2000/inverter_drivers/gatedriver.cpp` /
`include/hw/stgap1as_gate_driver.h`, which already programs STGAP1AS with `CFG1 = CRC_SPI | SD_FLAG | DT_800NS |
IN_FILTER_500NS`, `CFG2 = DESAT_CUR_500UA | DESAT_TH_8V`, `CFG5 = 2LTO_EN | DESAT_EN`, per-phase odd/even CFG4.
So the OEM really does use STGAP1AS with CRC-SPI and on-chip **desat** — the project's desat/UVLO/2LTO intent is
sound. The one OEM difference is **location**: OEM drives it from the power-module MCU (SPI-B), the project from
the FOC DSP. **[C that OEM uses STGAP1AS-style 8-bit CRC-SPI; I exact register values on the OEM side — not re-derived, the project's own table is the reference]**

Gate-driver **enable / fault / ready** on PM_PCBA are GPIO (writes to GPASET 0x7F02 / GPACLEAR 0x7F04 /
GPBSET 0x7F12 / GPBCLEAR 0x7F14 in the init `FUN_0008...`, e.g. GPASET bit23 @0x084931). Exact pin→signal map
needs the schematic. **[C GPIO used; H pin mapping]**. PM_PCBA also kicks the on-chip CPU watchdog
(WDKEY 0x7025 writes 0x55/0xAA, WDCR 0x7029). **[C]**

**Dead-time:** carried in the **gate driver** (STGAP1AS `DT_800NS` per the project table, consistent with a
hardware-dead-time design); the DSP's EPWM dead-band for EPWM5/6/7 is loaded from copied config tables inside
`FUN_000a481f` and was **not** reduced to an exact ns value this pass. **[H exact EPWM deadband count]**

---

## 5. PMIC / safety PSU (TLF35584)  [C absence on DSP / unresolved on PM_PCBA]

No TLF35584-style **window-watchdog SPI** sequence was identified on the DSP cores (no SPI at all) nor clearly on
PM_PCBA, which exposes only **one** SPI port (SPI-B) used as above and services only the **internal** C28x
watchdog (not an external PMIC window-watchdog). So from these three images the TLF35584 init/SS1/SS2/window-WD
sequence is **not confirmed**; it may live on yet another node (e.g. the power-module safety path) or share SPI-B
with the gate driver via a second chip-select not disambiguated here. **The project's `pmicspidriver.cpp` /
`include/hw/tlf35584_safety_psu.h` remains the reference for PMIC, not contradicted but not confirmed by OEM.**
**[C: not on DSP; H: PM_PCBA PMIC path unproven]** → **bench: scope SPI-B CS lines to see if 1 or 2 devices hang off it.**

---

## 6. PM_PCBA board CAN  [C]

PM_PCBA runs its own **DCAN-A** (base 0x48000, init `FUN_00086859`) from a config struct @0x83B2E =
`c200 0beb | a120 0007`: `0x0BEBC200` = **200 000 000** (SYSCLK 200 MHz), `0x0007A120` = **500 000** →
**500 kbit/s**. **[C constants; I that they are SYSCLK + bitrate]**. This is the power-module's own bus, separate
from the vehicle CAN Fred decoded on PMR. Not needed by the project but recorded for completeness.

---

## 7. Bench checklist (new items from this pass)
1. Scope SPI-B on the power-module board: confirm 8-bit, ~5 MHz, CRC frames to STGAP1AS; count chip-selects (gate driver only, or gate driver + PMIC).
2. Find the gate-driver **fault** output → confirm it lands on the DSP's TRIPIN7 and tri-states EPWM5/6/7 (DCAEVT/DCBEVT, Hi-Z).
3. Confirm no pack-current shunt is read by either DSP core.
4. Measure STGAP1AS dead-time (expect ~800 ns) and the EPWM dead-band count on EPWM5/6/7.
