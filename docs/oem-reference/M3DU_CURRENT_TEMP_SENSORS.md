# Tesla M3 Drive Unit - current-sensor and temperature-sensor decode

Image: `di/13276/DIR_32-67-2_M3_Single_VDC_PM228_600A_367Nm_crc_lithium-signed.bhx` (CPU2 "DIR" image, TMS320F28377D).
Mode: STRICTLY READ-ONLY. No CAN TX, no repo change, nothing touching immobiliser / seed-key / unlock.

Evidence tags: **[C]** confirmed straight from code (function + address given), **[I]** inferred, **[H]** hypothesis / needs a bench check.
Addresses: code addresses are C28x word addresses (Ghidra shows them x2). Data addresses (0x12xxx, 0x11xxx) are RAM; the calibration
tables sit in the LZSS-expanded calibration island (compression, not encryption - decoded with `tools/lzss_cal.py`, base 0x12C62).

## 0. Plaintext check (done first)
- The DIR image is plaintext C28x code (byte-swapped 16-bit words, base word address 0x80800). It disassembles and decompiles cleanly. [C]
- Only compression (LZSS) is used for the calibration island and a RAM-function record; no encrypted or opaque region was met while decoding sensors. [C]
- Nothing in this write-up touches signatures, ISN, seed/key or the service channel.

## 1. ADC front end [C unless stated]
- 12-bit conversions (every read is masked `& 0xFFF`). ADC descriptor table at flash 0xB7D64: bits[3:0]=pin, [7:4]=SOC, [13:8]=trigger, [15:14]=ADC (A..D), [24:16]=sample window.
  Sample window field = 15 on every channel (the c2000 project also uses 15). Result registers at 0xB00 + 0x20*adc + soc. (function FUN_0008b778 @0x8B778, ISR FUN_0000b291.)
- Per-ADC gain trim: the slow task reads **pin 14 of each ADC (A14,B14,C14,D14)**, low-passes it (y += (x<<10 - y)/64) and expects 0x800 (mid-scale);
  K = 0x800 / clamp(reading, 0x400..0xC00) goes to 0x121E7/0x121EB/0x121EF/0x121F3 (FUN_000ab705 @0xAB705, FUN_000b1afd @0xB1AFD).
  Fast reads use x = min(counts12 * K * 2, 0x0FFFFFFF) = an ADC fraction in Q28 (1.0 = 2^28); K = 0x8000 (ideal) gives counts/4096. [C]  Pin-14 = mid-rail reference is [I].
- Triggers: SOC0 = EPWM3 SOCA (resolver, 80 kHz [I]); SOC1/SOC2 = EPWM4 SOCA / SOCB (current + Udc, two instants per PWM period); SOC3..SOC8 = EPWM2 SOCA (slow channels).
- Channel map (OEM descriptor index -> physical pin): current phase 1 = ADCINA4, current phase 2 = ADCIND2, Udc = ADCINB2, resolver sin = ADCINA0 (SOC0), resolver cos = ADCINB1 (SOC0),
  analogue mux = ADCINB3, HVIL = ADCINA5, current-sensor reference = ADCINA15 and ADCIND15, ADC gain trim = pin 14 of A/B/C/D,
  other slow inputs: ADCIND0, ADCIND1, ADCIND3, ADCINA1, ADCINA2, ADCINA3, ADCINC3, ADCINC4. These pin assignments match the c2000 project's `motoranalogcapture.cpp` (A4, D2, B2, A0, B1, A5, B3). [C]

## 2. Phase-current sensing
### 2.1 Formula (the answer to "A/bit, offset, sign") [C]
Fast ISR FUN_0000b291 (D0-RAM ramfunc, LZSS record copied 0xBC5C2 -> 0xAF88), constants decompiled; slow task FUN_0008b778 @0x8B906/0x8B952 computes the gain:

    x     = ADC fraction (counts12/4096 with gain trim)           ADCINA4 for phase 1, ADCIND2 for phase 2
    xref  = filtered ADC fraction of ADCINA15 (phase 1) / ADCIND15 (phase 2)     3-tap IIR, cal island 0x12E0C
    gain  = 2*A / xref        with A = 0x0DE38E38 / 2^28 = 125/144 = 0.868056     (stored 0x12222 / 0x12224)
    i_pu  = A - gain*x = A * (1 - 2*x/xref)                          (ISR @0xB291, constant 0xDE38E38)
    I[A]  = i_pu * 1800.0                                           (FUN_0000951a @0x951A: UNK_12146 * 1800.0)

So: **full-scale half-span = 1800 * 125/144 = 1562.5 A**, **slope is NEGATIVE** (more positive current = lower ADC reading),
**zero current at x = xref/2** (mid-point of the sensor reference), and the sensor is **ratiometric** (it follows its own reference, not the ADC reference).
- Amps per count = 3125 / (4096 * xref) = 0.7629 / xref A/count. With the nominal xref ~0.9446 [I] that is about **0.807 A per count** (zero near 1935 counts).
- Nominal xref [I]: FUN_000ab705 compares a second filtered reading against 3.1172 V (clamp 1.5586..4.6758 V of "3.3 V x fraction"); the reference validity window is 0.9135..0.9896 (0x0E9D8283..0x0FD54D64). So the pin-15 voltage is about 3.0-3.27 V. That pin 15 is "the current sensor supply/reference" is [I].
- Reference fault: 5 consecutive out-of-window samples set DAT_00012158 bit1 (phase 1) / bit2 (phase 2). [C] (FUN_0008b778 @0x8B8D5-0x8B926.)
- Sensor plausibility window: x outside 0x024D49AD..0x0CEC1E46 (0.1439..0.8076) sets DAT_00012158 bit3 / bit4. [C] That equals roughly +1086 A .. -1109 A for xref 0.9446 [I].
- Zero offset: software averaged at start-up. FUN_000b1f41 @0xB1F41 skips the first 200 ISR ticks, then leaky-averages (off += (in>>12) - (off>>12)) until tick 0x6A3 (1699), then sets DAT_00012158 bit0 (offset valid). Offsets live in 0x1220C / 0x1220E; i = i_pu - offset (DAT_12140/12142). [C]
- Third phase is computed: Ic = -(Ia + Ib) (UNK_0001214A). [C]  Clarke in FUN_0000951a: alpha = Ia, beta = **-0.57735 * (Ia + 2*Ib)** (note the extra minus). [C]
- Sampling instants: ISR alternates two sample sets (SOC1 = ch4/ch7, SOC2 = ch8/ch11) each interrupt (bit0 of 0x1228A toggles), i.e. two samples per PWM period at the EPWM4 SOCA/SOCB points. [C]
- DC-link current: **no DC current sensor is read**; any DC current is derived. [C by exhaustive scan of ADC reads; derivation not traced]
- Over-current / desat: **the DIR (CPU2) image does not configure CMPSS, SPI or any gate driver** (peripheral-page scan: no 0x5C80 CMPSS, no 0x61xx SPI accesses). The hardware trips live in the CPU1 (PMR) image or the gate-driver MCU, which this task did not decode. [C for absence in DIR]
  What DIR does have for current protection: the sensor/reference windows above, filtered i-squared accumulators (FUN_0000b291 tail: coefficients 0x12284..0x12288), and ID 0x1D6 limits (not decoded here).

### 2.2 CAN scale
No phase-current signal is packed in the sensor-related CAN frames I decoded (IDs 0x315, 0x279, 0x256). Engineering/service frames (0x7D5 etc.) were deliberately not analysed. [C]

## 3. DC-link voltage (Udc)
ADCINB2: x = counts12*K*2 (Q28 fraction); DAT_000120DA = x * 0x13501253 / 2^28 (= x * 1.20705); UNK_000120DC = DAT_120DA * 2^-28 * 500.0 (FUN_0000b291 @0xB291). [C]
So **Udc[V] = 603.52 * counts12/4096 = 0.1473 V per count** (**6.787 counts per volt**). [C formula; K ~ 1 is [I]]. Resistor divider ratio ~ 182.9:1 for a 3.3 V full scale [I].

## 4. HVIL current (ADCINA5)
Slow channel, EPWM2 SOCA (descriptor 28) -> DAT_000120DF. Packed into CAN ID **0x279** (DLC 8, descriptor ptr@0xB80AA, pack FUN_0009E878): 8-bit field at bits 20..27, gain 0x00ED3004 (=237.188), add 0, clamp 0..1.075 pu. [C]
=> code = counts12/4096 * 237.188 = **0.05790 code per ADC count**. Whether the code is milliamps is [H]: if it is, 1 count = 0.0579 mA, which is 3.24x smaller than the c2000 project's 0.1875 mA/count (derived from an assumed 4.3 mV/mA). Needs a bench check with a series meter.
(Same frame also carries ADCIND3 as an 8-bit field at bits 12..19, code = f*330 i.e. 10 mV per code; its meaning is [H] unknown.) 0x279 and 0x256 are not in the public Model3CAN.dbc. [C]

## 5. Temperature sensing
### 5.1 How the six sensors get into the chip [C]
One analogue mux (ADCINB3 = descriptor 17), select index 0..5 (index handled by FUN_0008b778: `if (idx==0) ->0x120E0; 1->0x120E2; 2->0x120E3; 3->0x120D0; 4->0x120E4; 5->0x120E1`). Each reading is a 16-bit ADC fraction (counts12 scaled to 0..65535).
Conversion (FUN_000926c1 runtime @0x926C1; same in init FUN_000a2b88 @0xA2B88): raw16<<12 -> **1-D clamped lookup with linear interpolation** FUN_000a4c9c(table, lastIndex, x) -> temperature (pu) -> 2nd-order low-pass.

| Mux idx | raw var | LUT (cal island) | points | scale | result var | where it goes (CAN 0x315) |
|---|---|---|---|---|---|---|
| 0 | 0x120E0 | T4 @0x149A2 (via FUN_b6286) | 38 | 150 C/pu | 0x117CA | page0 byte2 |
| 1 | 0x120E2 | T5 @0x14A3A | 37 | 150 C/pu | 0x117C0 | page1 byte1 |
| 2 | 0x120E3 | T5 @0x14A3A | 37 | 150 C/pu | 0x117C2 | page1 byte2 |
| 3 | 0x120D0 | T3 @0x14906 | 39 | 330 C/pu, offset -50 | 0x117CC | page0 byte1 |
| 4 | 0x120E4 | T1 @0x14796 | 53 | 200 C/pu | 0x117D0 | (read by FUN_a81ad; not on 0x315) |
| 5 | 0x120E1 | T2 @0x1486A | 39 | 150 C/pu | 0x117CE | page1 byte4 |

Table format: array of {x, y} int32 pairs, x = ADC fraction Q28 (1.0 = 0x10000000), y = temperature in per-unit with the scale above (T = y*scale; T3: T = y*330 - 50). Spacing is exactly 5 C between points.
T2 and T3 are the same curve (x identical, -40..150 C). T4/T5 are the same curve (T4 has one extra end point x=1.0 -> -41 C). T1 is a different, hot-range sensor (-40..220 C).
The numbers below are 12-bit counts (x/2^28*4096) at 5 C steps, from the project-format generator `CONTRIB_c2000_M3Y/scripts/gen_tables.py`:

- Curve A (T4/T5), -40..140 C: 4023 3995 3957 3908 3845 3766 3669 3552 **3414(0C)** 3255 3075 2879 2668 2449(25C) 2227 2006 1793 1590 1401 1229 1072 934 811 703 609 528 457 397 345 300 261 228 199 174 146 122 98
- Curve B (T2/T3), -40..150 C: 4013 3982 3941 3888 3822 3739 3638 3517 **3375(0C)** 3213 3032 2836 2628 2412(25C) 2195 1981 1775 1580 1398 1233 1083 949 830 726 634 554 485 425 373 328 289 255 225 200 177 158 141 126 113
- Curve HOT (T1), -40..220 C: 4085 4081 4075 4067 4057 4043 4025 4002 3973 3936 3891 3836 3769 3690(25C) 3597 3490 3368 3232 3082 2921 2750 2572 2391 2209 2029 1854 1685 1526 1377 1238 1112 996 891 796 712 635 568 508 454 407 364 327 294 264 238 215 194 176 159 145 132 120 109
Full-resolution tables (Q28 x,y) are in `CONTRIB_c2000_M3Y/data/oem_ntc_luts.csv`.

**Plain-terms (NTC):** an NTC is a resistor whose resistance falls as it warms. Each sensor sits in a voltage divider with a fixed pull-up, so the ADC sees a voltage that *falls* as temperature *rises*
(cold = near full scale, hot = near zero; the tables run from x~0.98 at -40 C to x~0.03 at 150 C). The firmware never computes resistance; it stores "ADC fraction -> temperature" pairs 5 C apart and joins the dots in a straight line.
The big hex numbers (e.g. 0x0DE38E38) are just fixed-point decimals: divide by 2^28 (268,435,456) to get the real value. "pu" means "per-unit": multiply by the stated scale (150, 200 or 330) to get degrees C.
From the curves, assuming a plain pull-up divider [I]: at 25 C the sensor-to-pull-up resistance ratio is about 1.49 (A), 1.43 (B) and 9.1 (HOT); the effective NTC beta is about 3950-4000 K for A/B between 25 and 90 C and 4100-4500 K for HOT.

### 5.2 Unavailable / open-circuit handling [C unless noted]
- The lookup clamps: an ADC fraction below the first x returns y[0] (hot end: 150 C for A/B, 220 C for HOT), above the last x returns y[last] (-40 C). So an **open sensor reads -40 C, a shorted sensor reads hottest-end temperature**; there is no separate "open" flag on these six channels. (FUN_000a4c9c @0xA4C9C)
- Outputs are clamped to the table top before filtering: T1 <= 1.1 pu (220 C) and T5 <= 0.9333 pu (140 C). [C: FUN_000926c1]
- CAN: each temperature byte = clamp(T)+40 (DBC offset -40), clamp -40..215 C. Page 2 of 0x315 (FUN_000b649d) is a not-available page: bytes 2..5 = 0xFFFF fill. [C]
- Reference rail check: the slow rail reading (ADCIND0 / ADCINA2, 3.1172 V nominal, clamp 1.5586..4.6758 V) normalises the two analogue inputs ADCIND1 / ADCINA3 (ratio 3.1172/(3.3*x)) (FUN_000ab705 @0xAB705, FUN_0008b778). Window checks on those two inputs (FUN_000a25f7 @0xA25F7): D1 0.134..0.893 and A3 0.059..0.450 of full scale, |D1/2 - A3| <= 0.0078. These are a redundant ratio-2 pair of unknown identity [H] (candidate: HVIL / interlock-type signal).

### 5.3 Filters [C]
Bilinear first-order low-pass y = b*x + b*x_prev + a*y_prev: curves A/B/HOT path b=0.020517, a=0.958966 (cal 0x12E2A..); T5 path b=0.245237, a=0.509525 (0x12E0C); a third at b=0.015466, a=0.969067 (0x12E36). Call period of the temperature task is not extracted, so cut-off Hz is [H] (omega*T = 0.042 rad for the slow one).

### 5.4 Derate / fault thresholds [C values, [H] meaning]
Piece-wise tables used by FUN_0008a192 @0x8A192 (x = temperature pu, y = derate factor, 1.0 = 0x10000000), CSV in `data/oem_derate_tables.csv`:
- 0x1502C (input 0x117CA, curve-A idx0, 150 C/pu): -60C->0.5, -34C->0.5, +2C->0.5, +38C->0.8, +91C->1.0 (factor rises with temperature; low value = restricted). [H] likely a coolant/heat-power factor
- 0x15280 (input 0x117C4): -60C->0.5, -34C->0.5, +23.5C->0.5, +81C->0.8, +110C->1.0
- 0x15294 (input 0x117D2 = stator Rs-based temp, 200 C/pu): -60C->0.5, -34C->0.5, +53C->0.5, +140C->0.8, +160C->1.0
- Flag curves (y >= 0.36364 means OK, below sets a bit in 0x117EC): 0x15158 (in 0x116D0): 0.3639 until x=0.8 then falls to 0.0556 at x=0.9333; 0x15170 (0x116D2): to 0.0056 at x=0.8933; 0x15188 (0x116D4): to 0.0556 at x=1.0; 0x15140 (0x116D6): 0.3639 until 0.6483, 0.0556 at 0.7467; flash 0xB83A6 (in 0x117C8): 0.3639@0.6333, 0.1111@0.7, 0.0556@0.7667; flash 0xB85C2 (0x117D4): 0.3639@0.7333, 0.0556@0.8; 0x15776/0x15736: 0.1689@0.7333 -> 0.0169@0.8667.
  Threshold constant 0x05D27D27 = 0.36364 (FUN_0008a192). Which physical sensors feed 0x116D0..0x116DC is not resolved [H]; if they use the 150 C/pu scale the roll-off starts near 120 C (0x15158) / 97 C (0x15140).

### 5.5 CAN 0x315 (DLC 8, five pages; descriptor table 0xB8070..0xB8084) [C]
Byte0 low 3 bits = page number, bits 3-4 = flags (DAT_1158A) on page 0. Temperature byte = clamp(T)+40.
- Page 0 (FUN_0009B816): byte1 = 0x117CC (curve B/T3), byte2 = 0x117CA (curve A/T4), byte3 = 0x117D2 (Rs-based stator estimate, 200 C/pu+40), byte4 = 0x117C8, byte5 = 0x117C4 (both 150 C/pu+40), byte6 = 0x117EE and byte7 = 0x117F0 (x250 -> 0.4 % per LSB, derate factors).
- Page 1 (FUN_000A8D12): byte1 = 0x117C0, byte2 = 0x117C2, byte4 = 0x117CE (all 150 C/pu+40). Page 2 (FUN_000B649D): not-available fill. Page 4 (FUN_000ACDDC) carries 0x116E4/0x116E6/0x116CE. Page 3 (@0xB0C7D) not decoded.
- The community DBC names these bytes PCB/Inverter/Stator/Capbank/Heatsink, but the firmware's byte0 is a page counter and byte5 is a temperature, so the DBC byte naming is **[H] questionable**. Physical identity of each mux index is [H]; the stator value on the bus is most likely the Rs-based estimate (0x117D2).

## 6. Resolver angle, for the FOC project [C code, [I] meaning]
FUN_0000b51f @0xB51F: theta = -(theta_res - theta_offset(0x115EC if enabled)) + speed*delay*948.3676 (delay in EPWM2 ticks, period 10000), wrapped; electrical angle = wrap(theta * 6.0 * 0.5) * 2*pi (DAT_0001291E). So the code multiplies the resolver angle by **3.0**. Read as motor pole pairs 6 times a 0.5 resolver ratio, or 3 pole pairs [H]; earlier "pole pairs not proven" is therefore partly resolved (factor 3.0 per resolver revolution is [C]). Resolver excitation EPWM2 10 kHz, sampling EPWM3 [I]; CLA program is the demodulator (existing notes).

## 7. Not done / honest gaps
- Gate-driver (PM_PCBA MCUs), TLF35584 PMIC set-up, CMPSS/desat trip levels: not in DIR; CPU1 PMR and gate-driver images not decoded here.
- DC-link current scale and over-current trip current: not present in DIR.
- Physical sensor names for mux indices and for ADCIND0/1/3, ADCINA1/2/3, ADCINC3/4: not provable from code.
- Correction to the published findings: "0x5D5 = FUN_a0e13" looks wrong (0x5D5 is not in the DIR TX table; FUN_a0e13 packs a 13-bit + 11-bit field) - treat as unresolved.
