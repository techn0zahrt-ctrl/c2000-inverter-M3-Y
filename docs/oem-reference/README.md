# OEM-derived reference values (Tesla M3/Y drive unit)

Static analysis of legally-owned OEM drive-unit firmware (plaintext CPU2 image only). Nothing here touches locked/encrypted regions.
Every value is tagged [C] confirmed-from-code / [I] inferred / [H] hypothesis (bench validation needed).

- `REFERENCE.md` - values with function/address evidence, mapped to this project's files, plus a bench checklist.
- `REFERENCE_CPU1.md` - DI-CPU1 / PM_PCBA findings: over-current EPWM trip-zone, gate-driver (STGAP1AS on SPI-B of the power-module MCU), PMIC status, DC-link current, bench checklist. (Its `patches/05..`/`06..` references correspond to the comment-only changes in `pwmdriver.cpp` and `gatedriver.cpp`.)
- `M3DU_CURRENT_TEMP_SENSORS.md` - fuller plain-language write-up.
- `data/oem_ntc_luts.csv`, `data/oem_derate_tables.csv` - full-resolution tables.
- `scripts/gen_tables.py` - provenance script that produced the tables.
