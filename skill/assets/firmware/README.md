# Firmware

Created 2026-12-30. Sources for the firmware test bench (`scripts/open3dbuilds/firmware.py`).

| File | What it is |
| --- | --- |
| `t3_hal.h` | Arduino-style hardware layer in one header: pins, touch, dial, buzzer, 240 × 160 display, 5 × 7 font, host runner |
| `starter_gadget.c` | Starter firmware of the T3 Pocket Controller with the pages `CONTROL`, `IO TEST` and `POWER` |
