# aj_sr04m (vendored)

Source: https://components.espressif.com/components/cyrilb1531/aj_sr04m
Upstream git: https://github.com/CyrilB1531/aj_sr04m , tag v0.3.0,
commit b0982ccb0a0c3dcf7d3ddbdf0128d3b94dca6b84 (Aug 2026).
Author: Cyril Brunet. License: MIT (see LICENSE, kept unchanged).

Used by the tank node fix3 RMT diagnostic build (Mode 1, TRIG GPIO6, ECHO GPIO7).

## Local changes

1. Layout: `src/*.c` unchanged in place; `include/aj_sr04m.h` plus the upstream
   `priv_include/*.h` all copied into `include/` so PlatformIO finds them, and so
   the tank firmware can read the raw RMT symbols (`aj_sr04m_sensor_t`).
2. `src/aj_sr04m.c`: Mode 1 TRIG width is a macro `AJ_SR04M_MODE1_TRIGGER_US`
   (default 15 us, upstream value). The tank build sets 20 us.
3. Kconfig is not run under Arduino/PlatformIO. The needed `CONFIG_AJ_SR04M_*`
   values are given as build flags in `firmware/tank-node/platformio.ini`.
   Upstream `Kconfig`, `CMakeLists.txt`, `idf_component.yml`, tests and examples
   are not copied.
