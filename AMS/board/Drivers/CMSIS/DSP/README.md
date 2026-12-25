# CMSIS-DSP, only what a 2048 point real FFT needs

From https://github.com/ARM-software/CMSIS-DSP, commit
6c27d38bd524ad829e20b2f95d6e792bea6b9b52, Apache-2.0 (`LICENSE`). The files are
unchanged. `Source/arm_common_tables_2048.c` holds three unchanged tables out of
`arm_common_tables.c`. Used by `AMS/logic/current/noise_spectrum.c`.
