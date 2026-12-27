# Bundled FreeRTOS

`AMS/board/Middlewares/Third_Party/FreeRTOS/Source` is FreeRTOS 11.3.1, unedited:

| Files | From |
|---|---|
| Kernel, `ARM_CM7/r0p1` port, `heap_4.c`, CMSIS-RTOS2 wrapper | [ST's stm32_mw_freertos](https://github.com/STMicroelectronics/stm32_mw_freertos), tag `v11.3.1_20261016`, commit `b2acad4f` |
| `cmsis_os2.h` 2.3.0 | [ARM's CMSIS_6](https://github.com/ARM-software/CMSIS_6), commit `840f74e1` |

DER26-ECU has the same files, and from the same source the port with memory protection (`ARM_CM4_MPU`, `mpu_wrappers_v2.c`) for one bench build. A change to any of them fails CI, because the whole folder is pinned to

`SHA-256 40d3f9a40874f2fa22ad904b29fafdb82b66f2a47b480b15c07fe132e09e4a91`

It is calculated over every file in sorted order, with its path and its bytes. Check it with:

```sh
python3 AMS/host_tests/tools/check_freertos_provenance.py
```

An update of the kernel changes the hash and both version numbers in that script, in the same PR. Settings belong in `AMS/board/Core/Inc/FreeRTOSConfig.h`, never in these files.

Until December 2026 this was FreeRTOS 10.2 with one edit in `port.c` for the interrupt timing. The kernel now has hooks for it (`traceISR_ENTER` and others).

**`portYIELD_FROM_ISR()` also reports the end of an interrupt.** A handler that calls it must call it on every path, and must not call `ams_perf_irq_exit()` as well.
