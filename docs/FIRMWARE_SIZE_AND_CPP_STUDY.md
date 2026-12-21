# AMS60 firmware size and C++ study

## Decision

Keep the current firmware in C and simplify it around the boundaries already visible in the charger build. Use C++ selectively if a small pilot demonstrates a better interface or clearer cleanup with comparable target code and stack usage. The current image has substantial flash headroom, so favor clearer ownership, fewer live service paths, and better test isolation over a source-language migration.

## Baseline

Measurements use the current symbolized Release ELFs from Arm GNU Toolchain 15.3.Rel1. Physical line counts include comments and blank lines and count C, C++ and assembly source, headers and includes. Generated build output is excluded. Core includes board-generated and startup code.

| Area | Physical lines | What the count represents |
|---|---:|---|
| AMS Core | 65,845 | Target application, board glue, headers and startup |
| STM32 HAL and CMSIS | 145,608 | Bundled drivers and device headers |
| FreeRTOS and CMSIS-RTOS middleware | 29,300 | Bundled kernel, port and adapter |
| AMS host tests | 26,081 | Host-side source only |
| CLI task | 8,051 | Part of Core |
| ADBMS6830 driver | 8,647 | Part of Core |
| ADBMS2950 driver | 3,465 | Part of Core |
| CAN task and CAN driver | 5,770 | Part of Core |

The bundled driver and middleware trees hold about 73% of the physical lines in Core plus those two vendor trees. The five application files at the bottom of the table account for about 39% of Core. Keep the vendor layers pinned and exclude them from authored-code cleanup targets. Host tests have a separate maintenance cost and do not contribute to the target image.

| Release | SPI transport | Flat flash image | Linked RAM reservations | Symbolized ELF on disk |
|---|---|---:|---:|---:|
| Profile 4 | DMA | 239,256 B | 178,936 B | 4,106,960 B |
| Profile 6 | Polling | 239,544 B | 177,792 B | 4,095,552 B |

The flat images each use about 11.4% of the configured 2 MiB flash. RAM reservations sum initialized data, zero-initialized data, retained sections, reserved heap/stack space and any allocated DMA data. They are roughly 34% of the configured 512 KiB total across RAM regions. These figures describe linker allocations. Establish runtime stack and heap margins from the existing RTOS diagnostics. Keep the symbolized ELF with crash evidence.

Local references include [the linker script](../AMS/STM32F767ZITX_FLASH.ld), [the headless build](../ci/stm32/build_ams_headless_gcc.sh) and the [Profile 4](../AMS/build/Release.YsPGRO/BUILD_PROVENANCE.txt) and [Profile 6](../AMS/build/Release.1gZq6j/BUILD_PROVENANCE.txt) manifests. The target memory configuration agrees with [ST's STM32F767ZI product data](https://www.st.com/en/microcontrollers-microprocessors/stm32f767zi.html).

## Where to cut

| Priority | Scope | Action and evidence |
|---|---|---|
| 1 | CLI and disabled APM | Retire the one-SMB `spi cstream` from the four-SMB charger image. Keep passive host logging and treat the active `csoak` as a separate diagnostic. Move APM-only CLI code behind the existing feature gate and trace remaining APM references. The Profile 4 map still attributes about 4.0 KiB of linked flash and 2.0 KiB of RAM to the ADBMS2950 object. It retains symbols for debug access and primary sampling. Verify which callers retain them before removing the dependencies. Moving a file alone does not reduce linked size. |
| 2 | CLI formatting and staging | Split the detailed SPI report from live operations. Use bounded field snapshots for passive telemetry, render after unlock, and retain explicit truncation for full reports. A 16,384-byte staging buffer accounts for over half of the CLI object's roughly 28.3 KiB of mapped RAM. Measure maximum assembled report size by command before changing its storage. The CLI object accounts for about 39.5 KiB of linked executable input, before attributing pooled strings. |
| 3 | ADBMS6830 driver | Extract register packing/decoding and bring-up diagnostics first. Keep raw I/O, PEC, counter tracking, wake/session ownership, and restoration ordering together until each extraction has byte-for-byte host coverage. Turn repetitive register-group handling into small tables only where address order, response validity and retry semantics match. Use the existing bounded-I/O and ADBMS contract checks and measure acquired scan time before and after. |
| 4 | Profile and CAN boundaries | The local charger project accepts Profiles 4 and 6 and disables mission CAN, APM and fan control. Separate charger and vehicle wiring at explicit compile-time entry points and move supported hardware capabilities out of repeated command handlers. Confirm a profile is maintained before deleting its shared implementation. Retain the real ECU–AMS contract for the vehicle build. |
| 5 | Shared application state | `app_data_t` is 70,128 bytes in the Profile 4 ELF. DWARF attributes 23,064 bytes to `board`, 20,720 to `acc`, and 2,712 to the double-buffered measurement store. Move ownership one group at a time, beginning with read-only diagnostics. Reuse the published measurement generation. Require a lifetime and concurrency analysis before merging or removing existing consumer scratch buffers. |
| 6 | Heap and task stacks | A 32 KiB FreeRTOS heap is linked, alongside several 6 KiB static task stacks. Collect the minimum free heap and stack high-water marks while acquisition, report floods, STOP and fault capture run together. The project already reports these through `rtos`. Use those measurements and call-chain stack analysis before adjusting limits. |

Map values count retained input-section contributions. GNU ld pooled roughly 42.6 KiB of strings into the first mergeable input section, which happened to come from `app.c`. Attribute that string pool to the image as a whole.

The control paths worth preserving through every cut are the supervisor's fail-low decision, STOP cancellation and inhibit, strict `cfgchk`, open-wire restoration and freshness, current and temperature authority, and retained crash evidence. Build both profiles, keep the host policy checks, and exercise the UART and acquisition on the isolated Profile 4 fixture before calling a change qualified.

Relevant source includes the [CLI task](../AMS/Core/Src/tasks/cli_task.c), [ADBMS6830 driver](../AMS/Core/Src/ext_drivers/adbms6830.c), [charger build constraints](../AMS/Core/Inc/ams_charger_project.h), [application state](../AMS/Core/Inc/app.h), and [RTOS measurements](../AMS/Core/Src/ext_drivers/ams_rtos_diag.c).

## C versus C++ on this target

| Choice | Gain | Cost in this repository |
|---|---|---|
| Refactor in C | Fastest way to remove dead diagnostics and move whole responsibilities behind feature boundaries. A single C cleanup exit, immutable tables, and explicit result types cover most existing issues. | Optional compile-time type separation and scope-based resource cleanup need explicit patterns. |
| Add a small C++17 module | Scoped cleanup can make early returns safe by construction. `enum class` and fixed-size types can separate IDs, units and outcomes. Compile-time tables can validate supported commands without a runtime registry. | Requires mixed C/C++ build, a small C ABI boundary, and a policy for runtime features. ABI, stack, timing and debugging still need verification. |
| Convert the target broadly | A consistent language can help across newly designed modules if the team uses it well. | Touches the startup/interrupt boundary, tests that include C implementation files directly, build gates that scan C source, and many timing-sensitive driver paths. Existing line, memory and timing measurements provide little justification for that churn. |

### Measurements and compatibility

- Arm GNU GCC and G++ built matching acquire/work/release functions for Cortex-M7 Thumb with the existing hard-float target flags and `-Os`. The C version used a single cleanup path. The C++17 version used a noncopyable scoped destructor, `-fno-exceptions` and `-fno-rtti`. Both produced **42 identical machine-code bytes**, reported **16 bytes of static stack**, and referenced only the same three external functions. This is one compile-only probe for a small resource-lifetime pattern.
- The real `app.h`, `ext_drivers/cli.h` and `measurement/ams_measurement.h` passed a standalone C++17 include check with the Profile 4 definitions. Individual headers parsing successfully leaves API linkage and implementation compatibility to be verified. Several estimator/measurement interfaces already use C-linkage guards. 
- This board's startup calls `__libc_init_array`, and the linker retains its init sections. A mixed build can use that mechanism, but a first module should use constant initialization and avoid work at global initialization. Keep C linkage explicit at exported APIs, avoid exceptions, RTTI and dynamic allocation in the pilot, and audit for new guards, constructors, allocator and unwind dependencies in the map. Keep the HAL, FreeRTOS port, interrupts, flash layouts and serialized records in their current C interfaces.
- The [GCC 15.3 C++ dialect options](https://gcc.gnu.org/onlinedocs/gcc-15.3.0/gcc/C_002b_002b-Dialect-Options.html) describe limitations of mixing RTTI modes and the concurrency implications of local static guards. The [Arm C++ ABI](https://github.com/ARM-software/abi-aa/blob/main/cppabi32/cppabi32.rst) specifies those guard and C++ runtime conventions. Keep thread-safe statics enabled if code actually relies on them.

A useful pilot would be a fixed-size CLI parser or report helper with a small C API and existing host fixtures. If testing a scoped guard, use the same lock admission, release point and timing as the C implementation. Compare before and after with the same flags and profile. Accept the pilot only if it simplifies call sites, passes existing behavior tests, and has comparable section sizes, stack use and command timing.

## Compiler optimization experiment

LTO is a separate experiment that works with the existing C code. Both baseline builds already use `-Os`, function/data sections, linker garbage collection and nano specs. The [GCC 15.3 optimization guide](https://gcc.gnu.org/onlinedocs/gcc-15.3.0/gcc/Optimize-Options.html) documents enabling LTO at compilation and link time.

| Profile 4 DMA variant | Flat flash image | Linked RAM reservations | Result |
|---|---:|---:|---|
| Existing Release | 239,256 B | 178,936 B | Baseline |
| LTO applied to all C objects | — | — | FreeRTOS ARM_CM7/r0p1 port failed assembly with literal-load offsets out of range in `prvPortStartFirstTask` and `vPortEnableVFP` |
| Mixed LTO | 222,564 B | 178,608 B | Linked. Retained the baseline non-LTO FreeRTOS port, STM32 IRQ glue, and AMS safety objects |

Leaving the FreeRTOS port out of LTO was enough to get past the assembler error. The next link then failed to resolve two symbols referenced from inline exception assembly. Using the three baseline objects as a group kept the assembly boundary intact in the mixed build. The resulting flat image was **16,692 bytes smaller, about 7.0%**, with 328 fewer bytes of linked RAM reservations. The map and symbol table retained `HardFault_Handler`, `ams_exception_stack`, `ams_safety_exception_panic` and `DMA2_Stream6_IRQHandler`. `addr2line` resolved the HardFault entry to its C source. This was a temporary Profile 4 experiment with no boot, HIL or timing qualification. The production build script and sources were untouched.

Reproduction used the headless Profile 4 Release build with `-flto` added to C compilation and `-Os -flto` at link time. The mixed link used the same linker script, hard-float flags, nano specs and section collection. Its inputs were those experimental objects with the stated three replacements from the baseline. Run different LTO links against separate object copies on Windows because the linker plugin writes temporary files beside its inputs.

For a later hardware comparison, capture the phase timing already published by acquisition, scan deadline misses, UART response latency under load, task stack minima, and panic symbolization. Keep optimization flags, SPI transport and profile recorded alongside the exact ELF. Source organization, binary footprint and real-time behavior should be evaluated independently.
