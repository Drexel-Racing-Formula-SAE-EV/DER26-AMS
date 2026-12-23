# Opus review request for the AMS60 SPI6 redesign

Please review the [SPI6 redesign plan](../AMS_SPI6_REDESIGN_PLAN.md) against the AMS60-r3 source, bench logs, and exact-device references. We want your independent judgment on whether to stop at an AMS-owned SPI transport wrapping the working backend or replace the remaining STM32 HAL short-transfer and startup paths as well. This request is for a design and evidence review.

## Context

- STM32F767 AMS, four SMBs, 60 monitored series groups and 96 temperatures. The tested Profile 4 LV image keeps BMS_OK inhibited and uses the primary C measurement path on the Rev5 fixture. Profile 6 is the supervised charge image. Its default is still polling in the headless build. Profile 4 DMA results cover one fixture, profile and firmware lineage.
- Existing SPI6 runtime traffic can use a project DMA backend. It programs the peripheral and DMA registers, maintains cache-coherent SRAM buffers, and uses a static semaphore for IRQ completion. It also checks/updates a HAL handle and uses HAL polling for short and pre-kernel requests. Board initialization still calls HAL. The ADBMS driver directly switches SPI speed for STCOMM and controls chip select.
- The proposed boundary preserves device-level wake/session rules, PEC, command counters, config verification and write/restore sequencing. The STM32 backend would own the registers, CS implementation, clocks, transfer completion and recovery. Another MCU could then implement the transport contract with its own backend.
- Keep the scope on SPI6 and the ADBMS users of that bus. Include ADBMS2950 or other callers where they actually share SPI6. Keep charger and protection policy, hardware mapping, thresholds, and release authority in their existing owners.

## Data to inspect

| Observation | Evidence |
|---|---|
| A polling failure capture contains 22 timeout observations for 36-byte requests across 21 sequence IDs. It establishes a failure signature. A matched rate denominator and paired DMA run are still needed. | [Raw capture](../../AMS/build/Release.ch1dMg/SPI_FRAME_FAILURES.jsonl) |
| The later Profile 4 run shows DMA start/completion `30949/30949`, errors/timeouts `0/0`, polling count `12498`, and quarantine `0`. The same log shows last/max scan `30/75 ms`, `100 ms` interval and zero misses. | [Extended bench log](../../AMS/build/Release.I7LDzO/BENCH_EXTENDED_20261204T021827Z.log) · [Build provenance](../../AMS/build/Release.I7LDzO/BUILD_PROVENANCE.txt) · [Artifact checksums](../../AMS/build/Release.I7LDzO/SHA256SUMS.txt) |
| Five consecutive earlier software resets passed with full voltage coverage. Once the first temperature sweep was complete, 103 polls over 82 seconds each reported full temperature coverage. | [Bench release record](../bench/evidence/BENCH_PROFILE4_RELEASE.md) |
| The previously failing discharge-timer readback passed after a guarded Profile 4 fix, with a successful strict check at 279 seconds in the recorded follow-up. | [CFGB follow-up](../../AMS/build/Release.ZNEwRC/CFGB_VERIFICATION.log) |
| The historical fixture reported the known Rev5 S-input issue and implausible DHAB input. The transport review should distinguish these from transport regressions. | [Bench release record](../bench/evidence/BENCH_PROFILE4_RELEASE.md) · [Extended preflight](../../AMS/build/Release.I7LDzO/EXTENDED_PREFLIGHT.log) |

The extended run's source input hash starts `f8e4801c32ba8104`. The working source may be ahead of the logged image. Check the full build identity before making claims about the current target. The raw logs under `AMS/build` are ignored artifacts. If your copy lacks one, state exactly which claims you can verify from source and which require the missing log.

## Source starting points

- [STM32 DMA transport and fallback](../../AMS/Core/Src/ext_drivers/ams_spi6_transport.c#L71) · [Public transport header](../../AMS/Core/Inc/ext_drivers/ams_spi6_transport.h)
- [ADBMS6830 STCOMM speed handling](../../AMS/Core/Src/ext_drivers/adbms6830.c#L4335) · [ADBMS2950 transfer](../../AMS/Core/Src/ext_drivers/adbms2950.c#L3203)
- [SPI integration and mutex](../../AMS/Core/Src/app.c#L418) · [SPI6 startup](../../AMS/Core/Src/main.c#L411) · [DMA IRQ entry](../../AMS/Core/Src/stm32f7xx_it.c#L336) · [Dedicated DMA SRAM](../../AMS/STM32F767ZITX_FLASH.ld#L46)
- [Current DMA host test](../../AMS/host_tests/production/spi6_dma_test.c) · [Build profile flags](../../AMS/Core/Inc/ams_build_profile.h#L149) · [Headless build defaults](../../ci/stm32/build_ams_headless_gcc.sh)
- [STM32 reference manual RM0410](https://www.st.com/resource/en/reference_manual/rm0410-stm32f7-series.pdf) · [STM32F7 device errata listing](https://www.st.com/en/microcontrollers-microprocessors/stm32f7-series/documentation.html) · [ADBMS6830 documentation](https://www.analog.com/en/products/adbms6830.html)

## Questions to challenge

1. **Ownership and scope.** Which entry points can touch SPI6 or its physical CS outside the proposed backend? Trace normal acquisition, initial configuration, wake, held-CS multi-segment reads, STCOMM, recovery, CLI scope or pin service, and ADBMS2950 where configured. Identify the smallest scope that really gives us one owner.
2. **Boundary design.** Does the proposed API preserve physical CS edges, timing profile, held-CS behavior, and command-counter semantics without putting STM32 types back into the protocol driver? Show a concrete call path that would fit poorly, if you find one.
3. **Timing and IRQ races.** Check the current timeout arithmetic, pre-kernel fallback, boot wake, masked-interrupt behavior, duplicate/split/late completion, TX/RX ordering, semaphore drain, polling FIFO handling, and teardown. Identify which issues are demonstrable in existing code and which are hypotheses needing a test. Cite the applicable manual section and silicon revision for register-level claims.
4. **Failures and retries.** Check that ambiguous writes cannot replay, that partial receive data stays invalid, and that a failed teardown or rate restore cannot leave the next transaction on an unsafe bus state. Review the proposed quarantine and reset scope against existing DMA ownership.
5. **What to keep versus replace.** Give a recommendation for each of HAL initialization, HAL short polling, custom DMA, STM32 GPIO/CS, and STCOMM clock changes. If you recommend a custom path, say exactly what measurable behavior or ownership improvement justifies it. If an adapter alone is enough, say which path should stay as the reference and why.
6. **Evidence and gates.** Challenge the comparison design. Are the 36-byte failures and DMA results paired tightly enough to infer anything beyond the recorded runs? What do we need to measure on the fixture? Specify minimum checks before Profile 4 promotion and the extra evidence needed for a Profile 6 decision. Propose tests for any uncovered failures.

## Requested response

Start with your recommended design and highest-priority finding. For each actionable finding, give priority, exact file and line or log anchor, the failure mechanism, a proposed change, and one regression test or measurement. Classify claims as **verified in source**, **observed on the fixture**, or **hypothesis**. Call out blockers for phase 1 separately from items that matter only before replacing HAL or enabling DMA in Profile 6. End with the smallest implementation sequence you would approve.
