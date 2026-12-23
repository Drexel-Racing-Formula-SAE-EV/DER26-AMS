# Attribution

This is team firmware and includes third-party/vendor code. The repository should not be represented as a sole-author codebase.

**Mahad Faisal** wrote most of the current application code (2026): about 93% of its code lines at release r18. That covers the estimators, power limits, fault handling, supervision, CAN, diagnostics and firmware updates.

**Cole Bardin** and **Brendan Hoag** wrote the first DER AMS that it grew from. Much of the ADBMS2950 driver and most of the shared ADBMS tables are still theirs.

First versions of single files came from **Justin Nguyen** (current sensor), **Cassius Garcia** (fans), **Logan Sauerwald** (charger) and **Ian Kennedy** (error task).

File headers list the latest author first: "current implementation" where they wrote most of the file, "2026 changes" where they did not. Whoever wrote the first version is named below.

Counted with `git blame -w -M -C -C` on `wheels-up-60s`, December 23, 2026, leaving out comments, blank lines and CubeMX-generated files. The charger and error task drafts came in through Mahad's first commit, so git shows them under his name. They are counted for Logan and Ian here. File history remains the source of truth for detailed authorship.

Vendor/generated components include STMicroelectronics STM32 HAL/CMSIS/device support and FreeRTOS/CMSIS-RTOS middleware. Their upstream license and copyright notices remain authoritative.
