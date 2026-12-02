# Current source status — v0.5.60

Updated: 2026-12-01. Standalone 60S6P charger, 4 SMBs, 60 direct C-channel voltage groups and 96 temperatures; 250 kbps CAN, 249.6 V / 10 A. Based on v0.5.58 60S with the newer vehicle r11 acquisition and timing improvements retained. Temperature pull-ups remain validated (team confirmation).

The charge-mode current policy applies charge thresholds in either direction. Valid hardware OV indications latch a hard voltage fault. Profile 6 requires a successful C-path open-wire diagnostic in inhibited START, followed by a normal fresh voltage scan; the authorization expires after 60 s before entry and is invalidated on stop or blocking monitor lifecycle faults. Profile 4 remains compile-inhibited. Bit 3 remains a conservative inhibit pending charger/AIR bench verification; bit 4 is decoded separately from local RX timeout. Voltage/current comparison diagnostics are not automatic trip thresholds.

Persistent `chargerpower off` shares the existing STOP bypass. Supervisor, command construction and final CAN load enforce complete voltage scan freshness (existing 2,500 ms limit) and CHARGE-mode current sample freshness (100 ms).

See [AMS README](../AMS/README.md) and [validation evidence](../AMS/validation/README.md). The supported host CI and host syntax checks passed; ARM compilation, hardware open-wire validation, charger sequencing/timeout verification and HV operation have not been performed. The older vehicle-only test targets are retained as legacy fixtures, not release gates. See [historical status](STATUS-v0.5.30-historical.md) for prior vehicle design context.
