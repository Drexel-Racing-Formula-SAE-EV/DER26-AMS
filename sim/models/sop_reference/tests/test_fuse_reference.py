# Author: Mahad Faisal* (2026)
"""Independent Python/C differential checks for the EAC14-80 observer."""

from __future__ import annotations

import ctypes
import math
import random
import subprocess
import tempfile
import unittest
from pathlib import Path

from test_reference import CConfig


ROOT = Path(__file__).resolve().parents[4]
AMS = ROOT / "AMS"
HORIZONS = (0.1, 1.0, 10.0, 30.0)


class FuseConfig(ctypes.Structure):
    _fields_ = [
        ("rated_current_a", ctypes.c_float),
        ("curve_time_fraction", ctypes.c_float),
        ("cooling_time_constant_s", ctypes.c_float),
        ("initialization_soak_s", ctypes.c_float),
        ("quiescent_current_a", ctypes.c_float),
        ("fuse_temperature_margin_c", ctypes.c_float),
        ("minimum_temperature_derating", ctypes.c_float),
        ("maximum_state_multiple", ctypes.c_float),
        ("low_current_fit_scale_s", ctypes.c_float),
        ("low_current_fit_exponent", ctypes.c_float),
        ("maximum_curve_time_s", ctypes.c_float),
        ("minimum_curve_time_s", ctypes.c_float),
    ]


class FuseState(ctypes.Structure):
    _fields_ = [
        ("thermal_utilization", ctypes.c_float),
        ("quiescent_time_s", ctypes.c_float),
        ("update_count", ctypes.c_uint32),
        ("invalid_count", ctypes.c_uint32),
        ("thermal_state_initialized", ctypes.c_uint8),
        ("budget_exhausted", ctypes.c_uint8),
        ("initial_state_conservative", ctypes.c_uint8),
    ]


class FuseInput(ctypes.Structure):
    _fields_ = [
        ("pack_current_a", ctypes.c_float),
        ("current_uncertainty_a", ctypes.c_float),
        ("temperature_proxy_c", ctypes.c_float),
        ("elapsed_s", ctypes.c_float),
        ("measurement_valid", ctypes.c_uint8),
        ("current_calibrated", ctypes.c_uint8),
        ("current_polarity_validated", ctypes.c_uint8),
        ("temperature_measured_at_fuse", ctypes.c_uint8),
        ("model_validated", ctypes.c_uint8),
    ]


class FuseResult(ctypes.Structure):
    _fields_ = [
        ("utilization", ctypes.c_float),
        ("remaining_utilization", ctypes.c_float),
        ("estimated_fuse_temperature_c", ctypes.c_float),
        ("temperature_derating", ctypes.c_float),
        ("continuous_current_a", ctypes.c_float),
        ("effective_current_a", ctypes.c_float),
        ("equivalent_25c_current_a", ctypes.c_float),
        ("typical_melt_time_s", ctypes.c_float),
        ("usable_melt_time_s", ctypes.c_float),
        ("discharge_current_cap_a", ctypes.c_float * 4),
        ("charge_current_cap_a", ctypes.c_float * 4),
        ("reason_flags", ctypes.c_uint16),
        ("valid", ctypes.c_uint8),
        ("authority_valid", ctypes.c_uint8),
        ("budget_exhausted", ctypes.c_uint8),
        ("curve_extrapolated", ctypes.c_uint8),
    ]


# EAC14-80 typical time-current curve, Eaton ELX1308 (January 2026) page 4.
CURVE_A_S = (
    (154.0, 100.0), (168.0, 50.0), (180.9, 30.0), (192.8, 20.0),
    (219.2, 10.0), (249.2, 5.0), (274.9, 3.0), (300.8, 2.0),
    (350.9, 1.0), (411.1, 0.5), (458.9, 0.3), (500.2, 0.2),
    (576.6, 0.1), (652.8, 0.05), (705.8, 0.03), (752.5, 0.02),
    (800.0, 0.01253125), (850.0, 0.01078),
)
# Same page, ambient temperature against rating.
DERATING_C = ((-40.0, 1.15), (0.0, 1.06), (25.0, 1.00), (40.0, 0.97),
              (60.0, 0.93), (80.0, 0.89), (100.0, 0.85), (125.0, 0.80))


def interpolate(x: float, x0: float, y0: float,
                x1: float, y1: float) -> float:
    fraction = min(1.0, max(0.0, (x - x0) / (x1 - x0)))
    return y0 + fraction * (y1 - y0)


def temperature_derating(temp_c: float, minimum: float) -> float:
    value = DERATING_C[0][1] if temp_c <= DERATING_C[0][0] else DERATING_C[-1][1]
    for (t0, f0), (t1, f1) in zip(DERATING_C, DERATING_C[1:]):
        if t0 <= temp_c <= t1:
            value = interpolate(temp_c, t0, f0, t1, f1)
            break
    return min(1.0, max(minimum, value))


def melt_time_s(cfg: FuseConfig, current_a: float) -> float:
    if current_a <= cfg.rated_current_a:
        return math.inf
    if current_a < CURVE_A_S[0][0]:
        overload = current_a / cfg.rated_current_a - 1.0
        time_s = (cfg.low_current_fit_scale_s /
                  overload ** cfg.low_current_fit_exponent)
    else:
        # Straight lines on log axes; the last one also extends the curve.
        points = CURVE_A_S[-2:]
        for pair in zip(CURVE_A_S, CURVE_A_S[1:]):
            if pair[0][0] <= current_a <= pair[1][0]:
                points = pair
                break
        (i0, t0), (i1, t1) = points
        power = math.log(t1 / t0) / math.log(i1 / i0)
        time_s = t0 * (current_a / i0) ** power
    return min(cfg.maximum_curve_time_s, max(cfg.minimum_curve_time_s, time_s))


def heating_per_s(cfg: FuseConfig, current_a: float) -> float:
    """Rate that takes a cold fuse to 1.0 in the usable part of the melt time."""
    time_s = melt_time_s(cfg, current_a)
    if math.isinf(time_s):
        return 0.0
    usable = min(cfg.maximum_curve_time_s,
                 max(cfg.minimum_curve_time_s, time_s * cfg.curve_time_fraction))
    tau = cfg.cooling_time_constant_s
    return 1.0 / (tau * (1.0 - math.exp(-usable / tau)))


def horizon_cap_a(cfg: FuseConfig, state: float, static_cap_a: float,
                  uncertainty_a: float, derating: float,
                  horizon_s: float) -> float:
    def allowed(current_a: float) -> bool:
        rate = heating_per_s(cfg, (current_a + uncertainty_a) / derating)
        return (state * math.exp(-horizon_s / cfg.cooling_time_constant_s) +
                rate * horizon_s) <= 1.0

    if allowed(static_cap_a):
        return static_cap_a
    low, high = 0.0, static_cap_a
    for _ in range(40):
        middle = 0.5 * (low + high)
        low, high = (middle, high) if allowed(middle) else (low, middle)
    return low


class FuseReferenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.tempdir = tempfile.TemporaryDirectory(prefix="der26_fuse_oracle_")
        library = Path(cls.tempdir.name) / "libams_fuse.so"
        command = [
            "gcc", "-std=c11", "-O2", "-fPIC", "-shared",
            "-Wall", "-Wextra", "-Werror",
            f"-I{AMS}",
            str(AMS / "logic/current/ams_fuse_observer.c"),
            str(AMS / "logic/power_limit/ams_sop.c"),
            str(AMS / "logic/estimator/ams_estimator_lut.c"),
            "-lm", "-o", str(library),
        ]
        subprocess.run(command, check=True, capture_output=True, text=True)
        cls.lib = ctypes.CDLL(str(library))
        cls.lib.ams_fuse_observer_default_config.argtypes = [
            ctypes.POINTER(FuseConfig)
        ]
        cls.lib.ams_sop_default_config.argtypes = [ctypes.POINTER(CConfig)]
        cls.lib.ams_fuse_observer_update.argtypes = [
            ctypes.POINTER(FuseState), ctypes.POINTER(FuseConfig),
            ctypes.POINTER(CConfig), ctypes.POINTER(FuseInput),
            ctypes.POINTER(FuseResult),
        ]
        cls.lib.ams_fuse_observer_update.restype = ctypes.c_bool

    @classmethod
    def tearDownClass(cls) -> None:
        cls.tempdir.cleanup()

    def test_struct_sizes_match_the_firmware(self) -> None:
        names = {FuseConfig: "ams_fuse_observer_config_t",
                 FuseState: "ams_fuse_observer_t",
                 FuseInput: "ams_fuse_observer_input_t",
                 FuseResult: "ams_fuse_observer_result_t"}
        checks = "\n".join(
            f'_Static_assert(sizeof({name}) == {ctypes.sizeof(struct)}u, "{name}");'
            for struct, name in names.items())
        subprocess.run(
            ["gcc", "-std=c11", "-fsyntax-only", f"-I{AMS}", "-x", "c", "-"],
            input=f'#include "logic/current/ams_fuse_observer.h"\n{checks}\n',
            check=True, text=True)

    def test_seeded_state_and_cap_differential(self) -> None:
        fuse_cfg = FuseConfig()
        sop_cfg = CConfig()
        self.lib.ams_fuse_observer_default_config(ctypes.byref(fuse_cfg))
        self.lib.ams_sop_default_config(ctypes.byref(sop_cfg))
        rng = random.Random(0xEAC1480)

        # Normal driving, then overloads that reach every part of the curve.
        for low_a, high_a, steps in ((-15.0, 130.0, 500), (60.0, 900.0, 500)):
            state = FuseState()
            state.thermal_state_initialized = 1
            model_state = 0.0
            exhausted = False
            exhausted_steps = 0
            limited_caps = 0
            overload = high_a > 130.0
            if overload:
                # The real limits are too low for the fuse to be what binds.
                for index in range(len(HORIZONS)):
                    sop_cfg.discharge_current_max_a[index] = 600.0
            for _ in range(steps):
                source = FuseInput(
                    # Short pulses with long rests, so the latch also releases.
                    pack_current_a=(rng.uniform(low_a, high_a)
                                    if not overload or rng.random() < 0.3
                                    else 0.0),
                    current_uncertainty_a=rng.uniform(0.2, 2.0),
                    temperature_proxy_c=rng.uniform(-60.0, 130.0),
                    elapsed_s=(rng.uniform(0.01, 0.2) if not overload
                               else rng.uniform(0.001, 0.02)),
                    measurement_valid=1,
                    current_calibrated=1,
                    current_polarity_validated=1,
                    temperature_measured_at_fuse=0,
                    model_validated=1,
                )
                if source.pack_current_a == 0.0:
                    source.elapsed_s = rng.uniform(1.0, 60.0)
                result = FuseResult()
                self.assertTrue(self.lib.ams_fuse_observer_update(
                    ctypes.byref(state), ctypes.byref(fuse_cfg),
                    ctypes.byref(sop_cfg), ctypes.byref(source),
                    ctypes.byref(result)))

                fuse_temp = (source.temperature_proxy_c +
                             fuse_cfg.fuse_temperature_margin_c)
                derating = temperature_derating(
                    fuse_temp, fuse_cfg.minimum_temperature_derating)
                adverse = (abs(source.pack_current_a) +
                           source.current_uncertainty_a)
                decay = math.exp(-source.elapsed_s /
                                 fuse_cfg.cooling_time_constant_s)
                model_state = (model_state * decay +
                               heating_per_s(fuse_cfg, adverse / derating) *
                               fuse_cfg.cooling_time_constant_s * (1.0 - decay))
                model_state = min(fuse_cfg.maximum_state_multiple, model_state)
                if model_state >= 1.0:
                    exhausted = True
                elif model_state <= 0.5:
                    exhausted = False
                exhausted_steps += exhausted

                self.assertAlmostEqual(result.estimated_fuse_temperature_c,
                                       fuse_temp, delta=2e-5)
                self.assertAlmostEqual(result.temperature_derating,
                                       derating, delta=2e-5)
                self.assertAlmostEqual(result.utilization,
                                       model_state, delta=2e-3)
                self.assertEqual(bool(result.budget_exhausted), exhausted)
                for index, horizon in enumerate(HORIZONS):
                    for cap, limits in (
                            (result.discharge_current_cap_a,
                             sop_cfg.discharge_current_max_a),
                            (result.charge_current_cap_a,
                             sop_cfg.charge_current_max_a)):
                        expected = 0.0 if exhausted else horizon_cap_a(
                            fuse_cfg, model_state, limits[index],
                            source.current_uncertainty_a, derating, horizon)
                        limited_caps += 0.0 < expected < limits[index]
                        self.assertAlmostEqual(cap[index], expected, delta=0.1)
                        self.assertLessEqual(cap[index], limits[index])
        self.assertGreater(exhausted_steps, 0)
        self.assertLess(exhausted_steps, steps)
        self.assertGreater(limited_caps, 0)

    def test_invalid_measurement_fails_closed(self) -> None:
        fuse_cfg = FuseConfig()
        sop_cfg = CConfig()
        self.lib.ams_fuse_observer_default_config(ctypes.byref(fuse_cfg))
        self.lib.ams_sop_default_config(ctypes.byref(sop_cfg))
        state = FuseState()
        source = FuseInput(pack_current_a=0.0,
                           current_uncertainty_a=0.5,
                           temperature_proxy_c=25.0,
                           elapsed_s=0.1,
                           measurement_valid=0,
                           current_calibrated=1,
                           current_polarity_validated=1,
                           temperature_measured_at_fuse=0,
                           model_validated=1)
        result = FuseResult()
        self.assertFalse(self.lib.ams_fuse_observer_update(
            ctypes.byref(state), ctypes.byref(fuse_cfg),
            ctypes.byref(sop_cfg), ctypes.byref(source),
            ctypes.byref(result)))
        self.assertEqual(result.valid, 0)
        self.assertEqual(list(result.discharge_current_cap_a),
                         [0.0, 0.0, 0.0, 0.0])
        self.assertEqual(list(result.charge_current_cap_a),
                         [0.0, 0.0, 0.0, 0.0])


if __name__ == "__main__":
    unittest.main()
