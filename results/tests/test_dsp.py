"""Tests for the four fixes README.md says are in the DSP.

    python3 -m unittest discover -s tests -v

No extra dependency: unittest is in the standard library, and the only imports
are numpy and scipy from requirements.txt.

Each test names the claim it holds to account. A failure means either the code
moved or the README is now wrong, and both are worth knowing before the next
build-log post goes out.
"""

import ast
import pathlib
import sys
import unittest

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import dsp
import obstacle_avoidance as flight
import scene
import simulation

FS = scene.FS
TEMPLATE = dsp.make_template(scene.chirp(FS), FS)
GATE = simulation.range_gate(FS)


def measure(distance, sigma=0.125, seed=7, n_pings=64, min_pnr=1.75,
            rpm=12_000.0, gate=None):
    """One measurement through the real receive chain, at a known distance."""
    return simulation.measure(distance, sigma, n_pings, min_pnr, rpm, seed,
                              fs=FS, gate=GATE if gate is None else gate,
                              template=TEMPLATE)


class CausalChainTest(unittest.TestCase):
    """README: "a causal DSP chain", the bandpass "run once forward with
    sosfilt", and the old filtfilt named as the first of the four failures."""

    def test_bandpass_output_stays_zero_until_the_input_arrives(self):
        x = np.zeros(4000)
        x[2000] = 1.0
        y = dsp.bandpass(x, FS)
        self.assertEqual(float(np.max(np.abs(y[:2000]))), 0.0,
                         "the filter emitted output before the impulse reached it")

    def test_bandpass_rings_after_the_impulse(self):
        # Without this, a filter that returned nothing at all would pass the
        # test above.
        x = np.zeros(4000)
        x[2000] = 1.0
        y = dsp.bandpass(x, FS)
        self.assertGreater(float(np.max(np.abs(y[2000:]))), 1e-3)

    def test_no_zero_phase_filter_is_used(self):
        for name in ("dsp.py", "noise_filter.py"):
            tree = ast.parse((ROOT / name).read_text())
            used = {node.attr for node in ast.walk(tree)
                    if isinstance(node, ast.Attribute)}
            self.assertNotIn("filtfilt", used,
                             f"{name} filters the recording backwards again")

    def test_correlation_lag_is_the_delay_the_template_was_placed_at(self):
        # The FFT correlation shifts the convolution index back by m - 1; get
        # that wrong and every distance is off by half a metre.
        m = len(TEMPLATE)
        rx = np.zeros(3000)
        rx[900:900 + m] = TEMPLATE
        env = dsp.correlation_envelope(rx, TEMPLATE)[0]
        self.assertLessEqual(abs(int(np.argmax(env)) - 900), 1,
                             "the correlation lag is not the sample delay")

    def test_the_envelope_is_the_one_step_that_looks_ahead(self):
        """dsp.py says the chain runs forward in time only. The bandpass and the
        correlation do. The analytic envelope does not: signal.hilbert is an FFT
        over the whole correlation record, so the envelope at one lag depends on
        lags after it. This test pins that known limitation rather than letting
        the docstring imply otherwise.

        A streaming port replaces the FFT with a fixed-lag FIR Hilbert filter
        and subtracts the lag it adds; the peak position stays correct only if
        that correction is made.
        """
        rx = scene.ping_batch(1.2, 2, fs=FS, sigma=0.25,
                              rng=np.random.default_rng(11))
        cut = 1200
        truncated = rx.copy()
        truncated[:, cut:] = 0.0
        full = dsp.correlation_envelope(dsp.bandpass(rx, FS), TEMPLATE)
        early = dsp.correlation_envelope(dsp.bandpass(truncated, FS), TEMPLATE)

        # The bandpass is causal: the cut changes nothing before it.
        np.testing.assert_array_equal(dsp.bandpass(rx, FS)[:, :cut],
                                      dsp.bandpass(truncated, FS)[:, :cut])

        # The envelope is not: lags well before the cut still move.
        n = cut - len(TEMPLATE) + 1
        self.assertGreater(n, 0)
        self.assertGreater(float(np.max(np.abs(full[:, :n] - early[:, :n]))),
                           1e-3)


class TemplateTest(unittest.TestCase):
    """README: "The template is the transmitted chirp taken through the
    *identical* receive chain", and the old raw-chirp template as the second
    failure."""

    def test_template_is_the_transmitted_chirp_through_the_receive_chain(self):
        tx = scene.chirp(FS)
        pad = np.zeros(int(round(2e-3 * FS)))
        expected = dsp.bandpass(np.concatenate([tx, pad]), FS)
        expected = expected / np.sqrt(np.sum(expected ** 2))
        np.testing.assert_allclose(dsp.make_template(tx, FS), expected,
                                   rtol=1e-12, atol=0.0)

    def test_template_has_unit_energy(self):
        self.assertAlmostEqual(float(np.sum(TEMPLATE ** 2)), 1.0, places=12)

    def test_a_raw_chirp_template_moves_the_peak_and_lowers_it(self):
        """README: with the unfiltered chirp as template "the correlation peak
        landed at sample 602 instead of 699 for a 1.2 m wall". The 602 came from
        the old pipeline; on the current scene the displacement is 11 samples
        the other way and the peak is lower. What survives is the part that
        matters: the mismatch costs both position and height."""
        rx = scene.ping_batch(1.2, 1, fs=FS, sigma=0.0, rpm=0.0,
                              rng=np.random.default_rng(3))
        raw = scene.chirp(FS)
        raw = raw / np.sqrt(np.sum(raw ** 2))
        echo = dsp.bandpass(rx, FS)
        matched = dsp.correlation_envelope(echo, TEMPLATE)[0]
        mismatched = dsp.correlation_envelope(echo, raw)[0]
        expected_lag = 2.0 * 1.2 / scene.SPEED_OF_SOUND * FS   # 699.7 samples

        self.assertLessEqual(abs(int(np.argmax(matched)) - expected_lag), 1.0)
        self.assertGreater(abs(int(np.argmax(mismatched)) - expected_lag), 5)
        self.assertLess(float(mismatched.max()), float(matched.max()))


class DetectorTest(unittest.TestCase):
    """README: "detect() now returns None when nothing clears the threshold",
    and "the detector stays quiet when there is nothing there"."""

    def test_noise_only_never_crosses_the_threshold(self):
        for seed in range(10):
            self.assertIsNone(measure(None, sigma=0.5, seed=seed),
                              f"seed {seed} invented a wall that is not there")

    def test_measured_distance_is_within_a_centimetre(self):
        for d in (0.3, 0.5, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0):
            det = measure(d)
            self.assertIsNotNone(det, f"no detection at {d} m")
            self.assertLess(abs(det["distance_m"] - d), 0.01,
                            f"{d} m measured as {det['distance_m']:.4f} m")

    def test_detect_returns_none_when_the_gate_ends_before_the_echo(self):
        det = measure(3.0, gate=simulation.range_gate(FS, max_range=1.0))
        self.assertIsNone(det, "detected an echo outside the range gate")

    def test_a_missing_echo_is_not_a_range(self):
        # Zero power everywhere: the detector must not divide by a zero noise
        # level and return a confident distance.
        power = np.zeros(2000)
        self.assertIsNone(dsp.detect(power, GATE, FS, 1.75,
                                     scene.SPEED_OF_SOUND))

    def test_parabolic_peak_stays_within_half_a_sample(self):
        y = np.array([0.0, 1.0, 0.5, 0.2])
        self.assertAlmostEqual(dsp.parabolic_peak(y, 1), 1.0 / 6.0, places=6)
        self.assertEqual(dsp.parabolic_peak(y, 0), 0.0)          # edge
        self.assertEqual(dsp.parabolic_peak(np.ones(3), 1), 0.0)  # flat top
        skew = np.array([0.0, 1.0, 0.95, 0.0])
        self.assertGreaterEqual(dsp.parabolic_peak(skew, 1), -0.5)
        self.assertLessEqual(dsp.parabolic_peak(skew, 1), 0.5)


class FlightDecisionTest(unittest.TestCase):
    """README: "navigation_decision() answers HOLD_NO_RETURN for None rather
    than MOVE_FORWARD. A missing echo means the range is unknown; it is not a
    clear path." That was the bug that flew at the wall."""

    def test_no_return_is_not_a_clear_path(self):
        self.assertEqual(flight.navigation_decision(None),
                         "ACTION: HOLD_NO_RETURN")
        self.assertNotEqual(flight.navigation_decision(None),
                            "ACTION: MOVE_FORWARD")

    def test_a_wall_inside_the_safe_distance_turns(self):
        self.assertEqual(flight.navigation_decision({"distance_m": 0.3}),
                         "ACTION: HOVER_AND_TURN_RIGHT")

    def test_a_clear_path_moves_forward(self):
        self.assertEqual(flight.navigation_decision({"distance_m": 1.2}),
                         "ACTION: MOVE_FORWARD")

    def test_the_1_2_m_wall_at_the_assumed_noise_holds(self):
        # The exact case that started the project: at the assumed noise nothing
        # is detected at 1.2 m, so the drone must hold, not fly at the wall.
        for seed in range(5):
            det = measure(1.2, sigma=0.5, seed=4000 + seed)
            self.assertIsNone(det)
            self.assertEqual(flight.navigation_decision(det),
                             "ACTION: HOLD_NO_RETURN")


class SceneTest(unittest.TestCase):
    """The scene constants and the arithmetic README.md states as facts."""

    def test_blind_zone_is_c_t_over_2(self):
        self.assertAlmostEqual(scene.min_range(),
                               scene.SPEED_OF_SOUND * scene.CHIRP_S / 2.0,
                               places=12)
        self.assertAlmostEqual(scene.min_range(), 0.25725, places=6)

    def test_one_sample_of_delay_is_1_7_mm_of_range(self):
        """A sample at 100 kHz is 10 us of round-trip delay, and the echo covers
        the distance twice, so one lag sample is c / (2 fs) = 1.7 mm of range
        (3.4 mm of path). Measured here through detect(), not asserted."""
        resolution = scene.SPEED_OF_SOUND / (2.0 * FS)
        self.assertAlmostEqual(resolution * 1000.0, 1.715, places=3)

        def distance_at(lag):
            power = np.full(400, 0.1)
            power[lag] = 5.0
            det = dsp.detect(power, (50, 200), FS, 1.0, scene.SPEED_OF_SOUND)
            self.assertIsNotNone(det)
            return det["distance_m"]

        self.assertAlmostEqual(distance_at(101) - distance_at(100), resolution,
                               places=12)

    def test_inband_sigma_is_the_band_share_of_the_broadband_sigma(self):
        self.assertAlmostEqual(scene.inband_sigma(0.5), 0.2, places=12)

    def test_echo_amplitude_matches_the_stated_budget(self):
        self.assertAlmostEqual(scene.echo_amplitude(0.3), 0.09375, places=9)
        self.assertAlmostEqual(scene.echo_amplitude(1.0), 0.05, places=9)
        self.assertAlmostEqual(scene.echo_amplitude(3.0), 0.15 / 7.0, places=9)

    def test_propeller_harmonics_stay_far_below_the_noise_floor(self):
        """README: no notch filter is needed because the loudest harmonic that
        reaches the passband is about 41 dB below the in-band noise. That rests
        on the assumed 1/k^1.5 rolloff, and the README says so."""
        amp, freq = scene.worst_inband_harmonic(12_000.0)
        self.assertGreater(amp, 0.0)
        self.assertGreaterEqual(freq, dsp.F_LOW)
        self.assertLessEqual(freq, dsp.F_HIGH)
        floor = scene.inband_sigma(scene.NOISE_SIGMA)
        self.assertLess(20.0 * np.log10(amp / floor), -40.0)

    def test_range_gate_runs_from_the_blind_zone_to_three_metres(self):
        self.assertEqual(GATE[0], int(round(scene.CHIRP_S * FS)))
        self.assertEqual(GATE[1], int(round(2.0 * scene.MAX_RANGE_M
                                            / scene.SPEED_OF_SOUND * FS)))


class NoiseFloorTest(unittest.TestCase):
    """README: "A noise-only gate measures 1.41 at 64 pings (measured, 60 runs,
    max 1.58), so the threshold of 1.75 sits above the noise floor rather than
    inside it." """

    def test_the_threshold_sits_above_the_noise_only_peak(self):
        median, worst = simulation.noise_floor(0.5, 64, 12_000.0, trials=20,
                                               gate=GATE, template=TEMPLATE)
        self.assertLess(worst, 1.75, "a noise-only gate crosses the threshold")
        self.assertGreater(median, 1.0)


if __name__ == "__main__":
    unittest.main()
