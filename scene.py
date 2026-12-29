"""Synthetic scene: one chirp, one wall, one propeller.

Nothing here is measured from hardware. These are a stated budget, not a
calibration:

    echo amplitude      0.15 / (1 + 2d)   spherical spreading off a small target
    broadband noise     white Gaussian, sigma across the whole 0..fs/2 band
    propeller           blade-pass tone + harmonics + broadband turbulence

The broadband sigma is the knob the self-test sweeps, because it is the only
noise source that lands inside the 36-44 kHz passband: the harmonics do not.
"""

import numpy as np

SPEED_OF_SOUND = 343.0
FS = 100_000

CHIRP_S = 1.5e-3          # 1.5 ms = 60 cycles at 40 kHz; min range 0.26 m
CHIRP_F0 = 36_000.0
CHIRP_F1 = 44_000.0
LISTEN_S = 22e-3          # covers a 3 m round trip (17.5 ms) plus the template
MAX_RANGE_M = 3.0

ECHO_GAIN = 0.15
NOISE_SIGMA = 0.5


def chirp_at(t, duration=CHIRP_S, f0=CHIRP_F0, f1=CHIRP_F1):
    """Linear chirp sampled at arbitrary times, zero outside [0, duration].

    Evaluating it at arbitrary times (rather than shifting a pre-built array by
    whole samples) means a target distance is not rounded to the nearest
    sample, so the measurement error is the DSP's, not the scene's.
    """
    t = np.asarray(t, dtype=float)
    out = np.zeros_like(t)
    m = (t >= 0.0) & (t <= duration)
    k = (f1 - f0) / duration
    out[m] = np.sin(2.0 * np.pi * (f0 * t[m] + 0.5 * k * t[m] ** 2))
    return out


def chirp(fs=FS, duration=CHIRP_S, f0=CHIRP_F0, f1=CHIRP_F1):
    """The transmitted pulse, unit peak amplitude, zero phase at t = 0."""
    return chirp_at(np.arange(int(round(fs * duration))) / fs, duration, f0, f1)


def min_range(duration=CHIRP_S, speed=SPEED_OF_SOUND):
    """A pulsed sounder cannot listen while it transmits, so anything closer
    than c*T/2 is inside its blind zone."""
    return speed * duration / 2.0


def echo_amplitude(distance_m, gain=ECHO_GAIN):
    """Amplitude of the returning chirp: 0.094 at 0.3 m, 0.050 at 1 m, 0.021 at
    3 m. Deliberately weak; a real wall returns more than this."""
    return gain / (1.0 + 2.0 * distance_m)


def blade_pass_hz(rpm, blades=2):
    return rpm / 60.0 * blades


def propeller_tonal(n, fs=FS, rpm=12_000.0, blades=2, level=1.5, rng=None):
    """Blade-pass tone plus harmonics, amplitude falling as 1/k**1.5.

    These are the lines a notch filter would be built to remove. The rolloff is
    the assumption the notch-free claim rests on: at -9 dB per octave the
    harmonic stack is far below the in-band broadband floor by the time it
    reaches 36 kHz. `worst_inband_harmonic` checks that instead of assuming it.
    """
    if rng is None:
        rng = np.random.default_rng(0)
    t = np.arange(n) / fs
    bpf = blade_pass_hz(rpm, blades)
    out = np.zeros(n)
    for k in range(1, 4001):
        f = k * bpf
        if f >= fs / 2.0:
            break
        amp = level / k**1.5
        if amp < 1e-6 * level:
            break
        out += amp * np.sin(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi))
    return out


def inband_sigma(sigma, fs=FS, f_low=36_000.0, f_high=44_000.0):
    """White noise of total variance sigma**2 spread over 0..fs/2. The power
    that lands in a real band [f_low, f_high] is sigma**2 * 2B/fs."""
    return float(sigma * np.sqrt(2.0 * (f_high - f_low) / fs))


def ping_batch(distance_m, n_pings=1, fs=FS, sigma=NOISE_SIGMA, rpm=12_000.0,
               blades=2, listen_s=LISTEN_S, rng=None, tx=None):
    """Received signal for one distance, shape (n_pings, samples).

    Each row is one ping: the echo at its round-trip delay plus that ping's own
    broadband noise. The propeller tone is generated once and shared by the
    whole burst: it is a stationary line outside the passband, so giving it an
    independent phase per ping would change nothing but the run time.
    """
    if rng is None:
        rng = np.random.default_rng(0)
    n = int(round(fs * listen_s))
    rx = rng.normal(0.0, sigma, (n_pings, n))
    if rpm > 0:
        rx += propeller_tonal(n, fs, rpm, blades, rng=rng)
    if distance_m:
        tau = 2.0 * distance_m / SPEED_OF_SOUND
        echo = echo_amplitude(distance_m) * chirp_at(
            np.arange(n) / fs - tau, CHIRP_S, CHIRP_F0, CHIRP_F1
        )
        rx += echo
    return rx


def worst_inband_harmonic(rpm, fs=FS, blades=2, level=1.5,
                          f_low=36_000.0, f_high=44_000.0):
    """Largest single harmonic amplitude inside the passband, and its
    frequency. Zero means no harmonic reaches the band at all."""
    bpf = blade_pass_hz(rpm, blades)
    worst_amp, worst_f = 0.0, 0.0
    for k in range(1, 4001):
        f = k * bpf
        if f >= fs / 2.0:
            break
        if f_low <= f <= f_high:
            amp = level / k**1.5
            if amp > worst_amp:
                worst_amp, worst_f = amp, f
    return worst_amp, worst_f
