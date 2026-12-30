"""Causal DSP for a pulsed ultrasonic echo sounder.

The bandpass, the correlation and the integration run forward in time only: no
filtfilt, no zero-phase trick, no look-ahead. The one exception is the analytic
envelope, an FFT over the whole correlation record; a streaming port turns it
into a fixed-lag FIR Hilbert filter and subtracts the lag it adds. Everything
else can run on a drone in flight as it stands.

Chain
    rx -> causal bandpass -> correlation with the *same* filtered template
    -> analytic envelope -> square-law integration over P pings -> range gate
    -> median noise level -> peak / noise threshold -> parabolic sub-sample
    peak -> distance

Why square-law: at 0.3 m this scene gives a matched-filter output SNR near
0 dB. An envelope (linear) detector is very inefficient there - the Ricean
mean barely rises above the Rayleigh mean - while a square-law detector keeps
the whole signal-to-noise ratio. So the pings are integrated in power.
"""

import numpy as np
from scipy import signal
from scipy.fft import next_fast_len

F_LOW = 36_000.0
F_HIGH = 44_000.0
FILTER_ORDER = 4

_SOS = {}


def bandpass_sos(fs, f_low=F_LOW, f_high=F_HIGH, order=FILTER_ORDER):
    """Butterworth bandpass in second-order sections. The (b, a) form of the
    same filter is numerically fragile this close to Nyquist."""
    key = (fs, f_low, f_high, order)
    if key not in _SOS:
        _SOS[key] = signal.butter(
            order, [f_low, f_high], btype="band", fs=fs, output="sos"
        )
    return _SOS[key]


def bandpass(x, fs, f_low=F_LOW, f_high=F_HIGH, order=FILTER_ORDER):
    """Causal single-pass bandpass (sosfilt). Accepts 1-D or 2-D input.

    The group delay is left uncorrected. That is deliberate: the echo and the
    template both pass through the same filter, so the delay cancels in the
    correlation lag and the measured delay needs no correction.
    """
    return signal.sosfilt(bandpass_sos(fs, f_low, f_high, order), x, axis=-1)


def make_template(tx, fs, pad_s=2e-3):
    """The matched-filter template: the transmitted chirp through the identical
    receive chain (same bandpass, filter tail kept), normalised to unit energy.

    Correlating against this rather than against the raw chirp is the whole
    point. The echo has been bandpassed; a raw template is mismatched to it,
    which costs both peak height and peak position.
    """
    pad = np.zeros(int(round(pad_s * fs)))
    tpl = bandpass(np.concatenate([tx, pad]), fs)
    return tpl / np.sqrt(np.sum(tpl**2))


def correlation_envelope(rx, template):
    """|analytic correlation| of rx with the template, shape (n_pings, lags).

    Output index i is the delay in samples at which the template is placed, so
    it is the echo delay directly. The analytic form is taken so the output is
    a smooth envelope instead of a 40 kHz carrier sampled 2.5 times per cycle,
    which is what makes sub-sample interpolation meaningful.

    This is the one step in the chain that is not sample-by-sample causal:
    signal.hilbert is an FFT over the whole correlation record, so the envelope
    at one lag depends on lags after it. In a streaming port it becomes a
    fixed-lag FIR Hilbert filter, and the lag that adds has to be subtracted
    from the peak position.
    """
    rx = np.atleast_2d(rx)
    m = len(template)
    n = rx.shape[-1] - m + 1
    if n <= 0:
        return np.zeros((rx.shape[0], 0))
    nfft = next_fast_len(rx.shape[-1] + m - 1)
    spec = np.fft.rfft(rx, nfft, axis=-1)
    kernel = np.fft.rfft(template[::-1], nfft)
    # conv(rx, tpl[::-1])[i + m - 1] == sum_k rx[i + k] * tpl[k], so the
    # correlation lag is the convolution index shifted back by m - 1.
    corr = np.fft.irfft(spec * kernel, nfft, axis=-1)[:, m - 1: m - 1 + n]
    return np.abs(signal.hilbert(corr, axis=-1))


def integrate_power(envelopes):
    """Square-law integration across pings: mean of the power envelopes.

    Coherent integration would need the echo phase to be stable ping to ping,
    which it is not on a hovering airframe at 40 kHz (wavelength 8.6 mm). Power
    averaging keeps a static echo and shrinks the noise fluctuation by sqrt(P),
    which is what the peak-to-noise threshold actually has to beat.
    """
    stack = np.atleast_2d(envelopes)
    if stack.shape[-1] == 0:
        return np.zeros(0)
    return np.mean(stack**2, axis=0)


def noise_level(power, gate):
    """Robust noise power inside the gate: the median.

    The median is used so the echo peak does not have to be masked out - a mean
    over the gate is dragged upward by the very peak we are measuring.
    """
    seg = power[gate[0]:gate[1]]
    if seg.size == 0:
        return 0.0
    return float(np.median(seg))


def parabolic_peak(y, i):
    """Sub-sample peak offset in samples, from a parabola through the three
    samples around the integer maximum. One sample of round-trip delay is
    1.7 mm of range at 100 kHz (3.4 mm of path)."""
    if i <= 0 or i >= len(y) - 1:
        return 0.0
    a, b, c = float(y[i - 1]), float(y[i]), float(y[i + 1])
    denom = a - 2.0 * b + c
    if denom >= 0.0:            # flat or inverted: no usable peak
        return 0.0
    return float(np.clip(0.5 * (a - c) / denom, -0.5, 0.5))


def detect(power, gate, fs, min_pnr, speed_of_sound):
    """Threshold the gated power envelope and convert the peak lag to a distance.

    min_pnr is the required peak-to-noise ratio: peak power over the median
    noise power in the gate. It is dimensionless and P-independent, because
    both the peak and the noise level scale with the number of pings.

    Returns None when nothing clears the threshold. That means "no return
    measured", not "clear path".
    """
    lo, hi = gate
    seg = power[lo:hi]
    if seg.size < 3:
        return None
    level = noise_level(power, gate)
    if level <= 0.0:
        return None
    i_local = int(np.argmax(seg))
    peak = float(seg[i_local])
    pnr = peak / level
    if pnr < min_pnr:
        return None
    i_abs = lo + i_local
    offset = parabolic_peak(np.sqrt(power), i_abs)
    return {
        "distance_m": (i_abs + offset) / fs * speed_of_sound / 2.0,
        "lag": i_abs + offset,
        "pnr": pnr,
        "noise_level": level,
    }
