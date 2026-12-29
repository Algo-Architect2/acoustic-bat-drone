"""Kept for backwards compatibility. New code should use dsp.bandpass.

The previous version used scipy.signal.filtfilt, which runs the filter
forwards and then backwards so that the phase cancels. That needs the whole
recording before it can produce its first output sample, so it cannot run on a
drone that is still flying and still listening. This is now a single causal
pass: same filter, same band, no look-ahead.
"""

from dsp import F_HIGH, F_LOW, bandpass


def filter_drone_noise(audio_data, sampling_rate, lowcut=F_LOW,
                       highcut=F_HIGH):
    """Causal 4th-order Butterworth bandpass over [lowcut, highcut].

    The default band is now 36-44 kHz, matching the chirp, instead of the old
    37-43 kHz: the wider sweep is where most of the processing gain comes from.
    """
    return bandpass(audio_data, sampling_rate, f_low=lowcut, f_high=highcut)
