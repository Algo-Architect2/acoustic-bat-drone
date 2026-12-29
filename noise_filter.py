import numpy as np
from scipy import signal

def filter_drone_noise(audio_data, sampling_rate, propeller_freq=500.0):
    """
    Applies a Notch Filter to strip away constant propeller hum
    and isolate high-frequency ultrasonic echoes.
    """
    quality_factor = 30.0
    b, a = signal.iirnotch(propeller_freq, quality_factor, fs=sampling_rate)
    clean_signal = signal.filtfilt(b, a, audio_data)
    return clean_signal

if __name__ == "__main__":
    print("Acoustic Drone DSP Noise Filter Initialized...")
