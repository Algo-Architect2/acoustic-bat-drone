import numpy as np
from scipy import signal

def filter_drone_noise(audio_data, sampling_rate, lowcut=37000.0, highcut=43000.0):
    """
    Applies a 4th-order Butterworth Bandpass Filter (37kHz - 43kHz)
    to strip away broadband propeller noise, motor harmonics, and low-frequency rumble. 
    """
    nyquist = 0.5 * sampling_rate
    low = lowcut / nyquist
    high = highcut / nyquist
    
    b, a = signal.butter(4, [low, high], btype='band')
    clean_signal = signal.filtfilt(b, a, audio_data)
    return clean_signal

