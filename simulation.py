import numpy as np
from scipy import signal
from noise_filter import filter_drone_noise
from obstacle_avoidance import navigation_decision

def generate_chirp(duration, fs, f0=38000, f1=42000):
    t = np.linspace(0, duration, int(fs * duration), endpoint=False)
    return signal.chirp(t, f0=f0, f1=f1, t1=duration, method='linear')

def simulate_single_ping(true_distance_m, fs=100000):
    total_time = 0.025  # نافذة استماع تكفي حتى ~4.2 متر
    t = np.linspace(0, total_time, int(fs * total_time), endpoint=False)
     
    pulse_duration = 0.001
    tx_pulse = generate_chirp(pulse_duration, fs)
    
    speed_of_sound = 343.0
    true_echo_delay = (2.0 * true_distance_m) / speed_of_sound
    delay_samples = int(true_echo_delay * fs)
    
    # توهين الصدى مع المسافة (قانون التربيع العكسي التقريبي)
    attenuation = 0.15 / max(1.0, (true_distance_m * 2.0))
    rx_signal = np.zeros_like(t)
    if delay_samples + len(tx_pulse) < len(rx_signal):
        rx_signal[delay_samples : delay_samples + len(tx_pulse)] += attenuation * tx_pulse
        
    # محاكاة ضوضاء مروحة واقعية: نغمة أساسية + توافقيات + ضوضاء عريضة النطاق
    propeller_fundamental = 1.5 * np.sin(2 * np.pi * 500.0 * t)
    harmonics = 0.8 * np.sin(2 * np.pi * 1000.0 * t) + 0.4 * np.sin(2 * np.pi * 1500.0 * t)
    broadband_turbulence = np.random.normal(0, 0.5, len(t))
    
    raw_received = rx_signal + propeller_fundamental + harmonics + broadband_turbulence
    
    # 1. الفلترة بالـ Bandpass
    filtered_signal = filter_drone_noise(raw_received, fs)
    
    # 2. المطابقة (Cross-Correlation) وحساب غلاف الإشارة (Hilbert Envelope) لدقة أعلى
    correlation = np.abs(signal.hilbert(signal.correlate(filtered_signal, tx_pulse, mode='valid')))
    
    # 3. نظام العتبة (Thresholding): تجاهل القمم التي لا تتجاوز 5 أضعاف متوسط الضوضاء
    noise_floor = np.median(correlation)
    threshold = noise_floor * 5.0
    peak_idx = np.argmax(correlation)
    
    if correlation[peak_idx] < threshold:
        return None  # لم يتم رصد صدى موثوق (مسافة آمنة / مفتوحة)
        
    measured_echo_time = peak_idx / fs
    return (measured_echo_time * speed_of_sound) / 2.0

def run_multi_ping_test(true_distance_m=1.20, num_pings=5):
    valid_readings = []
    for _ in range(num_pings):
        dist = simulate_single_ping(true_distance_m)
        if dist is not None:
            valid_readings.append(dist)
            
    print(f"--- Realistic Broadband Propeller Simulation ({num_pings} Pings) ---")
    print(f"True Distance      : {true_distance_m:.3f} m")
    
    if not valid_readings:
        print("Measured Distance  : NO_ECHO (Path Clear)")
        print("Flight Command     : ACTION: MOVE_FORWARD")
    else:
        # استخدام الوسيط (Median) للقضاء على القراءات الشاردة
        robust_distance = np.median(valid_readings)
        error_cm = abs(true_distance_m - robust_distance) * 100
        echo_time = (robust_distance * 2.0) / 343.0
        
        print(f"Valid Pings        : {len(valid_readings)}/{num_pings}")
        print(f"Measured Distance  : {robust_distance:.3f} m (Error: {error_cm:.2f} cm)")
        print(f"Flight Command     : {navigation_decision(echo_time)}")

if __name__ == "__main__":
    run_multi_ping_test(true_distance_m=1.20, num_pings=5)
