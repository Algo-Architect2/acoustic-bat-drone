import numpy as np
from scipy import signal
from noise_filter import filter_drone_noise
from obstacle_avoidance import navigation_decision

def generate_chirp(duration, fs, f0=38000, f1=42000):
    """توليد نبضة فوق صوتية (Ultrasonic Chirp) تشبه نبضة الخفاش"""
    t = np.linspace(0, duration, int(fs * duration), endpoint=False)
    chirp_signal = signal.chirp(t, f0=f0, f1=f1, t1=duration, method='linear')
    return chirp_signal

def run_acoustic_simulation(true_distance_m=0.35):
    fs = 100000  # معدل أخذ العينات 100 كيلوهرتز (لتغطية الموجات فوق الصوتية)
    total_time = 0.02  # نافذة استماع 20 مللي ثانية
    t = np.linspace(0, total_time, int(fs * total_time), endpoint=False)
    
    # 1. توليد النبضة المرسلة (Tx)
    pulse_duration = 0.001  # 1 مللي ثانية
    tx_pulse = generate_chirp(pulse_duration, fs)
    
    # 2. حساب التأخير الزمني الحقيقي لارتداد الصدى من العائق
    speed_of_sound = 343.0
    true_echo_delay = (2.0 * true_distance_m) / speed_of_sound
    delay_samples = int(true_echo_delay * fs)
    
    # 3. بناء الإشارة المستلمة (Rx): صدى ضعيف + ضوضاء مراوح قوية + تشويش عشوائي
    rx_signal = np.zeros_like(t)
    if delay_samples + len(tx_pulse) < len(rx_signal):
        # الصدى يعود أضعف بـ 85% بسبب التشتت في الهواء
        rx_signal[delay_samples : delay_samples + len(tx_pulse)] += 0.15 * tx_pulse
        
    # إضافة ضوضاء المراوح (تردد 500 هرتز) أقوى بـ 10 أضعاف من الصدى
    propeller_noise = 1.5 * np.sin(2 * np.pi * 500.0 * t)
    thermal_noise = np.random.normal(0, 0.2, len(t))
    raw_received = rx_signal + propeller_noise + thermal_noise
    
    # 4. الفلترة (استدعاء ملف noise_filter.py)
    filtered_signal = filter_drone_noise(raw_received, fs, propeller_freq=500.0)
    
    # 5. المطابقة (Cross-Correlation) لاكتشاف لحظة وصول الصدى وسط الضوضاء
    correlation = signal.correlate(filtered_signal, tx_pulse, mode='valid')
    detected_delay_samples = np.argmax(np.abs(correlation))
    measured_echo_time = detected_delay_samples / fs
    
    # 6. اتخاذ القرار (ربط النتيجة بملف obstacle_avoidance.py)
    decision = navigation_decision(measured_echo_time)
    measured_distance = (measured_echo_time * speed_of_sound) / 2.0
    
    print(f"--- Acoustic Simulation Results ---")
    print(f"True Obstacle Distance : {true_distance_m:.3f} m")
    print(f"Measured Distance (DSP): {measured_distance:.3f} m")
    print(f"Flight Controller Cmd  : {decision}")

if __name__ == "__main__":
    # محاكاة عائق على بعد 35 سم في ظلام دامس وضوضاء عالية
    run_acoustic_simulation(true_distance_m=0.35)
