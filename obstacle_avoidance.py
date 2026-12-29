from noise_filter import filter_drone_noise

SPEED_OF_SOUND = 343.0  # سرعة الصوت بالمتر/ثانية
SAFE_DISTANCE = 0.50    # مسافة الأمان 50 سم

def calculate_distance(echo_time_seconds):
    """حساب المسافة بناءً على زمن ارتداد النبضة الصوتية"""
    distance = (echo_time_seconds * SPEED_OF_SOUND) / 2.0
    return distance

def navigation_decision(front_echo_time):
    """اتخاذ قرار الطيران لتفادي الاصطدام في الظلام"""
    distance = calculate_distance(front_echo_time)
    
    if distance < SAFE_DISTANCE:
        return "ACTION: HOVER_AND_TURN_RIGHT"
    return "ACTION: MOVE_FORWARD"

if __name__ == "__main__":
    # تجربة محاكاة لصدى صوتي عاد خلال 0.002 ثانية (مسافة ~34 سم)
    sample_echo = 0.002
    print(f"Detected Distance: {calculate_distance(sample_echo):.2f}m")
    print(navigation_decision(sample_echo))
