"""Flight decision from one range measurement.

The version this replaces returned MOVE_FORWARD whenever the echo detector
found nothing. The detector found nothing at every distance, so the drone was
told the path was clear and flew at the wall. A missing echo is not evidence of
a clear path: it means the range is unknown.
"""

SPEED_OF_SOUND = 343.0  # سرعة الصوت بالمتر/ثانية
SAFE_DISTANCE = 0.50    # مسافة الأمان 50 سم


def calculate_distance(echo_time_seconds, speed=SPEED_OF_SOUND):
    """حساب المسافة بناءً على زمن ارتداد النبضة الصوتية"""
    return (echo_time_seconds * speed) / 2.0


def navigation_decision(detection, safe_distance=SAFE_DISTANCE):
    """اتخاذ قرار الطيران لتفادي الاصطدام في الظلام

    detection is what dsp.detect returns, or None when nothing cleared the
    threshold.
    """
    if detection is None:
        return "ACTION: HOLD_NO_RETURN"
    if detection["distance_m"] < safe_distance:
        return "ACTION: HOVER_AND_TURN_RIGHT"
    return "ACTION: MOVE_FORWARD"


if __name__ == "__main__":
    # تجربة محاكاة لصدى صوتي عاد خلال 0.002 ثانية (مسافة ~34 سم)
    sample_echo = 0.002
    distance = calculate_distance(sample_echo)
    print(f"Detected Distance: {distance:.2f} m")
    print(navigation_decision({"distance_m": distance}))
    print(navigation_decision(None))
