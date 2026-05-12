import RPi.GPIO as GPIO
import time

# --- 설정 ---
IR_PIN = 1
GPIO.setmode(GPIO.BCM)
GPIO.setup(IR_PIN, GPIO.IN)

def is_object_detected():
    """
    IR 센서가 물체를 감지하면 True, 아니면 False를 반환합니다.
    보통 IR 센서는 감지 시 LOW(0)를 출력하므로 로직을 반전시킵니다.
    """
    # 센서 값이 LOW(0)이면 물체가 있는 것이므로 True 반환
    if GPIO.input(IR_PIN) == GPIO.LOW:
        return True
    else:
        return False

# --- 테스트 실행 ---
try:
    print("🚀 IR 센서 테스트 시작...")
    while True:
        if is_object_detected():
            print("⚠️ 물체 감지됨! (True)")
        else:
            print("--- 대기 중 ---")
        
        time.sleep(0.2)  # 너무 빨리 돌지 않도록 0.2초 대기

except KeyboardInterrupt:
    print("👋 종료")
finally:
    GPIO.cleanup()


