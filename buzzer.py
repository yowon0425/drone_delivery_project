import RPi.GPIO as GPIO
import time
import logging

# --- GPIO 번호 설정 ---
TRIG = 11
ECHO = 12
BUZZER_PIN = 26  # 이전에 사용하던 부저 핀 번호

# 로그 설정
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s - %(message)s"
)

GPIO.setwarnings(False)
GPIO.setmode(GPIO.BCM)
GPIO.setup(TRIG, GPIO.OUT)
GPIO.setup(ECHO, GPIO.IN)
GPIO.setup(BUZZER_PIN, GPIO.OUT)

# 부저 PWM 설정 (2000Hz)
buzzer_pwm = GPIO.PWM(BUZZER_PIN, 2000)
is_buzzer_on = False

GPIO.output(TRIG, False)
logging.info("🚀 센서 안정화 중 (2초)...")
time.sleep(2)

try:
    while True:
        # 1. 트리거 펄스 발생
        GPIO.output(TRIG, True)
        time.sleep(0.00001)  # 10us
        GPIO.output(TRIG, False)

        # 2. Echo 응답 시간 측정
        # 타임아웃 처리를 추가하여 무한 루프 방지
        timeout = time.time()
        while GPIO.input(ECHO) == 0:
            pulse_start = time.time()
            if pulse_start - timeout > 0.1: break # 0.1초 넘으면 탈출

        while GPIO.input(ECHO) == 1:
            pulse_end = time.time()

        # 3. 거리 계산
        pulse_duration = pulse_end - pulse_start
        distance = pulse_duration * 34300 / 2

        # 4. 거리 출력 및 부저 제어 (20cm 기준)
        if distance <= 20:
            logging.info(f"⚠️ 경고! 물체 감지: {distance:.2f} cm")
            if not is_buzzer_on:
                buzzer_pwm.start(50)  # 부저 켜기 (Duty Cycle 50%)
                is_buzzer_on = True
        else:
            logging.info(f"Distance: {distance:.2f} cm")
            if is_buzzer_on:
                buzzer_pwm.stop()     # 부저 끄기
                is_buzzer_on = False

        time.sleep(0.2) # 응답성을 위해 대기 시간을 0.2초로 단축

except KeyboardInterrupt:
    logging.info("Measurement stopped by User")
finally:
    buzzer_pwm.stop()
    GPIO.cleanup()
    logging.info("👋 시스템 종료")

