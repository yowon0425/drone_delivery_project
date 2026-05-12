import cv2
import numpy as np
import RPi.GPIO as GPIO
import time
import threading

# --- GPIO 설정 ---
IR_PIN = 17
BUZZER_PIN = 18

GPIO.setwarnings(False)
GPIO.setmode(GPIO.BCM)
GPIO.setup(IR_PIN, GPIO.IN)
GPIO.setup(BUZZER_PIN, GPIO.OUT)

# 부저 소리를 키우기 위한 PWM 설정 (2000Hz가 보통 가장 날카롭고 크게 들림)
buzzer_pwm = GPIO.PWM(BUZZER_PIN, 2000) 
is_basket_detected = False

# --- 부저 제어 함수 (쓰레드) ---
def buzzer_control():
    global is_basket_detected
    while True:
        # 1. IR 센서 감지 (연속음 - 삐이이이)
        if GPIO.input(IR_PIN) == GPIO.LOW:
            buzzer_pwm.start(50) # 출력 50%
            time.sleep(0.1)
        # 2. 바구니 감지 (반복음 - 삐 삐 삐)
        elif is_basket_detected:
            buzzer_pwm.start(50)
            time.sleep(0.1)
            buzzer_pwm.stop()
            time.sleep(0.1)
        else:
            buzzer_pwm.stop()
            time.sleep(0.1)

# 부저 쓰레드 시작
threading.Thread(target=buzzer_control, daemon=True).start()

# --- YOLO ONNX 설정 ---
model_path = "best.onnx"
classes = ["basket"] 

net = cv2.dnn.readNetFromONNX(model_path)
net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)

# 웹캠 1번 연결
cap = cv2.VideoCapture(1, cv2.CAP_V4L2)

print("🚀 시스템 가동 중... (종료하려면 'q')")

try:
    while True:
        ret, frame = cap.read()
        if not ret:
            break

        # [중요] 모델 에러 방지를 위해 640x640 고정
        blob = cv2.dnn.blobFromImage(frame, 1/255.0, (640, 640), swapRB=True, crop=False)
        net.setInput(blob)
        preds = net.forward()

        # 출력 포맷 교정 (v8/v11 대응)
        if preds.shape[1] < preds.shape[2]:
            preds = preds[0].T

        current_found = False
        img_h, img_w = frame.shape[:2]

        for row in preds:
            scores = row[4:]
            class_id = np.argmax(scores)
            confidence = scores[class_id]

            if confidence > 0.5:
                current_found = True
                
                # 좌표 계산
                cx, cy, w, h = row[0:4]
                x = int((cx - w/2) * img_w / 640)
                y = int((cy - h/2) * img_h / 640)
                rw = int(w * img_w / 640)
                rh = int(h * img_h / 640)

                cv2.rectangle(frame, (x, y), (x+rw, y+rh), (0, 0, 255), 2)
                cv2.putText(frame, f"Basket {confidence:.2f}", (x, y-10), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

        is_basket_detected = current_found

        cv2.imshow("Smart Detection", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

except Exception as e:
    print(f"❌ 에러 발생: {e}")

finally:
    buzzer_pwm.stop()
    cap.release()
    cv2.destroyAllWindows()
    GPIO.cleanup()
    print("👋 시스템 종료")


