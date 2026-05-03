# tracker.py
# Requirements: pip install ultralytics opencv-python pyserial numpy

import cv2
import serial
import time
import numpy as np
from ultralytics import YOLO

# ─────────────────────────────────────────────────────
# CONFIG
# ─────────────────────────────────────────────────────
SERIAL_PORT        = 'COM3'
BAUD_RATE          = 115200
MODEL_PATH         = 'best.pt'
CAMERA_INDEX       = 0
TARGET_CLASS       = None

# Only track detections above this confidence (0.0 to 1.0)
CONFIDENCE_THRESHOLD = 0.70

# Servo coordinate limits
COORD_X_MAX   =  25.0
COORD_X_MIN   = -25.0
COORD_Y_MAX   =  20.0
COORD_Y_MIN   = -20.0

# PID tuning
PID_X = dict(Kp=0.03, Ki=0.0003, Kd=0.008)
PID_Y = dict(Kp=0.03, Ki=0.0003, Kd=0.008)

DEAD_ZONE_PX  = 20
SEND_EVERY_N  = 1

# Camera offset — adjust if crosshair doesn't align with turret aim
CAMERA_OFFSET_X = 0
CAMERA_OFFSET_Y = 0
# ─────────────────────────────────────────────────────


class PID:
    def __init__(self, Kp, Ki, Kd, out_min, out_max):
        self.Kp, self.Ki, self.Kd = Kp, Ki, Kd
        self.out_min, self.out_max = out_min, out_max
        self._integral   = 0.0
        self._prev_error = 0.0
        self._prev_time  = None

    def update(self, error):
        now = time.time()
        dt  = (now - self._prev_time) if self._prev_time else 0.033
        self._prev_time = now

        self._integral += error * dt
        self._integral  = np.clip(self._integral,
                                  self.out_min / max(self.Ki, 1e-9),
                                  self.out_max / max(self.Ki, 1e-9))

        derivative       = (error - self._prev_error) / dt if dt > 0 else 0
        self._prev_error = error

        output = self.Kp * error + self.Ki * self._integral + self.Kd * derivative
        return float(np.clip(output, self.out_min, self.out_max))

    def reset(self):
        self._integral   = 0.0
        self._prev_error = 0.0
        self._prev_time  = None


def get_best_detection(results, target_class=None, conf_threshold=0.80):
    """Return highest-confidence detection above the threshold only."""
    best      = None
    best_conf = 0.0

    for result in results:
        boxes = result.boxes
        if boxes is None:
            continue
        for box in boxes:
            cls  = int(box.cls[0])
            conf = float(box.conf[0])

            # Skip anything below confidence threshold
            if conf < conf_threshold:
                continue

            if target_class is not None and cls != target_class:
                continue

            if conf > best_conf:
                best_conf = conf
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                cx = (x1 + x2) / 2
                cy = (y1 + y2) / 2
                best = (cx, cy, conf, int(x1), int(y1), int(x2), int(y2))

    return best


def send_command(ser, x, y):
    cmd = f"T({x:.1f},{y:.1f})\n"
    ser.write(cmd.encode())
    ser.flush()


def main():
    print(f"Loading model: {MODEL_PATH}")
    model = YOLO(MODEL_PATH)

    print(f"Opening serial port: {SERIAL_PORT}")
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
    time.sleep(2)
    ser.reset_input_buffer()

    # Center servos on startup
    print("Centering servos at (0,0) → X:98deg Y:60deg ...")
    send_command(ser, 0.0, 0.0)
    time.sleep(1.0)

    print("Opening camera...")
    cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    frame_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    frame_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

    cx0 = frame_w // 2 + CAMERA_OFFSET_X
    cy0 = frame_h // 2 + CAMERA_OFFSET_Y

    pid_x = PID(**PID_X, out_min=COORD_X_MIN, out_max=COORD_X_MAX)
    pid_y = PID(**PID_Y, out_min=COORD_Y_MIN, out_max=COORD_Y_MAX)

    servo_x, servo_y = 0.0, 0.0

    frame_count  = 0
    lost_frames  = 0
    LOST_TIMEOUT = 30

    print(f"\nConfidence threshold : {CONFIDENCE_THRESHOLD*100:.0f}%")
    print(f"Aiming center        : pixel ({cx0}, {cy0})")
    print(f"X range              : {COORD_X_MIN} to {COORD_X_MAX}")
    print(f"Y range              : {COORD_Y_MIN} to {COORD_Y_MAX}")
    print("Tracker running — press Q to quit\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            print("Camera read failed")
            break

        frame_count += 1

        results = model(frame, verbose=False)
        det = get_best_detection(results, TARGET_CLASS, CONFIDENCE_THRESHOLD)

        if det:
            obj_cx, obj_cy, conf, x1, y1, x2, y2 = det
            lost_frames = 0

            err_x =  (obj_cx - cx0)
            err_y = -(obj_cy - cy0)

            if abs(err_x) < DEAD_ZONE_PX: err_x = 0
            if abs(err_y) < DEAD_ZONE_PX: err_y = 0

            adj_x = pid_x.update(err_x)
            adj_y = pid_y.update(err_y)

            servo_x = float(np.clip(servo_x + adj_x, COORD_X_MIN, COORD_X_MAX))
            servo_y = float(np.clip(servo_y + adj_y, COORD_Y_MIN, COORD_Y_MAX))

            # Box color shifts green→yellow based on confidence
            green = int(255 * conf)
            box_color = (0, green, 255 - green)

            cv2.rectangle(frame, (x1, y1), (x2, y2), box_color, 2)
            cv2.circle(frame, (int(obj_cx), int(obj_cy)), 5, box_color, -1)
            cv2.putText(frame, f"{conf*100:.1f}%", (x1, y1 - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, box_color, 2)
            cv2.line(frame, (cx0, cy0), (int(obj_cx), int(obj_cy)),
                     (0, 255, 255), 1)

        else:
            lost_frames += 1
            pid_x.reset()
            pid_y.reset()

            if lost_frames > LOST_TIMEOUT:
                servo_x *= 0.85
                servo_y *= 0.85
                if abs(servo_x) < 0.5: servo_x = 0.0
                if abs(servo_y) < 0.5: servo_y = 0.0

        # Crosshair at calibrated center
        cv2.drawMarker(frame, (cx0, cy0), (0, 0, 255),
                       cv2.MARKER_CROSS, 30, 2)

        # HUD
        status_text  = f"TRACKING  {conf*100:.1f}%" if det else f"SEARCHING ({lost_frames})"
        status_color = (0, 255, 0) if det else (0, 100, 255)
        cv2.putText(frame, status_text, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, status_color, 2)
        cv2.putText(frame, f"Servo: ({servo_x:.1f}, {servo_y:.1f})", (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.putText(frame, f"Threshold: {CONFIDENCE_THRESHOLD*100:.0f}%  |  Range X:+-{COORD_X_MAX} Y:+-{COORD_Y_MAX}",
                    (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (180, 180, 180), 1)

        if frame_count % SEND_EVERY_N == 0:
            send_command(ser, servo_x, servo_y)

        cv2.imshow("Turret Tracker", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    print("\nReturning to center and closing...")
    send_command(ser, 0.0, 0.0)
    time.sleep(1)
    cap.release()
    ser.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()