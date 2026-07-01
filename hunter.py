import collections
import collections.abc
collections.MutableMapping = collections.abc.MutableMapping

from dronekit import connect, VehicleMode, LocationGlobalRelative
from pymavlink import mavutil
import cv2
import numpy as np
import time

# --- CONFIGURATION ---
TARGET_ALTITUDE = 5  # บินสูง 5 เมตร
CONNECTION_STR = 'tcp:127.0.0.1:5762' # เชื่อมต่อผ่าน Mission Planner

# --- 1. CONNECT ---
print(f"Connecting to vehicle on: {CONNECTION_STR}")
vehicle = connect(CONNECTION_STR, wait_ready=True)

# --- 2. HELPER FUNCTIONS ---
def arm_and_takeoff(aTargetAltitude):
    print("Basic pre-arm checks")
    while not vehicle.is_armable:
        print(" Waiting for vehicle to initialise...")
        time.sleep(1)

    print("Arming motors")
    vehicle.mode = VehicleMode("GUIDED")
    vehicle.armed = True

    while not vehicle.armed:
        print(" Waiting for arming...")
        time.sleep(1)

    print("Taking off!")
    vehicle.simple_takeoff(aTargetAltitude)

    while True:
        print(" Altitude: ", vehicle.location.global_relative_frame.alt)
        if vehicle.location.global_relative_frame.alt >= aTargetAltitude * 0.95:
            print("Reached target altitude")
            break
        time.sleep(1)

def send_yaw_command(angle, speed=10, relative=True):
    # angle: องศาที่ต้องการหมุน (ติดลบ=ซ้าย, บวก=ขวา)
    # speed: ความเร็วในการหมุน (องศา/วินาที) -> ยิ่งน้อยยิ่งนุ่ม
    
    relative_flag = 1 if relative else 0
    
    # Logic แยกทิศทาง (สำคัญมาก!)
    if angle < 0:
        direction = -1 # ทวนเข็ม (ซ้าย)
        target_angle = abs(angle) # แปลงเป็นค่าบวกเพื่อส่งเข้าคำสั่ง
    else:
        direction = 1  # ตามเข็ม (ขวา)
        target_angle = angle

    msg = vehicle.message_factory.command_long_encode(
        0, 0,
        mavutil.mavlink.MAV_CMD_CONDITION_YAW,
        0,
        target_angle, # param 1: องศา (ต้องเป็นบวกเสมอ)
        speed,        # param 2: ความเร็ว (deg/s) <-- ตัวคุมความนุ่ม
        direction,    # param 3: ทิศทาง (-1=ทวนเข็ม, 1=ตามเข็ม)
        relative_flag, 
        0, 0, 0)
    vehicle.send_mavlink(msg)

# --- 3. MAIN MISSION ---
try:
    # เริ่มบินขึ้น
    arm_and_takeoff(TARGET_ALTITUDE)
    print("--- Hunter Mode Activated: Looking for RED target ---")

    cap = cv2.VideoCapture(0) 

    while True:
        ret, frame = cap.read()
        if not ret: break

        frame = cv2.flip(frame, 1) 
        h, w, _ = frame.shape
        center_x = w // 2

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower_red1 = np.array([0, 120, 70])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([170, 120, 70])
        upper_red2 = np.array([180, 255, 255])
        mask = cv2.inRange(hsv, lower_red1, upper_red1) + cv2.inRange(hsv, lower_red2, upper_red2)
        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        
        if contours:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 500:
                M = cv2.moments(c)
                if M["m00"] != 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"])

                    cv2.circle(frame, (cx, cy), 15, (0, 255, 0), 2)
                    cv2.line(frame, (center_x, 0), (center_x, h), (255, 255, 0), 1) 

                    error = cx - center_x 
                    
                    # Deadband: ถ้าอยู่ใกล้ๆ กลางจอ (บวกลบ 40px) ให้หยุดนิ่งๆ (กันสั่น)
                    if abs(error) > 40:
                        
                        # คำนวณมุมที่จะหมุน (Gain = 0.05 คือตัวคูณลดความแรง)
                        # เช่น Error 200px * 0.05 = หมุน 10 องศา
                        turn_angle = error * 0.05 
                        
                        # จำกัดไม่ให้หมุนแรงเกินไป (Max 15 องศาต่อครั้ง)
                        if turn_angle > 15: turn_angle = 15
                        if turn_angle < -15: turn_angle = -15
                        
                        # สั่งหมุน! (Speed = 10 deg/s คือค่อยๆ หมุน)
                        print(f"Tracking: Error {error}px -> Turn {turn_angle:.1f} deg")
                        send_yaw_command(turn_angle, speed=10) 
                        
                    else:
                        print("Locked On (In Deadband)")
                        cv2.putText(frame, "LOCKED", (cx+20, cy), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        cv2.imshow("Smooth Hunter", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

finally:
    cap.release()
    cv2.destroyAllWindows()
    vehicle.close()