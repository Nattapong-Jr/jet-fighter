# --- ส่วนแก้บั๊กสำหรับ Python 3.10+ (สำคัญมาก!) ---
import collections
import collections.abc
collections.MutableMapping = collections.abc.MutableMapping
# ------------------------------------------------

from dronekit import connect, VehicleMode, LocationGlobalRelative
import time

def arm_and_takeoff(target_altitude):
    print("Basic pre-arm checks")
    # รอจนกว่าระบบ Autopilot จะพร้อม
    while not vehicle.is_armable:
        print(" Waiting for vehicle to initialise...")
        time.sleep(1)

    print("Arming motors")
    # เปลี่ยนโหมดเป็น GUIDED (โหมดรับคำสั่ง)
    vehicle.mode = VehicleMode("GUIDED")
    vehicle.armed = True

    while not vehicle.armed:
        print(" Waiting for arming...")
        time.sleep(1)

    print("Taking off!")
    vehicle.simple_takeoff(target_altitude)

    while True:
        print(" Altitude: ", vehicle.location.global_relative_frame.alt)
        if vehicle.location.global_relative_frame.alt >= target_altitude * 0.95:
            print("Reached target altitude")
            break
        time.sleep(1)

# --- เริ่มการเชื่อมต่อ ---
print("Connecting to vehicle...")
# เชื่อมต่อไปที่ SITL (Simulator)
vehicle = connect('tcp:127.0.0.1:5762', wait_ready=True)

# --- เริ่มภารกิจ ---
print("--- Mission Start: Operation Sky Start ---")
arm_and_takeoff(10) # สั่งบินขึ้น 10 เมตร

print("Target reached. Hovering for 10 seconds...")
time.sleep(10)

print("Returning to Launch")
vehicle.mode = VehicleMode("RTL") # บินกลับฐาน

print("Close vehicle object")
vehicle.close()