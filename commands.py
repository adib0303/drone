from pymavlink import mavutil
import math
import time
from pymavlink import mavutil
import time

# 🔹 Connect (change COM3 বা UDP)


# 🔹 ARM
def arm(master):
    print("Arming...")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1, 0, 0, 0, 0, 0, 0
    )
    time.sleep(2)

# 🔹 DISARM
def disarm(master):
    print("Disarming...")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        0, 0, 0, 0, 0, 0, 0
    )
    time.sleep(2)

# 🔹 TAKEOFF
def takeoff(master, alt=5):
    print(f"Taking off to {alt}m")

    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0, 0, 0, 0,
        0, 0, alt
    )
    time.sleep(5)

# 🔹 LAND
def land(master):
    print("Landing...")

    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND,
        0,
        0, 0, 0, 0,
        0, 0, 0
    )
    time.sleep(5)
