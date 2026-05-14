from pymavlink import mavutil
from threading import Thread, Event, Lock
import time
import math


class DroneController:

    def __init__(self, connection_string, baud=57600):
        self.connection_string = connection_string
        self.baud = baud
        self.master = None

        self.connected = False
        self.armed = False
        self.mode = "UNKNOWN"

        self.altitude_amsl = 0.0
        self.altitude_relative = 0.0
        self.latitude = 0.0
        self.longitude = 0.0
        self.heading = 0.0

        self.gps_fix = 0
        self.num_satellites = 0

        self.battery_voltage = 0.0
        self.battery_remaining = 0

        self.monitor_thread = None
        self.stop_monitoring = Event()

        self.pending_acks = {}
        self.ack_lock = Lock()

        self.debug = True
        self.wait_for_ack = True


    # 🔹 CONNECT
    def connect(self):
        print("Connecting...")

        self.master = mavutil.mavlink_connection(
            self.connection_string,
            baud=self.baud
        )

        self.master.wait_heartbeat()
        self.connected = True

        print("✅ Connected")

        self.start_monitoring()
        self.request_data_streams()


    # 🔹 REQUEST DATA
    def request_data_streams(self):
        self.master.mav.request_data_stream_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            4,
            1
        )


    # 🔹 MONITOR THREAD
    def start_monitoring(self):
        self.stop_monitoring.clear()
        self.monitor_thread = Thread(target=self._monitor, daemon=True)
        self.monitor_thread.start()


    def _monitor(self):
        while not self.stop_monitoring.is_set():
            msg = self.master.recv_match(blocking=False)
            if msg:
                self._process(msg)


    # 🔹 PROCESS DATA
    def _process(self, msg):
        t = msg.get_type()

        if t == "HEARTBEAT":
            self.armed = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0

        elif t == "GLOBAL_POSITION_INT":
            self.latitude = msg.lat / 1e7
            self.longitude = msg.lon / 1e7
            self.altitude_relative = msg.relative_alt / 1000.0
            self.heading = msg.hdg / 100.0

        elif t == "GPS_RAW_INT":
            self.gps_fix = msg.fix_type
            self.num_satellites = msg.satellites_visible

        elif t == "SYS_STATUS":
            self.battery_voltage = msg.voltage_battery / 1000.0
            self.battery_remaining = msg.battery_remaining

        elif t == "COMMAND_ACK":
            with self.ack_lock:
                self.pending_acks[msg.command] = msg.result


    # 🔹 WAIT ACK
    def wait_ack(self, command):
        start = time.time()

        while time.time() - start < 5:
            with self.ack_lock:
                if command in self.pending_acks:
                    result = self.pending_acks.pop(command)
                    return result == mavutil.mavlink.MAV_RESULT_ACCEPTED
            time.sleep(0.05)

        return False


    # 🔹 SEND COMMAND
    def send(self, command, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            command,
            0,
            p1, p2, p3, p4, p5, p6, p7
        )

        return self.wait_ack(command)



    # 🔹 COMMANDS

    def arm(self):
        print("Arming...")
        return self.send(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)


    def disarm(self):
        print("Disarming...")
        return self.send(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)


    def takeoff(self, alt=10, speed=0.8):
        if self.gps_fix < 3:
            print("WARNING: weak GPS")

        self.set_param("MPC_TKO_SPEED", speed)

        target = self.altitude_amsl + alt

        print(f"Taking off {alt}m (relative)")

        return self.send(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0,
            float('nan'),
            float('nan'),
            target
        )


    def land(self,speed = 0.5):
        print("Landing...")
        self.set_param("MPC_LAND_SPEED", speed)
        return self.send(mavutil.mavlink.MAV_CMD_NAV_LAND)
    
    def set_param(self, name, value):
        print(f"[PARAM] {name} = {value}")

        self.master.mav.param_set_send(
            self.master.target_system,
            self.master.target_component,
            name.encode('utf-8'),
            float(value),
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        )

        time.sleep(0.5)


    def status(self):
        print("\n--- STATUS ---")
        print("Armed:", self.armed)
        print("GPS:", self.gps_fix, "Sat:", self.num_satellites)
        print("Lat:", self.latitude, "Lon:", self.longitude)
        print("Alt:", self.altitude_relative)
        print("Heading:", self.heading)
        print("Battery:", self.battery_voltage, "V", self.battery_remaining, "%")


# 🔹 MAIN
drone = DroneController("COM18")
drone.connect()

while True:
    cmd = input(">> ")

    if cmd == "arm":
        drone.arm()

    elif cmd == "disarm":
        drone.disarm()

    elif cmd.startswith("takeoff"):
        alt = float(cmd.split()[1]) if len(cmd.split()) > 1 else 5
        drone.takeoff(alt)

    elif cmd == "land":
        drone.land()

    elif cmd == "status":
        drone.status()

    elif cmd == "exit":
        break