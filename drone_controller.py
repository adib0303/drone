#!/usr/bin/env python3
"""
Drone Controller - Terminal-based PX4 Drone Control
Mimics QGroundControl's command structure for Pixhawk 6C with PX4 firmware
Optimized for Windows
"""

import sys
import time
import math
import os
from turtle import speed
from pymavlink import mavutil
from threading import Thread, Event, Lock
import argparse
import asyncio
from mavsdk_test import run_mavsdk_mission


def test_mavsdk():
    asyncio.run(run_mavsdk_mission())

# Windows-specific imports
if sys.platform == 'win32':
    try:
        import serial.tools.list_ports
        WINDOWS_SERIAL_AVAILABLE = True
    except ImportError:
        WINDOWS_SERIAL_AVAILABLE = False
        print("[WARNING] pyserial not installed. Install with: pip install pyserial")
    
    # Enable ANSI color support on Windows 10+
    try:
        import ctypes
        kernel32 = ctypes.windll.kernel32
        kernel32.SetConsoleMode(kernel32.GetStdHandle(-11), 7)
    except:
        pass


class Colors:
    """ANSI color codes for Windows terminal"""
    HEADER = '\033[95m'
    OKBLUE = '\033[94m'
    OKCYAN = '\033[96m'
    OKGREEN = '\033[92m'
    WARNING = '\033[93m'
    FAIL = '\033[91m'
    ENDC = '\033[0m'
    BOLD = '\033[1m'
    UNDERLINE = '\033[4m'
    
    @staticmethod
    def disable():
        Colors.HEADER = ''
        Colors.OKBLUE = ''
        Colors.OKCYAN = ''
        Colors.OKGREEN = ''
        Colors.WARNING = ''
        Colors.FAIL = ''
        Colors.ENDC = ''
        Colors.BOLD = ''
        Colors.UNDERLINE = ''


class DroneController:
    """Main drone controller class"""
    
    def __init__(self, connection_string, baud=57600, wait_for_ack=True):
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
        
        # Monitoring thread
        self.monitor_thread = None
        self.stop_monitoring = Event()
        
        # Command ACK handling
        self.pending_acks = {}  # Store pending ACKs: {command_id: result}
        self.ack_lock = Lock()
        
        # Debug mode
        self.debug = True
        
        # ACK waiting (can be disabled for faster operation)
        self.wait_for_ack = wait_for_ack
        
        # Windows-specific: Clear screen on start
        if sys.platform == 'win32':
            os.system('cls')
        else:
            os.system('clear')
        
    def connect(self):
        """Connect to the drone"""
        print(f"{Colors.OKCYAN}[INFO] Connecting to drone at {self.connection_string}...{Colors.ENDC}")
        
        try:
            if self.connection_string.startswith('COM') or self.connection_string.startswith('/dev/'):
                # Serial connection
                self.master = mavutil.mavlink_connection(self.connection_string, baud=self.baud)
            else:
                # UDP/TCP connection
                self.master = mavutil.mavlink_connection(self.connection_string)
            
            # Wait for heartbeat
            print(f"{Colors.OKCYAN}[INFO] Waiting for heartbeat...{Colors.ENDC}")
            self.master.wait_heartbeat(timeout=10)
            
            self.connected = True
            print(f"{Colors.OKGREEN}[SUCCESS] Connected!{Colors.ENDC}")
            print(f"{Colors.OKCYAN}[INFO] System ID: {self.master.target_system}{Colors.ENDC}")
            print(f"{Colors.OKCYAN}[INFO] Component ID: {self.master.target_component}{Colors.ENDC}")
            
            # Check if connected to telemetry radio (System ID 0) instead of Pixhawk
            if self.master.target_system == 0:
                print(f"{Colors.WARNING}[WARNING] Connected to telemetry radio (System ID: 0), not Pixhawk!{Colors.ENDC}")
                print(f"{Colors.WARNING}[INFO] Waiting for Pixhawk heartbeat (System ID: 1)...{Colors.ENDC}")
                
                # Try to wait for Pixhawk heartbeat
                start_time = time.time()
                while time.time() - start_time < 10:
                    msg = self.master.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
                    if msg and msg.get_srcSystem() == 1:
                        print(f"{Colors.OKGREEN}[SUCCESS] Found Pixhawk! System ID: 1{Colors.ENDC}")
                        # Update target to Pixhawk
                        self.master.target_system = 1
                        self.master.target_component = 1
                        break
                else:
                    print(f"{Colors.FAIL}[ERROR] Pixhawk not found!{Colors.ENDC}")
                    print(f"{Colors.WARNING}[TIP] Make sure:{Colors.ENDC}")
                    print(f"  1. Pixhawk is powered on (battery connected)")
                    print(f"  2. Telemetry radio is connected to TELEM1 port")
                    print(f"  3. Both telemetry radios are paired (green LEDs blinking)")
                    print(f"  4. Wait 10 seconds after power on")
                    print(f"\n{Colors.WARNING}[INFO] Continuing with telemetry radio connection...{Colors.ENDC}")
                    print(f"{Colors.WARNING}[INFO] You can check status but commands may not work.{Colors.ENDC}\n")
            
            # Start monitoring thread
            self.start_monitoring()
            
            # Request data streams
            self.request_data_streams()
            
            return True
            
        except Exception as e:
            print(f"{Colors.FAIL}[ERROR] Connection failed: {e}{Colors.ENDC}")
            if sys.platform == 'win32' and 'COM' in self.connection_string:
                print(f"{Colors.WARNING}[TIP] Check COM port in Device Manager{Colors.ENDC}")
                print(f"{Colors.WARNING}[TIP] Try running: python drone_controller.py --list-ports{Colors.ENDC}")
            return False
    
    def request_data_streams(self):
        """Request telemetry data streams from drone"""
        if self.debug:
            print("[DEBUG] Requesting data streams...")
        
        # Request all data streams at 4Hz
        self.master.mav.request_data_stream_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            4,  # Hz
            1   # Start
        )
    
    def start_monitoring(self):
        """Start background thread to monitor telemetry"""
        self.stop_monitoring.clear()
        self.monitor_thread = Thread(target=self._monitor_telemetry, daemon=True)
        self.monitor_thread.start()
    
    def _monitor_telemetry(self):
        """Background thread to receive and process telemetry"""
        while not self.stop_monitoring.is_set():
            try:
                msg = self.master.recv_match(blocking=False, timeout=0.1)
                if msg:
                    self._process_message(msg)
            except Exception as e:
                if self.debug:
                    print(f"[DEBUG] Telemetry error: {e}")
    
    def _process_message(self, msg):
        """Process incoming MAVLink messages"""
        msg_type = msg.get_type()
        
        if msg_type == 'HEARTBEAT':
            self.armed = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
            # Decode flight mode (PX4 specific)
            self.mode = self._decode_px4_mode(msg.custom_mode)
            
        elif msg_type == 'GLOBAL_POSITION_INT':
            self.latitude = msg.lat / 1e7
            self.longitude = msg.lon / 1e7
            self.altitude_amsl = msg.alt / 1000.0  # mm to meters
            self.altitude_relative = msg.relative_alt / 1000.0
            self.heading = msg.hdg / 100.0  # centidegrees to degrees
            
        elif msg_type == 'GPS_RAW_INT':
            self.gps_fix = msg.fix_type
            self.num_satellites = msg.satellites_visible
            
        elif msg_type == 'SYS_STATUS':
            self.battery_voltage = msg.voltage_battery / 1000.0  # mV to V
            self.battery_remaining = msg.battery_remaining
        
        elif msg_type == 'COMMAND_ACK':
            # Store ACK for command sender to retrieve
            with self.ack_lock:
                self.pending_acks[msg.command] = {
                    'result': msg.result,
                    'component': msg.get_srcComponent(),
                    'timestamp': time.time()
                }
            if self.debug:
                print(f"[DEBUG] Received ACK: command={msg.command}, result={msg.result}, component={msg.get_srcComponent()}")
    
    def _decode_px4_mode(self, custom_mode):
        """Decode PX4 custom mode to human-readable string"""
        # PX4 main modes
        main_mode = (custom_mode >> 16) & 0xFF
        sub_mode = (custom_mode >> 24) & 0xFF
        
        modes = {
            1: "MANUAL",
            2: "ALTCTL",
            3: "POSCTL",
            4: "AUTO",
            5: "ACRO",
            6: "OFFBOARD",
            7: "STABILIZED",
            8: "RATTITUDE",
        }

        if main_mode == 4 and sub_mode == 5:
            return "RTL"

        return modes.get(main_mode, f"UNKNOWN({main_mode}:{sub_mode})")
    
    def send_command_long(self, command, param1=0, param2=0, param3=0, param4=0, 
                         param5=0, param6=0, param7=0, confirmation=0):
        """
        Send MAVLink COMMAND_LONG message
        Mimics QGroundControl's MavCommandQueue::_sendFromList()
        """
        if not self.connected:
            print(f"{Colors.FAIL}[ERROR] Not connected to drone{Colors.ENDC}")
            return False
        
        if self.debug:
            print(f"[DEBUG] Sending command: {command}")
            print(f"[DEBUG] Params: {param1}, {param2}, {param3}, {param4}, {param5}, {param6}, {param7}")
        
        # Use component ID 1 (autopilot) for commands, even if target_component is 0
        target_comp = 1 if self.master.target_component == 0 else self.master.target_component
        
        self.master.mav.command_long_send(
            self.master.target_system,      # target_system
            target_comp,                    # target_component (force to 1 for autopilot)
            command,                        # command
            confirmation,                   # confirmation
            param1, param2, param3, param4,
            param5, param6, param7
        )
        
        # Wait for acknowledgment (if enabled)
        if self.wait_for_ack:
            return self._wait_for_command_ack(command)
        else:
            # No ACK waiting - assume success and verify with status
            print(f"{Colors.OKGREEN}[SENT] Command {command} sent (check 'status' to verify){Colors.ENDC}")
            time.sleep(0.5)  # Small delay for command to process
            return True
    
    def _wait_for_command_ack(self, command, timeout=5.0):
        """Wait for COMMAND_ACK message from background thread"""
        start_time = time.time()
        
        if self.debug:
            print(f"[DEBUG] Waiting for ACK for command {command}...")
        
        while time.time() - start_time < timeout:
            # Check if ACK was received by background thread
            with self.ack_lock:
                if command in self.pending_acks:
                    ack_data = self.pending_acks.pop(command)
                    result = ack_data['result']
                    
                    if self.debug:
                        print(f"[DEBUG] Found ACK: result={result}, component={ack_data['component']}")
                    
                    if result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                        print(f"{Colors.OKGREEN}[SUCCESS] Command {command} accepted{Colors.ENDC}")
                        return True
                    elif result == mavutil.mavlink.MAV_RESULT_DENIED:
                        print(f"{Colors.FAIL}[ERROR] Command {command} denied{Colors.ENDC}")
                        return False
                    elif result == mavutil.mavlink.MAV_RESULT_UNSUPPORTED:
                        print(f"{Colors.FAIL}[ERROR] Command {command} unsupported{Colors.ENDC}")
                        return False
                    elif result == mavutil.mavlink.MAV_RESULT_FAILED:
                        print(f"{Colors.FAIL}[ERROR] Command {command} failed{Colors.ENDC}")
                        return False
                    elif result == mavutil.mavlink.MAV_RESULT_IN_PROGRESS:
                        if self.debug:
                            print(f"[DEBUG] Command {command} in progress...")
                        # Put it back and continue waiting
                        self.pending_acks[command] = ack_data
            
            # Small delay to avoid busy waiting
            time.sleep(0.05)
        
        # Timeout
        print(f"{Colors.FAIL}[ERROR] Command {command} timeout (no ACK received){Colors.ENDC}")
        
        # Clean up old ACKs
        with self.ack_lock:
            if command in self.pending_acks:
                del self.pending_acks[command]
        
        return False
    
    def get_status(self):
        """Print current drone status"""
        print("\n" + Colors.BOLD + "="*60)
        print("DRONE STATUS")
        print("="*60 + Colors.ENDC)
        
        # Connection status
        conn_color = Colors.OKGREEN if self.connected else Colors.FAIL
        print(f"Connected:    {conn_color}{'YES' if self.connected else 'NO'}{Colors.ENDC}")
        
        # Armed status
        armed_color = Colors.WARNING if self.armed else Colors.OKGREEN
        print(f"Armed:        {armed_color}{'YES' if self.armed else 'NO'}{Colors.ENDC}")
        
        # Mode
        print(f"Mode:         {Colors.OKCYAN}{self.mode}{Colors.ENDC}")
        
        # GPS status
        gps_color = Colors.OKGREEN if self.gps_fix >= 3 else Colors.WARNING
        print(f"GPS Fix:      {gps_color}{self.gps_fix} ({self.num_satellites} satellites){Colors.ENDC}")
        
        # Position
        print(f"Position:     {self.latitude:.6f}, {self.longitude:.6f}")
        print(f"Altitude:     {self.altitude_relative:.2f}m (relative), {self.altitude_amsl:.2f}m (AMSL)")
        print(f"Heading:      {self.heading:.1f}°")
        
        # Battery status
        battery_color = Colors.OKGREEN if self.battery_remaining > 30 else Colors.WARNING
        if self.battery_remaining < 20:
            battery_color = Colors.FAIL
        print(f"Battery:      {battery_color}{self.battery_voltage:.2f}V ({self.battery_remaining}%){Colors.ENDC}")
        
        print(Colors.BOLD + "="*60 + Colors.ENDC + "\n")
    
    # ========================================================================
    # COMMAND IMPLEMENTATIONS (Mimicking QGroundControl)
    # ========================================================================
    
    def arm(self):
        """
        ARM the drone
        Mimics: Vehicle::armed = true
        """
        print(f"{Colors.OKCYAN}[CMD] Arming drone...{Colors.ENDC}")
        
        # Check GPS fix
        if self.gps_fix < 3:
            print(f"{Colors.WARNING}[WARNING] GPS fix type is {self.gps_fix} (need 3D fix){Colors.ENDC}")
        
        # MAV_CMD_COMPONENT_ARM_DISARM (400)
        result = self.send_command_long(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            param1=1,  # 1 = ARM
            param2=0   # 0 = normal arm (not force)
        )
        
        if result:
            time.sleep(0.5)
            if self.armed:
                print(f"{Colors.OKGREEN}[SUCCESS] Drone armed!{Colors.ENDC}")
            else:
                print(f"{Colors.WARNING}[WARNING] Command accepted but drone not armed yet{Colors.ENDC}")
        
        return result
    
    def disarm(self):
        """
        DISARM the drone
        Mimics: Vehicle::armed = false
        """
        print(f"{Colors.OKCYAN}[CMD] Disarming drone...{Colors.ENDC}")
        
        # MAV_CMD_COMPONENT_ARM_DISARM (400)
        result = self.send_command_long(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            param1=0,  # 0 = DISARM
            param2=0
        )
        
        if result:
            time.sleep(0.5)
            if not self.armed:
                print(f"{Colors.OKGREEN}[SUCCESS] Drone disarmed!{Colors.ENDC}")
        
        return result
    
    def takeoff(self, altitude_meters=10.0):
        """
        TAKEOFF command
        Mimics: PX4FirmwarePlugin::guidedModeTakeoff()
        Uses AMSL altitude like PX4
        """
        print(f"{Colors.OKCYAN}[CMD] Taking off to {altitude_meters}m...{Colors.ENDC}")
        
        # Check GPS position known
        if self.altitude_amsl == 0.0 or math.isnan(self.altitude_amsl):
            print(f"{Colors.FAIL}[ERROR] Unable to takeoff, vehicle position not known{Colors.ENDC}")
            return False
        
        # Calculate target altitude in AMSL (like PX4FirmwarePlugin does)
        takeoff_alt_amsl = self.altitude_amsl + altitude_meters
        
        if self.debug:
            print(f"[DEBUG] Current AMSL: {self.altitude_amsl:.2f}m")
            print(f"[DEBUG] Target AMSL: {takeoff_alt_amsl:.2f}m")
        
        # MAV_CMD_NAV_TAKEOFF (22)
        result = self.send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            param1=-1,              # Pitch angle (-1 = default)
            param2=0,               # Empty
            param3=0,               # Empty
            param4=0,               # Yaw angle (0 = current)
            param5=float('nan'),    # Latitude (NAN = current)
            param6=float('nan'),    # Longitude (NAN = current)
            param7=takeoff_alt_amsl # Target altitude AMSL
        )
        
        if result:
            print(f"{Colors.OKGREEN}[SUCCESS] Takeoff command sent! Climbing to {altitude_meters}m...{Colors.ENDC}")
        
        return result
    
    def land(self,speed=0.5):
        """
        LAND command
        Mimics: PX4FirmwarePlugin::guidedModeLand()
        """
        print("[CMD] Landing...")
              # MAV_CMD_NAV_LAND (21)
        result = self.send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            param1=0,               # Abort altitude (0 = use default)
            param2=0,               # Land mode (0 = default)
            param3=0,               # Empty
            param4=float('nan'),    # Yaw angle (NAN = current)
            param5=float('nan'),    # Latitude (NAN = current)
            param6=float('nan'),    # Longitude (NAN = current)
            param7=0                # Altitude (0 = ground)
        )
        
        if result:
            print("[SUCCESS] Landing command sent!")
        
        return result
    
    def rtl(self):
        """
        Return to Launch
        Mimics: PX4FirmwarePlugin::guidedModeRTL()
        """
        print("[CMD] Returning to launch...")

        result = self.set_mode("RTL")

        if result:
            print("[SUCCESS] RTL mode requested!")

        return result
    
    def goto_location(self, lat, lon, alt_relative):
        """
        Go to specific location
        Mimics: PX4FirmwarePlugin::guidedModeGotoLocation()
        """
        print(f"[CMD] Going to location: {lat:.6f}, {lon:.6f}, {alt_relative}m")
        
        # Calculate AMSL altitude
        alt_amsl = self.altitude_amsl - self.altitude_relative + alt_relative
        
        if self.debug:
            print(f"[DEBUG] Target AMSL: {alt_amsl:.2f}m")
        
        # MAV_CMD_DO_REPOSITION (192)
        result = self.send_command_long(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            param1=-1,  # Ground speed (-1 = default)
            param2=mavutil.mavlink.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE,
            param3=0,   # Loiter radius
            param4=float('nan'),  # Yaw (NAN = current)
            param5=lat,
            param6=lon,
            param7=alt_amsl
        )
        
        if result:
            print("[SUCCESS] Goto command sent!")
        
        return result
    def compute_forward_waypoint(self, distance):
        print("[CALC] Computing waypoint")

        R = 6378137
        heading = math.radians(self.heading)

        north = distance * math.cos(heading)
        east  = distance * math.sin(heading)

        lat = math.radians(self.latitude)
        lon = math.radians(self.longitude)

        new_lat = math.degrees(lat + north / R)
        new_lon = math.degrees(lon + east / (R * math.cos(lat)))

        alt = 10  # Keep same relative altitude
         

        return new_lat, new_lon, alt
    
    def ssend_single_waypoint_mission(self, lat, lon, alt):

        
        print("[MISSION] Sending waypoint mission")

        # ---------- clear mission ----------
        self.master.mav.mission_clear_all_send(
            self.master.target_system,
            self.master.target_component
        )

        time.sleep(0.5)

        # ---------- send count ----------
        self.master.mav.mission_count_send(
            self.master.target_system,
            self.master.target_component,
            1
        )

        # ---------- wait request ----------
        req = self.master.recv_match(
            type='MISSION_REQUEST_INT',
            blocking=True,
            timeout=5
        )

        if not req:
            print("[ERROR] No mission request")
            return False

        # ---------- send mission item ----------
        self.master.mav.mission_item_int_send(
            self.master.target_system,
            self.master.target_component,
            0,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            1,  # current
            1,  # autocontinue
            0, 0, 0, 0,
            int(lat * 1e7),
            int(lon * 1e7),
            float(alt)
        )

        # ---------- ACK ----------
        ack = self.master.recv_match(
            type='MISSION_ACK',
            blocking=True,
            timeout=5
        )

        if ack:
            print("[SUCCESS] Mission uploaded")

        # ---------- start mission ----------
        self.set_mode("AUTO")
        time.sleep(2)

        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_MISSION_START,
            0,
            0, 1, 0, 0, 0, 0, 0
        )

        print("[EXEC] Mission started")
        return True
    def forward_waypoint(self, distance=5):

        lat, lon, alt = self.compute_forward_waypoint(distance)

        return self.send_single_waypoint_mission(lat, lon, alt)
    
    def forward(self, distance_meters):
        """
        Move forward by specified distance
        Calculates new position based on current heading
        """
        print(f"[CMD] Moving forward {distance_meters}m...")
        
        # Calculate new position based on heading
        # Earth radius in meters
        R = 6371000
        
        # Convert heading to radians
        bearing = math.radians(self.heading)
        
        # Current position in radians
        lat1 = math.radians(self.latitude)
        lon1 = math.radians(self.longitude)
        
        # Calculate new position
        lat2 = lat1 + (distance_meters * math.cos(bearing)) / R
        lon2 = lon1 + (distance_meters * math.sin(bearing)) / (R * math.cos(lat1))
        
        # Convert back to degrees
        new_lat = math.degrees(lat2)
        new_lon = math.degrees(lon2)
        
        if self.debug:
            print(f"[DEBUG] Current: {self.latitude:.6f}, {self.longitude:.6f}")
            print(f"[DEBUG] Heading: {self.heading:.1f}°")
            print(f"[DEBUG] New position: {new_lat:.6f}, {new_lon:.6f}")
        
        return self.goto_location(new_lat, new_lon, self.altitude_relative)
    
    def circle(self, radius_meters, turns=1):
        """
        Orbit in a circle
        Mimics QGroundControl's guidedModeOrbit implementation
        EXACTLY matches Vehicle::guidedModeOrbit() from QGroundControl
        """
        print(f"{Colors.OKCYAN}[CMD] Orbiting with radius {radius_meters}m, {turns} turn(s)...{Colors.ENDC}")
        
        # Check position is known
        if self.latitude == 0.0 or self.longitude == 0.0:
            print(f"{Colors.FAIL}[ERROR] Position not known, cannot orbit{Colors.ENDC}")
            return False
        
        # CRITICAL FIX: Use RELATIVE altitude to prevent helix/spiral behavior
        # MAV_FRAME_GLOBAL_RELATIVE_ALT locks altitude relative to home position
        orbit_alt_relative = self.altitude_relative
        
        if self.debug:
            print(f"[DEBUG] Orbit center: {self.latitude:.6f}, {self.longitude:.6f}")
            print(f"[DEBUG] Current altitude AMSL: {self.altitude_amsl:.2f}m")
            print(f"[DEBUG] Current altitude relative: {orbit_alt_relative:.2f}m (USING THIS)")
            print(f"[DEBUG] Orbit radius: {radius_meters}m")
        
        # MAV_CMD_DO_ORBIT = 34
        # Yaw behavior: 1 = face center of circle (most stable)
        # PX4 orbit yaw behaviors:
        #   0 = hold initial yaw
        #   1 = face center of circle (RECOMMENDED - prevents drift)
        #   2 = face away from center
        #   3 = face direction of travel
        MAV_CMD_DO_ORBIT = 34
        ORBIT_YAW_BEHAVIOUR_FACE_CENTER = 1
        
        # Send using COMMAND_INT for precision
        if self.debug:
            print(f"[DEBUG] Sending COMMAND_INT: MAV_CMD_DO_ORBIT (34)")
            print(f"[DEBUG] Frame: MAV_FRAME_GLOBAL_RELATIVE_ALT (FIX for helix)")
            print(f"[DEBUG] Params: radius={radius_meters}, velocity=NaN, yaw=1 (face center), orbits=NaN")
            print(f"[DEBUG] Position: lat={int(self.latitude * 1e7)}, lon={int(self.longitude * 1e7)}, alt={orbit_alt_relative}")
        
        self.master.mav.command_int_send(
            self.master.target_system,
            1,  # target_component (autopilot)
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,  # FIXED: use relative altitude frame
            MAV_CMD_DO_ORBIT,  # command
            0,  # current
            0,  # autocontinue
            radius_meters,  # param1: radius (meters)
            float('nan'),  # param2: velocity (NaN = use vehicle default)
            ORBIT_YAW_BEHAVIOUR_FACE_CENTER,  # param3: yaw behavior (1 = face center)
            float('nan'),  # param4: orbits (NaN = vehicle default, usually infinite)
            int(self.latitude * 1e7),  # param5: latitude (int, scaled by 1e7)
            int(self.longitude * 1e7),  # param6: longitude (int, scaled by 1e7)
            orbit_alt_relative  # param7: altitude RELATIVE (prevents helix/spiral)
        )
        
        # Wait for ACK
        result = self._wait_for_command_ack(MAV_CMD_DO_ORBIT)
        
        if result:
            print(f"{Colors.OKGREEN}[SUCCESS] Circle command sent!{Colors.ENDC}")
            print(f"{Colors.OKCYAN}[INFO] Drone will orbit at {radius_meters}m radius maintaining {orbit_alt_relative:.1f}m altitude{Colors.ENDC}")
            print(f"{Colors.OKCYAN}[INFO] Yaw will face center of circle to maintain stable orbit{Colors.ENDC}")
            print(f"{Colors.WARNING}[TIP] To stop orbiting, use 'land' or 'mode POSCTL'{Colors.ENDC}")
        
        return result
    def loiter(self, radius_meters=10.0, duration_seconds=30):
        """
        Loiter (circle indefinitely) at current position
        Alternative to circle command
        """
        print(f"{Colors.OKCYAN}[CMD] Loitering with radius {radius_meters}m for {duration_seconds}s...{Colors.ENDC}")
        
        # MAV_CMD_NAV_LOITER_TIME = 19
        result = self.send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_LOITER_TIME,
            param1=duration_seconds,        # Loiter time (seconds)
            param2=0,                       # Empty
            param3=radius_meters,           # Radius (meters)
            param4=0,                       # Xtrack location
            param5=self.latitude,           # Latitude
            param6=self.longitude,          # Longitude
            param7=self.altitude_relative   # Altitude
        )
        
        if result:
            print(f"{Colors.OKGREEN}[SUCCESS] Loiter command sent!{Colors.ENDC}")
        
        return result
    
    def halfcircle(self, radius_meters):
        """
        Orbit in a half circle (180 degrees)
        Uses MAV_CMD_NAV_LOITER_TURNS for compatibility
        """
        print(f"{Colors.OKCYAN}[CMD] Half-circle with radius {radius_meters}m...{Colors.ENDC}")
        
        # Use loiter turns command (more compatible)
        # MAV_CMD_NAV_LOITER_TURNS = 18
        result = self.send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_LOITER_TURNS,
            param1=0.5,                     # Number of turns (0.5 = half circle)
            param2=0,                       # Leave loiter circle (0 = no)
            param3=radius_meters,           # Radius
            param4=0,                       # Xtrack location (0 = center)
            param5=self.latitude,           # Latitude
            param6=self.longitude,          # Longitude
            param7=self.altitude_relative   # Altitude
        )
        
        if result:
            print(f"{Colors.OKGREEN}[SUCCESS] Half-circle command sent!{Colors.ENDC}")
        
        return result
    def takeoff_land_mission(self, lat, lon, takeoff_alt=10):

        print("[MISSION] TAKEOFF → FORWARD → RTL mission")

        master = self.master

        # ---------- check position ----------
        if self.latitude == 0.0 or self.longitude == 0.0:
            print("[ERROR] Position not known")
            return False

        print(f"[CHECK] Armed: {self.armed}")
        print(f"[CHECK] GPS Fix: {self.gps_fix}")
        print(f"[CHECK] Mode: {self.mode}")

        if self.gps_fix < 3:
            print("[ERROR] No GPS fix")
            return False

        # ---------- ARM ----------
        if not self.armed:
            print("[STEP] Arming...")
            if not self.arm():
                return False

            arm_deadline = time.time() + 8
            while not self.armed and time.time() < arm_deadline:
                time.sleep(0.1)

            if not self.armed:
                print("[ERROR] Drone did not arm in time")
                return False

        # ---------- ensure mission mode ----------
        if self.mode != "AUTO":
            print("[STEP] Setting AUTO mode...")
            self.set_mode("AUTO")
            mode_deadline = time.time() + 5
            while self.mode != "AUTO" and time.time() < mode_deadline:
                time.sleep(0.1)

        monitoring_was_running = self.monitor_thread is not None and self.monitor_thread.is_alive()
        if monitoring_was_running:
            self.stop_monitoring.set()
            self.monitor_thread.join(timeout=2)

        try:
            # ---------- clear mission ----------
            print("[STEP] Clearing mission...")
            master.mav.mission_clear_all_send(
                master.target_system,
                master.target_component
            )

            time.sleep(0.5)

            # ---------- send mission count ----------
            print("[STEP] Sending mission count (2 items)...")
            master.mav.mission_count_send(
                master.target_system,
                master.target_component,
                2
            )

            def wait_for_mission_request(expected_seq, timeout=10):
                deadline = time.time() + timeout
                while time.time() < deadline:
                    msg = master.recv_match(
                        type=['MISSION_REQUEST_INT', 'MISSION_REQUEST'],
                        blocking=True,
                        timeout=1
                    )
                    if not msg:
                        continue

                    if hasattr(msg, 'seq') and msg.seq == expected_seq:
                        return msg

                    if self.debug:
                        print(f"[DEBUG] Ignoring mission request seq={getattr(msg, 'seq', 'unknown')} (expected {expected_seq})")

                return None

            # ======================================================
            # ITEM 1: TAKEOFF
            # ======================================================
            print("[STEP] Waiting TAKEOFF request...")

            msg = wait_for_mission_request(0, timeout=10)

            if not msg:
                print("❌ No TAKEOFF request")
                return False

            print(f"[DEBUG] TAKEOFF seq={msg.seq}")

            master.mav.mission_item_int_send(
                master.target_system,
                master.target_component,
                0,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                1, 1,
                0, 0, 0, 0,
                int(lat * 1e7),
                int(lon * 1e7),
                float(takeoff_alt)
            )

            # ======================================================
            # ITEM 2: WAYPOINT 5m forward
            # ======================================================
            print("[STEP] Waiting WAYPOINT request...")

            msg = wait_for_mission_request(1, timeout=10)

            if not msg:
                print("❌ No WAYPOINT request")
                return False

            print(f"[DEBUG] WAYPOINT seq={msg.seq}")

            forward_lat, forward_lon, forward_alt = self.compute_forward_waypoint(distance=5)

            master.mav.mission_item_int_send(
                master.target_system,
                master.target_component,
                1,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                1, 1,
                0, 0, 0, 0,
                int(forward_lat * 1e7),
                int(forward_lon * 1e7),
                float(forward_alt)
            )

            # ---------- wait ACK ----------
            print("[STEP] Waiting mission ACK...")

            ack = master.recv_match(
                type='MISSION_ACK',
                blocking=True,
                timeout=10
            )

            if not ack:
                print("❌ No ACK received")
                return False

            if ack.type != 0:
                print(f"❌ Mission rejected: {ack.type}")
                return False

            print("✅ Mission uploaded successfully")
            print("\n" + "=" * 40)
            print(f" TAKEOFF ALT : {takeoff_alt:.1f} m")
            print(f" RELATIVE ALT: {forward_alt:.1f} m")
            print("=" * 40 + "\n")

        finally:
            if monitoring_was_running:
                self.stop_monitoring.clear()
                self.start_monitoring()

        # ---------- start mission ----------
        print("[STEP] Starting mission...")
        if not self.send_command_long(
            mavutil.mavlink.MAV_CMD_MISSION_START,
            param1=0,
            param2=1
        ):
            return False

        # Wait for the forward leg to complete, then return home
       
        
        if self._distance_to(forward_lat, forward_lon) > 2.0:
            
            deadline = time.time() + 60
            while time.time() < deadline:
                if self._distance_to(forward_lat, forward_lon) <= 2.0:
                    break
                time.sleep(0.2)

            print("[STEP] Returning to launch...")
            return self.rtl()

    def _distance_to(self, lat, lon):
        """Approximate horizontal distance in meters to a target lat/lon."""
        earth_radius = 6371000.0
        lat1 = math.radians(self.latitude)
        lon1 = math.radians(self.longitude)
        lat2 = math.radians(lat)
        lon2 = math.radians(lon)

        delta_lat = lat2 - lat1
        delta_lon = lon2 - lon1

        a = math.sin(delta_lat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(delta_lon / 2) ** 2
        return 2 * earth_radius * math.asin(math.sqrt(a))
    
    def set_mode(self, mode_name):
        """
        Set flight mode
        """
        print(f"[CMD] Setting mode to {mode_name}...")
        
        # PX4 mode mapping
        mode_map = {
            'MANUAL': 1 << 16,
            'ALTCTL': 2 << 16,
            'POSCTL': 3 << 16,
            'AUTO': 4 << 16,
            'ACRO': 5 << 16,
            'OFFBOARD': 6 << 16,
            'STABILIZED': 7 << 16,
        }

        if mode_name.upper() == 'RTL':
            custom_mode = (4 << 16) | (5 << 24)
        else:
            if mode_name.upper() not in mode_map:
                print(f"[ERROR] Unknown mode: {mode_name}")
                print(f"[INFO] Available modes: {', '.join(list(mode_map.keys()) + ['RTL'])}")
                return False

            custom_mode = mode_map[mode_name.upper()]
        
        self.master.mav.set_mode_send(
            self.master.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            custom_mode
        )
        
        time.sleep(0.5)
        print(f"[SUCCESS] Mode change requested")
        return True
    
    def emergency_stop(self):
        """
        Emergency stop - kills motors immediately
        WARNING: Drone will crash if in air!
        """
        print("[WARNING] EMERGENCY STOP - MOTORS WILL STOP!")
        print("[WARNING] Drone will crash if in air!")
        
        response = input("Type 'YES' to confirm: ")
        if response != 'YES':
            print("[INFO] Emergency stop cancelled")
            return False
        
        # Force disarm
        result = self.send_command_long(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            param1=0,  # Disarm
            param2=21196  # Magic number for force disarm
        )
        
        if result:
            print("[SUCCESS] Emergency stop executed!")
        
        return result
    
    def close(self):
        """Close connection"""
        print("[INFO] Closing connection...")
        self.stop_monitoring.set()
        if self.monitor_thread:
            self.monitor_thread.join(timeout=2)
        if self.master:
            self.master.close()
        self.connected = False
        print("[INFO] Connection closed")


def print_help():
    """Print available commands"""
    print("\n" + Colors.BOLD + "="*60)
    print("AVAILABLE COMMANDS")
    print("="*60 + Colors.ENDC)
    print(Colors.OKGREEN + "Basic Commands:" + Colors.ENDC)
    print("  status              - Show drone status")
    print("  arm                 - Arm the drone")
    print("  disarm              - Disarm the drone")
    print("  takeoff [alt]       - Takeoff to altitude (default: 10m)")
    print("  land                - Land at current position")
    print("  rtl                 - Return to launch")
    print()
    print(Colors.OKGREEN + "Movement Commands:" + Colors.ENDC)
    print("  forward [dist]      - Move forward X meters")
    print("  f5                  - Move forward 5 meters (shortcut)")
    print("  circle [radius]     - Circle with radius (default: 10m)")
    print("  loiter [radius] [sec] - Loiter/circle for duration (default: 10m, 30s)")
    print("  halfcircle [radius] - Half circle with radius (default: 10m)")
    print("  goto [lat] [lon] [alt] - Go to specific location")
    print()
    print(Colors.OKGREEN + "Advanced Commands:" + Colors.ENDC)
    print("  mode [mode]         - Set flight mode (MANUAL, POSCTL, AUTO, etc.)")
    print("  emergency           - Emergency stop (kills motors!)")
    print("  clear               - Clear screen")
    print()
    print(Colors.OKGREEN + "Other:" + Colors.ENDC)
    print("  help                - Show this help")
    print("  exit/quit           - Exit program")
    print(Colors.BOLD + "="*60 + Colors.ENDC + "\n")


def list_com_ports():
    """List available COM ports on Windows"""
    if sys.platform != 'win32':
        print("[INFO] This feature is only available on Windows")
        return
    
    if not WINDOWS_SERIAL_AVAILABLE:
        print("[ERROR] pyserial not installed. Install with: pip install pyserial")
        return
    
    print(Colors.BOLD + "\nAvailable COM Ports:" + Colors.ENDC)
    print("="*60)
    
    ports = serial.tools.list_ports.comports()
    if not ports:
        print(Colors.WARNING + "No COM ports found!" + Colors.ENDC)
        print("\nMake sure your telemetry radio is:")
        print("  1. Plugged into USB port")
        print("  2. Drivers are installed")
        print("  3. Device shows up in Device Manager")
    else:
        for port in ports:
            print(f"{Colors.OKGREEN}{port.device}{Colors.ENDC}")
            print(f"  Description: {port.description}")
            print(f"  Hardware ID: {port.hwid}")
            print()
        
        print(Colors.OKCYAN + "To connect, use:" + Colors.ENDC)
        print(f"  python drone_controller.py {ports[0].device}")
    
    print("="*60 + "\n")


def main():
    """Main program"""
    parser = argparse.ArgumentParser(
        description='Drone Controller - Terminal Interface for Windows',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python drone_controller.py COM3
  python drone_controller.py COM3 --baud 115200
  python drone_controller.py udp:127.0.0.1:14550
  python drone_controller.py --list-ports
        """
    )
    parser.add_argument(
        'connection',
        nargs='?',
        default='/dev/serial0',
        help='Connection string (e.g., COM3, udp:127.0.0.1:14550). Default: COM18'
    )
    parser.add_argument('--baud', type=int, default=57600, help='Baud rate for serial connection (default: 57600)')
    parser.add_argument('--no-debug', action='store_true', help='Disable debug messages')
    parser.add_argument('--no-color', action='store_true', help='Disable colored output')
    parser.add_argument('--list-ports', action='store_true', help='List available COM ports (Windows only)')
    
    args = parser.parse_args()
    
    # Disable colors if requested
    if args.no_color:
        Colors.disable()
    
    # List COM ports and exit
    if args.list_ports:
        list_com_ports()
        return 0
    
    # Create controller
    controller = DroneController(args.connection, args.baud)
    controller.debug = not args.no_debug
    
    # Print banner
    print(Colors.BOLD + Colors.OKCYAN)
    print("="*60)
    print("  DRONE CONTROLLER - Windows Terminal Interface")
    print("  PX4 Pixhawk 6C Control System")
    print("="*60)
    print(Colors.ENDC)
    
    # Connect
    if not controller.connect():
        print(f"{Colors.FAIL}[ERROR] Failed to connect. Exiting.{Colors.ENDC}")
        if sys.platform == 'win32':
            print(f"\n{Colors.WARNING}Troubleshooting:{Colors.ENDC}")
            print("  1. Check COM port: python drone_controller.py --list-ports")
            print("  2. Check Device Manager for correct COM port")
            print("  3. Try different baud rate: --baud 115200")
            print("  4. Make sure telemetry radio is powered on")
        return 1
    
    # Wait for initial telemetry
    print(f"{Colors.OKCYAN}[INFO] Waiting for telemetry data...{Colors.ENDC}")
    time.sleep(2)
    
    # Show initial status
    controller.get_status()
    
    # Print help
    print_help()
    
    # Command loop
    print(f"{Colors.OKGREEN}[INFO] Ready for commands. Type 'help' for available commands.{Colors.ENDC}\n")
    #test_mavsdk()
    try:
        while True:
            try:
                cmd_input = input("drone> ").strip()
                
                if not cmd_input:
                    continue
                
                parts = cmd_input.split()
                cmd = parts[0].lower()
                args = parts[1:]
                
                # Process commands
                if cmd in ['exit', 'quit']:
                    break
                
                elif cmd == 'help':
                    print_help()
                
                elif cmd == 'status':
                    controller.get_status()
                
                elif cmd == 'arm':
                    controller.arm()
                
                elif cmd == 'disarm':
                    controller.disarm()
                
                elif cmd == 'takeoff':
                    alt = float(args[0]) if args else 5.0
                    controller.takeoff(alt)
                
                elif cmd == 'land':
                    controller.land()
                
                elif cmd == 'rtl':
                    controller.rtl()
                
                elif cmd == 'forward':
                    dist = float(args[0]) if args else 5.0
                    controller.forward(dist)
                
                elif cmd == 'f5':
                    controller.forward(5.0)
                elif cmd == 'fw':
                    distance = float(args[0]) if args else 5.0
                    controller.forward_waypoint(5.0)
                
                elif cmd == 'circle':
                    radius = float(args[0]) if args else 10.0
                    controller.circle(radius)
                
                elif cmd == 'halfcircle':
                    radius = float(args[0]) if args else 10.0
                    controller.halfcircle(radius)
                
                elif cmd == 'loiter':
                    radius = float(args[0]) if args else 10.0
                    duration = float(args[1]) if len(args) > 1 else 30
                    controller.loiter(radius, duration)
                
                elif cmd == 'goto':
                    if len(args) < 3:
                        print("[ERROR] Usage: goto <lat> <lon> <alt>")
                    else:
                        lat = float(args[0])
                        lon = float(args[1])
                        alt = float(args[2])
                        controller.goto_location(lat, lon, alt)
                
                elif cmd == 'mode':
                    if not args:
                        print("[ERROR] Usage: mode <mode_name>")
                    else:
                        controller.set_mode(args[0])
                
                elif cmd == 'emergency':
                    controller.emergency_stop()
                elif cmd == 'tm':
                    controller.takeoff_land_mission(controller.latitude, controller.longitude, takeoff_alt=5)
                
                elif cmd == 'clear' or cmd == 'cls':
                    if sys.platform == 'win32':
                        os.system('cls')
                    else:
                        os.system('clear')
                    controller.get_status()
                
                else:
                    print(f"{Colors.FAIL}[ERROR] Unknown command: {cmd}{Colors.ENDC}")
                    print(f"{Colors.OKCYAN}[INFO] Type 'help' for available commands{Colors.ENDC}")
            
            except KeyboardInterrupt:
                print(f"\n{Colors.WARNING}[INFO] Interrupted by user{Colors.ENDC}")
                break
            except EOFError:
                print(f"\n{Colors.WARNING}[INFO] EOF received{Colors.ENDC}")
                break
            except Exception as e:
                print(f"{Colors.FAIL}[ERROR] Command error: {e}{Colors.ENDC}")
    
    finally:
        controller.close()
    
    print(f"{Colors.OKGREEN}[INFO] Goodbye!{Colors.ENDC}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
