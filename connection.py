from pymavlink import mavutil

def connect():
    try:
        master = mavutil.mavlink_connection('COM18', baud=57600)

        print("Waiting for heartbeat...")
        master.wait_heartbeat(timeout=10)

        print("Connected!")
        print("System:", master.target_system)
        print("Component:", master.target_component)

        return master

    except Exception as e:
        print("Connection failed:", e)
        return None