from connection import connect
import commands

master = connect()

while(True):
    text = input().lower().strip()

    if text == "takeoff":
        commands.takeoff(master)

    elif text == "land":
        commands.land(master)

    elif text == "arm":
        commands.arm(master)

    elif text == "disarm":
        commands.disarm(master)
    elif text =="ha":
        commands.half_circle(master)
    elif text =="full":
        commands.circle(master)
    elif text == "fw":
        commands.forward_and_back_land(master)

    elif text == "fw5":
        commands.forward_and_back_land(master, distance=5)

    elif text == "fw10":
        commands.forward_and_back_land(master, distance=10)
    elif text == "gps":
        commands.get_gps(master)
    elif text == "xx":
        commands.xx(master)

