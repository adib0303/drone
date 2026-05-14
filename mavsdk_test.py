import asyncio
from mavsdk import System
from mavsdk.mission import MissionItem, MissionPlan


async def run_mavsdk_mission():

    drone = System()
    await drone.connect(system_address="udpin://:14540")

    print("Waiting for connection...")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Connected!")
            break

    await drone.action.arm()
    print("Armed")

    mission_items = [
        MissionItem(
            47.0, 8.0, 5,
            5,
            True,
            float('nan'),
            float('nan'),
            MissionItem.CameraAction.NONE,
            float('nan'),
            float('nan'),
            float('nan'),
            float('nan'),
            float('nan')
        )
    ]

    mission_plan = MissionPlan(mission_items)

    await drone.mission.upload_mission(mission_plan)
    print("Mission uploaded")

    await drone.mission.start_mission()
    print("Mission started")


# optional direct test run
if __name__ == "__main__":
    asyncio.run(run_mavsdk_mission())