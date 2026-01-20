from crazyflie_py import Crazyswarm
from pathlib import Path

import numpy as np


def main():

    traj_path = Path(__file__).parent / "data/swarm_traj.npy"
    traj_data = np.load(traj_path)

    print(traj_data.shape)

    positions = traj_data[:, :, :2]
    hover_time = traj_data[:, :, 2]
    go_to_time = traj_data[:, :, 3]

    TAKEOFF_HEIGHT = 0.3
    RUN_HEIGHT = 1.0

    # add takeoff height to the positions array
    positions = np.concatenate(
        (
            positions,
            RUN_HEIGHT * np.ones((positions.shape[0], positions.shape[1], 1)),
        ),
        axis=2,
    )

    assert (
        len(positions) == len(hover_time) == len(go_to_time)
    ), "Number of drones mismatch"
    assert (
        len(positions[1]) == len(hover_time[1]) == len(go_to_time[1])
    ), "Number of waypoints mismatch"

    swarm = Crazyswarm()
    timeHelper = swarm.timeHelper
    # timeHelper.sleep(10)

    cfs = swarm.allcfs

    try:
        cfs.takeoff(targetHeight=TAKEOFF_HEIGHT, duration=2.0)
        print("Taking off...")
        timeHelper.sleep(5)
        initial_position = np.zeros((positions.shape[0], 3))
        for id, cf in enumerate(cfs.crazyflies):
            initial_position[id] = cf.initialPosition + np.array([0, 0, RUN_HEIGHT])
            cf.goTo(initial_position[id], 0, 3.0)
        timeHelper.sleep(4.0)

        # cfs.goTo(positions[:, 0], 0, 2.0)
        # timeHelper.sleep(5.0)

        # for i in range(1, len(positions[1])):
        #     cfs.goTo(positions[:, i], 0, go_to_time[:, i])
        #     timeHelper.sleep(go_to_time[:, i] + hover_time[:, i])

        # cfs.goTo(initial_position, 0, 2.0)
        # timeHelper.sleep(5)

        # cfs.land(targetHeight=0.1, duration=2.0)
        # timeHelper.sleep(2.5)

        for id, cf in enumerate(cfs.crazyflies):
            cf.goTo(positions[id][0], 0, 5.0)
        timeHelper.sleep(5.0)

        for i in range(1, len(positions[1])):
            for id, cf in enumerate(cfs.crazyflies):
                # print(
                #     f"cf {id} going to position {i}...: {positions[id][i]}",
                #     "position delta:",
                #     positions[id][1] - positions[id][0],
                # )
                cf.goTo(positions[id][i], 0, go_to_time[id][i])
            timeHelper.sleep(go_to_time[id][i] + hover_time[id][i])

        for id, cf in enumerate(cfs.crazyflies):
            cf.goTo(initial_position[id], 0, 2.0)
        timeHelper.sleep(5)

        for id, cf in enumerate(cfs.crazyflies):
            cf.land(targetHeight=0.1, duration=2.0)
        timeHelper.sleep(2.5)

    except KeyboardInterrupt:
        for id, cf in enumerate(cfs.crazyflies):
            cf.emergency()

    except Exception as e:
        print(e)
        for id, cf in enumerate(cfs.crazyflies):
            cf.land(targetHeight=0.05, duration=2.5)


if __name__ == "__main__":
    main()
