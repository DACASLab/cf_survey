from crazyflie_py import Crazyswarm
from pathlib import Path

import numpy as np


def main():
    traj_path = Path(__file__).parent / "data/traj_data.csv"
    traj_data = np.loadtxt(traj_path, delimiter=",", skiprows=1)

    positions = traj_data[:, :2]
    hover_time = traj_data[:, 2]
    go_to_time = traj_data[:, 3]

    TAKEOFF_HEIGHT = 0.3
    RUN_HEIGHT = 1.0

    # add takeoff height to the positions array
    positions = np.concatenate(
        (positions, RUN_HEIGHT * np.ones((len(positions), 1))), axis=1
    )

    assert len(positions) == len(hover_time) == len(go_to_time), "Data length mismatch"

    swarm = Crazyswarm()
    timeHelper = swarm.timeHelper

    cf = swarm.allcfs.crazyflies[0]
    try:
        cf.setParam("kalman.resetEstimation", 1)
        timeHelper.sleep(1.0)
        cf.takeoff(targetHeight=TAKEOFF_HEIGHT, duration=2.0)
        print("Taking off...")
        timeHelper.sleep(5.0)
        initial_position = cf.initialPosition + np.array([0, 0, RUN_HEIGHT])
        cf.goTo(initial_position, 0, 3.0)
        print("Going to Run Height...")
        timeHelper.sleep(5.0)

        timeHelper.sleep(2.5)
        cf.goTo(positions[0], 0, 2.0)
        timeHelper.sleep(5.0)

        for i in range(1, len(positions)):
            print(f"Going to position {i}...: {positions[i]}")
            cf.goTo(positions[i], 0, go_to_time[i])
            timeHelper.sleep(go_to_time[i] + hover_time[i])

        cf.goTo(initial_position, 0, 2.0)
        timeHelper.sleep(5)
        cf.land(targetHeight=0.1, duration=2.0)
        timeHelper.sleep(2.5)

    except KeyboardInterrupt:
        cf.emergency()


if __name__ == "__main__":
    main()
