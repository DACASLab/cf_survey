import numpy as np
import matplotlib.pyplot as plt
import random


def is_valid_move(current_position, direction, grid, grid_L):
    next_position = current_position + direction * grid_L

    if (
        next_position[0] < grid[0, 0]
        or next_position[0] > grid[-1, 0]
        or next_position[1] < grid[0, 1]
        or next_position[1] > grid[-1, 1]
    ):
        return False
    return True


if __name__ == "__main__":
    # length of each grid cell
    grid_L = 0.5  # m
    GRID_X = 4  # m
    GRID_Y = 2.5  # m

    HOVER_TIME = 1.5  # secs
    GO_TO_TIME = 1.5  # secs

    ORIGIN = np.array([GRID_X / 2, GRID_Y / 2])

    NUM_STEPS = 3
    NUM_DRONES = 2
    SEEDS = [-1, -1]

    drone_trajectory = []
    for drone in range(NUM_DRONES):
        # generate grid centerd at ORIGIN, such that
        # x length = GRID_X, y length = GRID_Y
        grid_x = np.arange(-GRID_X / 2, GRID_X / 2 + grid_L, grid_L)
        grid_y = np.arange(-GRID_Y / 2, GRID_Y / 2 + grid_L, grid_L)

        grid_x, grid_y = np.meshgrid(grid_x, grid_y)

        grid = np.vstack([grid_x.flatten(), grid_y.flatten()]).T
        print("Grid Shape: ", grid.shape)

        adjacent_edges = []
        for i in range(grid.shape[0]):
            if i % (grid_x.shape[1]) != grid_x.shape[1] - 1:
                # not the last column
                adjacent_edges.append([i, i + 1])
            if i + grid_x.shape[1] < grid.shape[0]:
                # not the last row
                adjacent_edges.append([i, i + grid_x.shape[1]])

        edges = np.array(adjacent_edges)
        print("Edges Shape: ", edges.shape)

        centers_grid_cell_x = grid_x[:-1, :-1] + grid_L / 2
        centers_grid_cell_y = grid_y[:-1, :-1] + grid_L / 2
        centers_grid_cell = np.vstack(
            [centers_grid_cell_x.flatten(), centers_grid_cell_y.flatten()]
        ).T
        print("Grid Shape: ", grid.shape)
        print("Centers Grid Cell Shape: ", centers_grid_cell.shape)
        # print("Centers Grid Cell: ", centers_grid_cell)
        # directions are cardinal directions from the current center_grid_cell
        directions = np.array(
            [[0, 1], [0, -1], [1, 0], [-1, 0]]
        )  # right, left, down, up

        seed = SEEDS[drone]
        seed = seed if seed != -1 else random.randint(0, 2**32 - 1)
        print("Seed: ", seed)
        rng = np.random.default_rng(seed)
        initial_position = rng.choice(centers_grid_cell)
        current_position = np.zeros((NUM_STEPS + 1, 2))
        current_position[0] = initial_position
        print("Initial Position: ", initial_position)

        # make the choice of direction random, biased towards moving away from the going back
        # to the previous grid cell
        direction_list = []
        direction_prob = np.array([0.25, 0.25, 0.25, 0.25])
        for i in range(NUM_STEPS):
            direction = rng.choice(directions, p=direction_prob)
            while not is_valid_move(current_position[i], direction, grid, grid_L):

                direction_prob[np.where(direction == directions)[0][0]] -= 0.15
                direction_prob = np.exp(direction_prob) / np.sum(np.exp(direction_prob))
                print(direction_prob)

                direction = rng.choice(directions, p=direction_prob)
            current_position[i + 1] = current_position[i] + direction * grid_L
            direction_list.append(direction)

        # there are now sub waypoints in each grid cell, in the shape of a diamond centered at the current
        # gird_cell center. If the next waypoint is to the left of the current position, the sub waypoints
        # will go  from right, front, left and to the next waypoint. If the next waypoint is to the right
        # of the current position, the sub waypoints will go from left, front, right and to the next waypoint.
        # If we want to go front, then the sub waypoints will go from back, left, right, front and to the next
        # waypoint. If we want to go back, then the sub waypoints will go from front, left, right, back and to
        # the next waypoint. Write a function that generates these sub waypoints given the current position and
        # the direction to the next waypoint.

        def generate_sub_waypoints(current_position, direction, grid_L):
            # if the next waypoint is to the left of the current position
            if direction[0] == -1:
                sub_waypoints = np.array(
                    [
                        current_position + np.array([grid_L / 2, 0]),
                        current_position + np.array([0, -grid_L / 2]),
                        current_position + np.array([-grid_L / 2, 0]),
                        current_position + np.array([0, grid_L / 2]),
                    ]
                )
            # if the next waypoint is to the right of the current position
            elif direction[0] == 1:
                sub_waypoints = np.array(
                    [
                        current_position + np.array([-grid_L / 2, 0]),
                        current_position + np.array([0, -grid_L / 2]),
                        current_position + np.array([grid_L / 2, 0]),
                        current_position + np.array([0, grid_L / 2]),
                    ]
                )
            # if the next waypoint is to the front of the current position
            elif direction[1] == 1:
                sub_waypoints = np.array(
                    [
                        current_position + np.array([0, -grid_L / 2]),
                        current_position + np.array([-grid_L / 2, 0]),
                        current_position + np.array([grid_L / 2, 0]),
                        current_position + np.array([0, grid_L / 2]),
                    ]
                )
            # if the next waypoint is to the back of the current position
            elif direction[1] == -1:
                sub_waypoints = np.array(
                    [
                        current_position + np.array([0, grid_L / 2]),
                        current_position + np.array([-grid_L / 2, 0]),
                        current_position + np.array([grid_L / 2, 0]),
                        current_position + np.array([0, -grid_L / 2]),
                    ]
                )
            return sub_waypoints

        # generate sub waypoints for each step, and insert them bwttwen the
        # current position and the next position
        sub_waypoints = []
        for i in range(NUM_STEPS):
            sub_waypoints.append(current_position[i].reshape(-1, 2))
            sub_waypoints.append(
                generate_sub_waypoints(
                    current_position[i], direction_list[i], grid_L / 2
                )
            )
        sub_waypoints.append(current_position[-1].reshape(-1, 2))
        # sub_waypoints = []
        # for i in range(NUM_STEPS):
        #     sub_waypoints.append(current_position[i])
        #     sub_waypoints.append(
        #         generate_sub_waypoints(current_position[i], direction_list[i], grid_L / 2)
        #     )
        # # insert these sub waypoints between the current position and the next position
        sub_waypoints = np.vstack(sub_waypoints)
        # sub_waypoints = sub_waypoints.reshape(-1, 2)
        print("Sub Waypoints Shape: ", sub_waypoints.shape)

        plt.figure()
        plt.scatter(grid[:, 0], grid[:, 1], s=5, c="firebrick")
        for edge in edges:
            plt.plot(
                [grid[edge[0], 0], grid[edge[1], 0]],
                [grid[edge[0], 1], grid[edge[1], 1]],
                c="black",
                alpha=0.5,
            )
        plt.scatter(centers_grid_cell[:, 0], centers_grid_cell[:, 1], s=5, c="blue")
        # plot the path
        for i in range(NUM_STEPS):
            plt.plot(
                [current_position[i, 0], current_position[i + 1, 0]],
                [current_position[i, 1], current_position[i + 1, 1]],
                c="green",
                alpha=0.75,
            )

        for i in range(len(sub_waypoints) - 1):
            plt.plot(
                [sub_waypoints[i, 0], sub_waypoints[i + 1, 0]],
                [sub_waypoints[i, 1], sub_waypoints[i + 1, 1]],
                linestyle="--",
                c="black",
                alpha=0.2,
            )
        # at the current position, write the index of the current position. so the
        # first position will be 0, the second will be 1 and so on
        # for i in range(NUM_STEPS + 1):
        #     plt.text(
        #         current_position[i, 0],
        #         current_position[i, 1],
        #         str(i),
        #         fontsize=8,
        #         color="black",
        #     )

        # repeat the above for the sub waypoints
        # for i in range(len(sub_waypoints)):
        #     plt.text(
        #         sub_waypoints[i, 0],
        #         sub_waypoints[i, 1],
        #         str(i),
        #         fontsize=8,
        #         color="black",
        #     )
        plt.show()

        traj_data = np.zeros((len(sub_waypoints), 4))
        traj_data[:, :2] = sub_waypoints
        traj_data[:, 2] = HOVER_TIME
        # GOTO time needs to be 3 secs from going from last sub waypoint of each grid cell to the next
        # waypoint, and 0.5 every other time
        traj_data[:, 3] = 0.25

        for i in range(len(sub_waypoints)):
            has_match = sub_waypoints[i] == current_position
            if np.any(np.logical_and(has_match[:, 0], has_match[:, 1])):
                traj_data[i, 3] = 1.5

        drone_trajectory.append(traj_data)

    swarm_traj = np.array(drone_trajectory)

    print("Swarm Trajectory Shape: ", swarm_traj.shape)

    # minimum distance between drones is now
    # a matrix of shape (NUM_DRONEs, NUM_DRONES) where
    # each element is the minimum distance between the drones
    # during the entire trajectory

    min_dist = np.zeros((NUM_DRONES, NUM_DRONES))
    for i in range(NUM_DRONES):
        for j in range(NUM_DRONES):
            if i == j:
                continue
            min_dist[i, j] = np.min(
                np.linalg.norm(swarm_traj[i][:, :2] - swarm_traj[j][:, :2], axis=1)
            )
    print("Minimum Distance between Drones: \n", min_dist)

    # print("Swarm Trajectory Shape: ", swarm_traj.shape)
    # print(
    #     "Minimum Distance betwen Drones: ",
    #     np.min(np.linalg.norm(swarm_traj[0, :, :2] - swarm_traj[1, :, :2], axis=1)),
    # )
    # print(
    #     "Maximum Distance betwen Drones: ",
    #     np.max(np.linalg.norm(swarm_traj[0, :, :2] - swarm_traj[1, :, :2], axis=1)),
    # )
    SAVE_PATH = "src/cf_survey/cf_survey/data/"
    np.save(SAVE_PATH + "swarm_traj.npy", swarm_traj)
    # # plt.savefig(SAVE_PATH + "grid_" + str(NUM_STEPS) + "_" + str(seed) + ".png")
    # # plt.savefig(SAVE_PATH + "grid.png")
    # # traj_data = np.zeros((NUM_STEPS + 1, 4))
    # # traj_data[:, :2] = current_position
    # # traj_data[:, 2] = HOVER_TIME
    # # traj_data[:, 3] = GO_TO_TIME

    # traj_data = np.zeros((len(sub_waypoints), 4))
    # traj_data[:, :2] = sub_waypoints
    # traj_data[:, 2] = HOVER_TIME
    # # GOTO time needs to be 3 secs from going from last sub waypoint of each grid cell to the next
    # # waypoint, and 0.5 every other time
    # traj_data[:, 3] = 0.25

    # for i in range(len(sub_waypoints)):
    #     has_match = sub_waypoints[i] == current_position
    #     if np.any(np.logical_and(has_match[:, 0], has_match[:, 1])):
    #         traj_data[i, 3] = 1.5

    # headers = "x,y,hover_time,go_to_time"
    # np.savetxt(
    #     SAVE_PATH + "traj_data.csv",
    #     traj_data,
    #     delimiter=",",
    #     header=headers,
    #     comments="",
    # )

    # # import pandas as pd

    # # cf2_data = pd.read_csv(SAVE_PATH + "cf2_test_1.csv")
    # # # get headers from the csv file
    # # print(cf2_data.columns)
    # # cf2_positions = cf2_data[
    # #     ["/poses/poses[0]/pose/position/x", "/poses/poses[0]/pose/position/y"]
    # # ].values

    # # # remove nan values
    # # cf2_positions = cf2_positions[~np.isnan(cf2_positions).any(axis=1)]
    # # print(cf2_positions)

    # # # plot the path
    # # for i in range(len(cf2_positions) - 1):
    # #     plt.plot(
    # #         [cf2_positions[i, 0], cf2_positions[i + 1, 0]],
    # #         [cf2_positions[i, 1], cf2_positions[i + 1, 1]],
    # #         c="red",
    # #         alpha=0.75,
    # #     )
    # # plt.savefig(SAVE_PATH + "grid_cf2_1.png")
    # plt.show()
