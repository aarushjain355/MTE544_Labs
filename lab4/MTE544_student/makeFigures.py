"""
Report figures (not part of the graded lab code): one figure per goal, each with the Euclidean and
Manhattan A* paths on the map, start and goal marked, title / axis labels / legend / grid.

Uses the same planner (planner.py: map, laser_sig) and the same start as the lab runs. No ROS
nodes are spun and no robot is needed.

    python3 makeFigures.py            # writes figures/goal1.png and figures/goal2.png
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rclpy

import planner as planner_module
from planner import planner, TRAJECTORY_PLANNER
from mapUtilities import mapManipulator

START = [0.0, 0.0]                      # odom was reset at the start in the lab
GOALS = [[2.31, 1.91],                  # goal 1
         [5.2, -0.7]]                   # goal 2  <-- put your real second goal here
OUT_DIR = "figures"
MAZE_X = (-0.5, 7.0)                    # [m] crop around the maze walls
MAZE_Y = (-3.0, 3.6)


def pathLength(path):
    return float(np.sum(np.linalg.norm(np.diff(np.array(path), axis=0), axis=1)))


def main():
    rclpy.init()
    os.makedirs(OUT_DIR, exist_ok=True)

    p = planner(TRAJECTORY_PLANNER)         # planner.plan() builds the cost map exactly like decisions.py
    walls = mapManipulator().make_likelihood_field()   # default laser_sig: only the wall pixels are non-zero
    mu = mapManipulator()
    extent = [mu.o_x, mu.o_x + mu.width * mu.res, mu.o_y, mu.o_y + mu.height * mu.res]

    styles = {"Euclidean": ("tab:blue", "-", 2.5), "Manhattan": ("tab:orange", "--", 2.5)}

    for i, goal in enumerate(GOALS, start=1):
        fig, ax = plt.subplots(figsize=(8, 7))
        ax.imshow(walls, cmap="gray_r", extent=extent, origin="upper", vmin=0, vmax=1)

        for name, euclid in (("Euclidean", True), ("Manhattan", False)):
            planner_module.USE_EUCLIDEAN = euclid
            path = p.plan(START, goal)
            if path is None:
                print(f"goal {i} {name}: no path found")
                continue
            pts = np.array(path)
            color, ls, lw = styles[name]
            ax.plot(pts[:, 0], pts[:, 1], ls, color=color, linewidth=lw,
                    label=f"{name} A* ({pathLength(path):.2f} m)")
            print(f"goal {i} {name}: {len(path)} waypoints, {pathLength(path):.2f} m")

        ax.plot(*START, "o", color="tab:green", markersize=12, markeredgecolor="k", label="Start")
        ax.plot(*goal, "*", color="tab:red", markersize=18, markeredgecolor="k", label="Goal")

        # crop to the square maze only (the stray points outside it are laser noise)
        ax.set_xlim(*MAZE_X)
        ax.set_ylim(*MAZE_Y)

        ax.set_title(f"A* planned paths to goal {i} ({goal[0]:.2f}, {goal[1]:.2f}) m\nEuclidean vs Manhattan heuristic")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.grid(True, alpha=0.4)
        ax.set_aspect("equal")
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=2)   # below the plot so it hides nothing

        out = os.path.join(OUT_DIR, f"goal{i}.png")
        fig.savefig(out, dpi=200, bbox_inches="tight")
        plt.close(fig)
        print(f"saved {out}")

    planner_module.USE_EUCLIDEAN = True
    rclpy.shutdown()


if __name__ == "__main__":
    main()
