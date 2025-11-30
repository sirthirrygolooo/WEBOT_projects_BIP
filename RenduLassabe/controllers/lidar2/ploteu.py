import pandas as pd
import matplotlib.pyplot as plt

# Charger les données
poses = pd.read_csv("poses.csv")
points = pd.read_csv("points.csv")

# Tracer les poses du robot
plt.figure(figsize=(10, 6))
plt.scatter(poses["x"], poses["y"], c=poses["theta"], cmap="hsv", label="Robot poses")
plt.scatter(points["x"], points["y"], alpha=0.3, label="LIDAR points")
plt.title("Robot Trajectory and LIDAR Points")
plt.xlabel("X")
plt.ylabel("Y")
plt.legend()
plt.grid(True)
plt.savefig("robot_trajectory_lidar_points.png")