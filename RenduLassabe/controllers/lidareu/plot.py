import pandas as pd
import matplotlib.pyplot as plt

# Charger les données
poses = pd.read_csv("poses.csv")
points = pd.read_csv("points.csv")

plt.figure(figsize=(12, 8))
plt.scatter(poses["x"], poses["y"], c=poses["theta"], cmap="hsv", s=50, label="Poses du robot")
plt.colorbar(label="Orientation (theta)")
plt.scatter(points["x"], points["y"], s=5, alpha=0.3, color="red", label="Points LIDAR")
plt.title("Trajectoire du Robot et Cartographie LIDAR")
plt.xlabel("Position X (m)")
plt.ylabel("Position Y (m)")
plt.legend()
plt.grid(True)
plt.axis("equal")  # Échelle identique pour x et y
plt.savefig("lidar_map.png")
