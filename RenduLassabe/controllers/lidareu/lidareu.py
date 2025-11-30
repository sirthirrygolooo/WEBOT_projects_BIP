from controller import Robot
import numpy as np
import math
import csv
from collections import defaultdict

# LIDAR config - lots of points, adjust as needed
LIDAR_MIN_DISTANCE = 0.1
LIDAR_MAX_DISTANCE = 5.0
LIDAR_STEP = 3

class DBSCANPoint:
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.visited = False
        self.inCluster = False

    def distance(self, other):
        return math.sqrt((self.x - other.x)**2 + (self.y - other.y)**2)

class Controller(Robot):
    def __init__(self):
        super(Controller, self).__init__()
        self.timeStep = 32
        self.lidar = self.getDevice('lidar')
        self.lidar.enable(self.timeStep)
        self.lidar.enablePointCloud()
        self.left_motor = self.getDevice('left wheel motor')
        self.right_motor = self.getDevice('right wheel motor')
        self.left_motor.setPosition(float('inf'))
        self.right_motor.setPosition(float('inf'))
        self.left_motor.setVelocity(0)
        self.right_motor.setVelocity(0)
        self.pose = np.array([0, 0, 0])  # x, y, theta
        self.points_history = []
        self.pose_history = []
        self.clusters_history = []

    def get_lidar_points(self, step=LIDAR_STEP, min_distance=LIDAR_MIN_DISTANCE, max_distance=LIDAR_MAX_DISTANCE):
        point_cloud = self.lidar.getPointCloud()
        points = []
        for i in range(0, self.lidar.getHorizontalResolution(), step):
            point = point_cloud[i * self.lidar.getNumberOfLayers()]
            if point and not math.isinf(point.x) and not math.isinf(point.y) and not math.isinf(point.z):
                distance = math.sqrt(point.x**2 + point.y**2)
                if min_distance <= distance <= max_distance:
                    x, y, z = point.x, point.y, point.z
                    points.append((x, y))
        return points


    def transform_points(self, points, pose):
        x, y, theta = pose
        R = np.array([
            [math.cos(theta), -math.sin(theta)],
            [math.sin(theta), math.cos(theta)]
        ])
        transformed_points = []
        for px, py in points:
            new_px = R[0,0]*px + R[0,1]*py + x
            new_py = R[1,0]*px + R[1,1]*py + y
            transformed_points.append((new_px, new_py))
        return transformed_points

    def dbscan(self, points, epsilon=0.2, minPts=5):
        clusters = []
        for i, p in enumerate(points):
            if not p.visited:
                p.visited = True
                neighbors = self.neighborhood(p, points, epsilon)
                if len(neighbors) >= minPts:
                    cluster = []
                    self.extend_cluster(p, neighbors, points, cluster, epsilon, minPts)
                    clusters.append(cluster)
        return clusters

    def neighborhood(self, point, points, epsilon):
        neighbors = []
        for p in points:
            if p.distance(point) <= epsilon:
                neighbors.append(p)
        return neighbors

    def extend_cluster(self, point, neighbors, points, cluster, epsilon, minPts):
        cluster.append(point)
        point.inCluster = True
        i = 0
        while i < len(neighbors):
            neighbor = neighbors[i]
            if not neighbor.visited:
                neighbor.visited = True
                new_neighbors = self.neighborhood(neighbor, points, epsilon)
                if len(new_neighbors) >= minPts:
                    neighbors += [n for n in new_neighbors if n not in neighbors]
            if not neighbor.inCluster:
                cluster.append(neighbor)
                neighbor.inCluster = True
            i += 1

    def save_to_csv(self, filename_poses="poses.csv", filename_points="points.csv"):
        # Sauvegarde des poses
        with open(filename_poses, 'w', newline='') as csvfile:
            writer = csv.writer(csvfile)
            writer.writerow(["x", "y", "theta"])
            for pose in self.pose_history:
                writer.writerow(pose)

        # Sauvegarde des points LIDAR
        with open(filename_points, 'w', newline='') as csvfile:
            writer = csv.writer(csvfile)
            writer.writerow(["step", "x", "y"])
            for step, points in enumerate(self.points_history):
                for x, y in points:
                    writer.writerow([step, x, y])

    def run(self):
        base_speed = 6.0
        while self.step(self.timeStep) != -1:
            # Récupérer les points LIDAR
            points = self.get_lidar_points()
            dbscan_points = [DBSCANPoint(x, y) for x, y in points]
            clusters = self.dbscan(dbscan_points, epsilon=0.2, minPts=5)
            self.clusters_history.append(clusters)

            # Transformation des points
            transformed_points = self.transform_points(np.array(points), self.pose)
            self.points_history.append(transformed_points)

            # Enregistrer la pose actuelle
            self.pose_history.append(self.pose.copy())

            # Déplacement du robot
            self.left_motor.setVelocity(base_speed)
            self.right_motor.setVelocity(base_speed)

            # Mise à jour de la pose (simplifiée)
            self.pose[2] += 0.01  # Exemple: rotation constante
            self.pose[0] += 0.05  # Exemple: translation constante

        # Sauvegarder les données à la fin de la simulation
        self.save_to_csv()

controller = Controller()
controller.run()
