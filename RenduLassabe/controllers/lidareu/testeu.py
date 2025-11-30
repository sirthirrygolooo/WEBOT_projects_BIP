from math import cos, sin, pi
import numpy as np

# 2D Transformation matrix and application

def transfo_matrix(angle, tx, ty):
    """Create a 2D transformation matrix for rotation and translation. 
    
    Args:
        angle (float): Rotation angle in radians.
        tx (float): Translation along x-axis.
        ty (float): Translation along y-axis.

    Returns:
        np.ndarray: 3x3 transformation matrix.
    """
    return np.array([
        [cos(angle), -sin(angle), tx],
        [sin(angle),  cos(angle), ty],
        [0,0,1]
    ])

def apply_transfo(T, point):
    """Apply a 2D transformation matrix to a point.

    Args:
        T (np.ndarray): 3x3 transformation matrix.
        point (np.ndarray): 3x1 point in homogeneous coordinates.
    Returns:
        np.ndarray: Transformed point.
    """

    return np.dot(T, point)


angle = pi/4
T = transfo_matrix(angle, 1, 0.5)
point = np.array([2, 0, 1])

transformed_point = apply_transfo(T, point)
print(transformed_point)

# ICP implementation

def find_closest_points(source, target):
    """
    Find the closest points in target for each point in source.
    Args:
        source (np.ndarray): Nx2 array of source points.
        target (np.ndarray): Mx2 array of target points.
    Returns:
        np.ndarray: Nx2 array of closest points in target.
    """
    closest = []
    for p in source:
        distances = [np.linalg.norm(p - q) for q in target]
        closest.append(target[np.argmin(distances)])
    return np.array(closest)


