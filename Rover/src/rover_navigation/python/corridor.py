"""Independent swept footprint check for the rolling odom grid."""
import math

import numpy as np


def clear_corridor(grid, pose, twist):
    """Conservative disk around the padded footprint, swept along a 0.5 m arc."""
    radius = max(math.hypot(p.x, p.y) for p in grid.padded_footprint)
    p, q = pose.position, pose.orientation
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    distance = .5 if twist.linear.x > 0 else 0.
    step = grid.resolution / 2
    arc = np.linspace(0., distance, math.ceil(distance/step)+1)
    curvature = twist.angular.z / twist.linear.x if distance else 0.
    angles = yaw + arc * curvature / 2
    travel = arc * np.sinc(arc * curvature / (2 * math.pi))
    x = (p.x + travel*np.cos(angles) - grid.origin_x) / grid.resolution
    y = (p.y + travel*np.sin(angles) - grid.origin_y) / grid.resolution
    # Cover every point between samples and the corners of each grid cell.
    r = (radius + (step/2 if distance else 0.)) / grid.resolution + math.sqrt(.5)
    if (x.min() <= r or y.min() <= r or x.max()+r >= grid.width or y.max()+r >= grid.height):
        return False
    left, right = math.floor(x.min()-r), math.ceil(x.max()+r)
    lower, upper = math.floor(y.min()-r), math.ceil(y.max()+r)
    data = np.asarray(grid.cells).reshape(grid.height, grid.width)
    rows, cols = np.nonzero(data[lower:upper, left:right] >= 253)
    for row, col in zip(rows, cols):
        if np.any((x-left-col-.5)**2 + (y-lower-row-.5)**2 <= r*r):
            return False
    return True


