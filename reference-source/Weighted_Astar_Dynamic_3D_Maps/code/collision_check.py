import numpy as np


def is_collision(path, blocks, boundary):
  if path is None:
    return True
  if boundary_collision(path, boundary):
    return True
  for block in blocks:
    for i in range(len(path) - 1):
      if block_collision(path[i], path[i + 1], block):
        return True
  return False


def boundary_collision(path, boundary):
  for point in path:
    if (point[0] < boundary[0, 0] or point[0] > boundary[0, 3] or
        point[1] < boundary[0, 1] or point[1] > boundary[0, 4] or
        point[2] < boundary[0, 2] or point[2] > boundary[0, 5]):
      return True
  return False


def block_collision(p1, p2, block):
  block_min = block[:3]
  block_max = block[3:6]
  time_min = -np.inf
  time_max = np.inf
  direction = p2 - p1

  for i in range(3):
    if abs(direction[i]) < 1e-9:
      if p1[i] < block_min[i] or p1[i] > block_max[i]:
        return False
      continue
    t1 = (block_min[i] - p1[i]) / direction[i]
    t2 = (block_max[i] - p1[i]) / direction[i]
    time_min = max(time_min, min(t1, t2))
    time_max = min(time_max, max(t1, t2))

  if time_max < time_min or time_max < 0 or time_min > 1:
    return False
  return True
