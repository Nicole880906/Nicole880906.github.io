import numpy as np

from collision_check import block_collision


class Environment:
  def __init__(self, boundary, blocks, goal):
    self.boundary = boundary
    self.blocks = blocks
    self.goal = goal

    step = 0.5
    dX, dY, dZ = np.meshgrid([-step, 0, step], [-step, 0, step], [-step, 0, step])
    dR = np.vstack((dX.flatten(), dY.flatten(), dZ.flatten())).T
    self.dirs = dR[np.linalg.norm(dR, axis=1) > 0]

  def getHeuristic(self, coord):
    return np.linalg.norm(coord - self.goal)

  def getNeighbors(self, coord):
    all_neighbors = coord + self.dirs
    boundary_mask = np.all(
        (all_neighbors >= self.boundary[0, :3]) &
        (all_neighbors <= self.boundary[0, 3:6]),
        axis=1)
    candidates = all_neighbors[boundary_mask]
    if len(candidates) == 0:
      return []

    neighbors = []
    for candidate in candidates:
      blocked = any(block_collision(coord, candidate, block) for block in self.blocks)
      if not blocked:
        neighbors.append(candidate)
    return neighbors
