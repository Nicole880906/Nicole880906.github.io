import numpy as np

from environment import Environment
from astar import AStar


class MyPlanner:
  __slots__ = ['boundary', 'blocks', 'astar', 'start']

  def __init__(self, boundary, blocks):
    self.boundary = boundary
    self.blocks = blocks
    self.astar = None
    self.start = None

  def plan(self, start, goal):
    start = np.asarray(start, dtype=float)
    goal = np.asarray(goal, dtype=float)
    environment = Environment(self.boundary, self.blocks, goal)

    if self.astar is None or self.start is None or not np.allclose(start, self.start):
      self.astar = AStar(epsilon=4.0)
      self.start = start.copy()
      path, expanded_nodes = self.astar.search(start, environment)
    else:
      path, expanded_nodes = self.astar.retarget(goal)

    if path is None:
      return None, expanded_nodes
    return np.vstack((np.asarray(path), goal)), expanded_nodes
