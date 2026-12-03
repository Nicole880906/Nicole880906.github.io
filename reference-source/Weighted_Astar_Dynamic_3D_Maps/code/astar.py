import math

import numpy as np
from pqdict import pqdict


class AStarNode(object):
  def __init__(self, coord, hval):
    self.coord = coord
    self.g = math.inf
    self.h = hval
    self.parent_node = None


class AStar(object):
  def __init__(self, epsilon=1.0):
    self.epsilon = epsilon
    self.environment = None
    self.Graph = {}
    self.OPEN = pqdict()
    self.CLOSED = set()

  @staticmethod
  def _key(coord):
    return tuple(np.round(np.asarray(coord, dtype=float), 4))

  def _reconstruct(self, node):
    path = []
    while node.parent_node is not None:
      path.append(node.coord)
      node = node.parent_node
    path.append(node.coord)
    path.reverse()
    return np.array(path)

  def _best_near_goal(self, goal, tol=0.5):
    best = None
    for node in self.Graph.values():
      if np.linalg.norm(node.coord - goal) <= tol:
        if best is None or node.g < best.g:
          best = node
    return best

  def _retarget_open(self):
    new_open = pqdict()
    for key, node in self.Graph.items():
      node.h = self.environment.getHeuristic(node.coord)
      if key not in self.CLOSED:
        new_open[key] = node.g + self.epsilon * node.h
    self.OPEN = new_open

  def _expand_loop(self):
    expanded_nodes = 0
    goal = self.environment.goal

    while self.OPEN:
      temp_key = self.OPEN.popitem()[0]
      temp_node = self.Graph[temp_key]
      expanded_nodes += 1

      if np.linalg.norm(temp_node.coord - goal) <= 0.5:
        self.CLOSED.add(temp_key)
        return self._reconstruct(temp_node), expanded_nodes

      self.CLOSED.add(temp_key)

      for neighbor_coord in self.environment.getNeighbors(temp_node.coord):
        neighbor_key = self._key(neighbor_coord)
        if neighbor_key in self.CLOSED:
          continue

        temp_g = temp_node.g + np.linalg.norm(temp_node.coord - neighbor_coord)
        if neighbor_key not in self.Graph:
          h_val = self.environment.getHeuristic(neighbor_coord)
          neighbor_node = AStarNode(neighbor_coord, h_val)
          neighbor_node.g = temp_g
          neighbor_node.parent_node = temp_node
          self.Graph[neighbor_key] = neighbor_node
          self.OPEN[neighbor_key] = neighbor_node.g + self.epsilon * neighbor_node.h
        elif temp_g < self.Graph[neighbor_key].g:
          self.Graph[neighbor_key].g = temp_g
          self.Graph[neighbor_key].parent_node = temp_node
          self.OPEN[neighbor_key] = (
              self.Graph[neighbor_key].g + self.epsilon * self.Graph[neighbor_key].h)

    return None, expanded_nodes

  def search(self, start_coord, environment):
    self.environment = environment
    self.Graph = {}
    self.OPEN = pqdict()
    self.CLOSED = set()

    start_coord = np.asarray(start_coord, dtype=float)
    start_key = self._key(start_coord)
    curr = AStarNode(start_coord, environment.getHeuristic(start_coord))
    curr.g = 0
    self.OPEN[start_key] = curr.g + self.epsilon * curr.h
    self.Graph[start_key] = curr
    return self._expand_loop()

  def retarget(self, new_goal):
    if self.environment is None:
      raise RuntimeError('retarget() called before search()')

    new_goal = np.asarray(new_goal, dtype=float)
    self.environment.goal = new_goal

    best = self._best_near_goal(new_goal, tol=0.5)
    if best is not None:
      return self._reconstruct(best), 0

    self._retarget_open()
    return self._expand_loop()
