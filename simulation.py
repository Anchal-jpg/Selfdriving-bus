# backend/simulation.py
import pygame
import heapq
import random
import threading
import time

class Simulation:
    def __init__(self, seed=42):
        random.seed(seed)

        # Settings
        self.GRID_SIZE = 15
        self.CELL_SIZE = 50
        self.OBSTACLE_COUNT = 10
        self.MOVING_OBSTACLE_COUNT = 4
        self.BUS_STOP_COUNT = 5

        # State variables
        self.running = False
        self.paused = False

        # Entities
        self._initialize_grid()

        # Start pygame in hidden mode (no blocking loop)
        pygame.init()
        self.screen = pygame.display.set_mode((1, 1))  # headless mode
        self.clock = pygame.time.Clock()

    def _initialize_grid(self):
        all_positions = [(x, y) for x in range(self.GRID_SIZE) for y in range(self.GRID_SIZE)]
        self.static_obs = random.sample(all_positions, self.OBSTACLE_COUNT)
        available = [p for p in all_positions if p not in self.static_obs]
        self.moving_obs = random.sample(available, self.MOVING_OBSTACLE_COUNT)
        available = [p for p in available if p not in self.moving_obs]
        self.bus_stops = random.sample(available, self.BUS_STOP_COUNT)
        self.road_cells = random.sample(available, self.GRID_SIZE * 6)

        self.bus_pos = (0, 0)
        self.distance_driven = 0
        self.stops_visited = 0
        self.current_target = self._nearest_stop(self.bus_pos)
        obstacles_set = set(self.static_obs + self.moving_obs)
        self.path = self._a_star(self.bus_pos, self.current_target, obstacles_set) if self.current_target else []

    # --- Pathfinding Helpers ---
    def _heuristic(self, a, b):
        return abs(a[0]-b[0]) + abs(a[1]-b[1])

    def _a_star(self, start, goal, obstacles):
        open_set = []
        heapq.heappush(open_set, (0, start))
        came_from = {}
        g_score = {start:0}
        f_score = {start:self._heuristic(start, goal)}

        while open_set:
            _, current = heapq.heappop(open_set)
            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.reverse()
                return path
            for dx, dy in [(0,1),(1,0),(0,-1),(-1,0)]:
                neighbor = (current[0]+dx, current[1]+dy)
                if 0 <= neighbor[0] < self.GRID_SIZE and 0 <= neighbor[1] < self.GRID_SIZE:
                    if neighbor in obstacles:
                        continue
                    tentative_g = g_score[current] + 1
                    if neighbor not in g_score or tentative_g < g_score[neighbor]:
                        came_from[neighbor] = current
                        g_score[neighbor] = tentative_g
                        f_score[neighbor] = tentative_g + self._heuristic(neighbor, goal)
                        heapq.heappush(open_set, (f_score[neighbor], neighbor))
        return []

    def _move_obstacles(self):
        new_positions = []
        for ox, oy in self.moving_obs:
            dx, dy = random.choice([(0,1),(1,0),(0,-1),(-1,0),(0,0)])
            nx, ny = ox+dx, oy+dy
            if 0 <= nx < self.GRID_SIZE and 0 <= ny < self.GRID_SIZE:
                if (nx, ny) not in self.static_obs and (nx, ny) not in self.bus_stops and (nx, ny) != self.bus_pos:
                    new_positions.append((nx, ny))
                else:
                    new_positions.append((ox, oy))
            else:
                new_positions.append((ox, oy))
        self.moving_obs = new_positions

    def _nearest_stop(self, pos):
        if not self.bus_stops:
            return None
        nearest = min(self.bus_stops, key=lambda stop: self._heuristic(pos, stop))
        return nearest

    # --- Simulation Control ---
    def start(self):
        if not self.running:
            self.running = True
            threading.Thread(target=self._run_simulation, daemon=True).start()

    def pause(self):
        self.paused = not self.paused

    def reset(self):
        self.running = False
        self._initialize_grid()

    def _run_simulation(self):
        while self.running:
            if not self.paused:
                self._move_obstacles()
                obstacles_set = set(self.static_obs + self.moving_obs)
                if not self.path or any(p in self.moving_obs for p in self.path):
                    if self.current_target:
                        self.path = self._a_star(self.bus_pos, self.current_target, obstacles_set)
                if self.path:
                    next_pos = self.path.pop(0)
                    self.bus_pos = next_pos
                    self.distance_driven += 1
                if self.current_target and self.bus_pos == self.current_target:
                    if self.current_target in self.bus_stops:
                        self.bus_stops.remove(self.current_target)
                        self.stops_visited += 1
                    self.current_target = self._nearest_stop(self.bus_pos)
                    if self.current_target:
                        self.path = self._a_star(self.bus_pos, self.current_target, obstacles_set)
            time.sleep(0.3)

    # --- State for frontend ---
    def get_state(self):
        return {
            "bus": {"x": self.bus_pos[0], "y": self.bus_pos[1]} if self.bus_pos else None,
            "stops": [{"x": s[0], "y": s[1]} for s in self.bus_stops],
            "moving_obstacles": [{"x": o[0], "y": o[1]} for o in self.moving_obs],
            "static_obstacles": [{"x": o[0], "y": o[1]} for o in self.static_obs],
            "road_cells": [{"x": r[0], "y": r[1]} for r in self.road_cells],
            "path": [{"x": p[0], "y": p[1]} for p in self.path],
            "grid_size": self.GRID_SIZE,
            "distance": self.distance_driven,
            "stops_visited": self.stops_visited,
            "running": self.running,
            "paused": self.paused
        }
