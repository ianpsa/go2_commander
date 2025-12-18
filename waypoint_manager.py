from pathlib import Path
import json


class WaypointManager:
    def __init__(self):
        self.waypoints = {}
        self.names = []

    def get(self, name: str):
        return self.waypoints.get(name)

    def count(self):
        return len(self.names)
    
    def add(self, name: str, payload: dict):
        if name in self.waypoints:
            raise ValueError(f"Waypoint '{name}' já existe")

        if "position_x" not in payload or "position_y" not in payload or "orientation_w" not in payload:
            raise ValueError("Waypoint deve conter position_x, position_y e orientation_w")

        self.waypoints[name] = payload
        self.names.append(name)

