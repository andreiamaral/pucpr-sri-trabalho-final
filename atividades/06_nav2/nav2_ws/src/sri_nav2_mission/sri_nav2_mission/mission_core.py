"""Contrato de sequenciamento, independente do middleware ROS."""
import math

def validate_goals(goals):
    if len(goals) != 4 or any(len(g) != 3 or not all(math.isfinite(x) for x in g) for g in goals):
        raise ValueError("São necessários quatro destinos finitos [x, y, yaw].")
    return goals


class MissionGate:
    def __init__(self, goals, tolerance=0.22):
        self.goals = validate_goals(goals)
        self.tolerance = tolerance
        self.completed = 0
        self.active = None
        self.failed = False

    def start_next(self):
        if self.failed or self.active is not None:
            raise RuntimeError("Missão interrompida ou meta ainda ativa.")
        if self.done:
            return None
        self.active = self.completed
        return self.active

    def complete(self, action_succeeded, distance, fresh=True):
        if self.active is None:
            raise RuntimeError("Nenhuma meta ativa.")
        if not (action_succeeded and fresh and math.isfinite(distance) and distance <= self.tolerance):
            self.failed = True
            raise RuntimeError("Chegada não comprovada por ação e posição recente.")
        self.completed += 1
        self.active = None

    @property
    def done(self):
        return self.completed == 4 and not self.failed
