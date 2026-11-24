import numpy as np
from velmobil_agent.occupancy_grid.OccupancyGrid import OccupancyGrid


class CollisionEngine:
    def __init__(self, dt: float = 0.5, static_contact_param: float = 0.25, dynamic_contact_param: float = 0.65):
        self.dt = dt
        self.static_contact_param = static_contact_param
        self.dynamic_contact_param = dynamic_contact_param

    def set_velocity(self, states: dict[tuple[float, float, float, float]], new_yaws: dict[float],
                    dynamic_bounce_grid: OccupancyGrid, publishers, set_entity_pose, 
                    velocities: list[dict]) -> None:
        names = list(states)
        self.ob_ob_collision(names, states, new_yaws)
        self.static_ob_wall_collision(names, states, new_yaws, dynamic_bounce_grid)
        self.set_pose_when_direction_changed(publishers, set_entity_pose, velocities, new_yaws, states)

    @staticmethod
    def reflect_yaw(yaw: float, normal_vector: np.ndarray) -> float:
        heading_vector = np.array([np.cos(yaw), np.sin(yaw)])
        dot = heading_vector @ normal_vector
        if dot <= 0.0:
            return yaw
        reflected_yaw = heading_vector - 2.0 * dot * normal_vector
        return np.arctan2(reflected_yaw[1], reflected_yaw[0])
        
    def ob_ob_collision(self, names: list[dict], states: dict[tuple[float, float, float, float]], new_yaws: dict[float]) -> None:
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                xa, ya, _, va = states[names[i]]
                xb, yb, _, vb = states[names[j]]
                normal_vector = np.array([xb - xa, yb - ya])
                distance = np.linalg.norm(normal_vector)
                contact = self.dynamic_contact_param + (va + vb) * self.dt
                if distance < 1e-6 or distance > contact:
                    continue
                normal_vector /= distance
                new_yaws[names[i]] = self.reflect_yaw(new_yaws[names[i]], normal_vector)
                new_yaws[names[j]] = self.reflect_yaw(new_yaws[names[j]], -normal_vector)

    def static_ob_wall_collision(self, names: list[dict], states: dict[tuple[float, float, float, float]], new_yaws: dict[float], dynamic_bounce_grid: OccupancyGrid) -> None:
        for name in names:
            x, y, _, speed = states[name]
            yaw = new_yaws[name]
            look = max(speed * self.dt, self.static_contact_param)
            dx, dy = look * np.cos(yaw), look * np.sin(yaw)
            if not dynamic_bounce_grid.is_free(x + dx, y + dy):
                blocked_x = not dynamic_bounce_grid.is_free(x + dx, y)
                blocked_y = not dynamic_bounce_grid.is_free(x, y + dy)
                if blocked_x and not blocked_y:
                    yaw = np.pi - yaw
                elif blocked_y and not blocked_x:
                    yaw = -yaw
                else:
                    yaw = yaw + np.pi
                new_yaws[name] = np.arctan2(np.sin(yaw), np.cos(yaw))

    @staticmethod
    def set_pose_when_direction_changed(publishers, set_entity_pose, velocities: list[dict],  new_yaws: dict[float], 
                                        states: dict[tuple[float, float, float, float]]) -> None:
        for name, (topic, msg) in velocities:
            if name in states and not np.isclose(new_yaws[name], states[name][2]):
                x, y, _, _ = states[name]
                set_entity_pose(name, np.array([x, y]), z = 1.1, yaw = new_yaws[name])
            publishers[topic].publish(msg)