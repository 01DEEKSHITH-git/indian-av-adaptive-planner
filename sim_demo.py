import random
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches

SAFETY_RADII = {
    'cattle': 2.5, 'pedestrian': 2.5,
    'auto_rickshaw': 1.8, 'two_wheeler': 1.8,
    'pushcart': 1.3, 'pothole': 1.2, 'barricade': 1.2
}

OBSTACLE_TEMPLATES = [
    ('pothole',       -0.8, 0.0,  0.0, 1.5, 1.4),
    ('pushcart',       1.6, 0.2,  0.0, 2.2, 1.3),
    ('cattle',        -3.4, 0.0,  0.0, 2.0, 0.9),
    ('auto_rickshaw', -1.1, 3.8,  0.15, 2.6, 1.4),
    ('two_wheeler',    1.1, 4.5, -0.2, 1.9, 0.8),
    ('pedestrian',     3.3, 0.0,  0.0, 0.6, 0.6),
    ('barricade',      1.2, 0.0,  0.0, 0.9, 2.0),
]

class Obstacle:
    def __init__(self, cls, x, y, vx, vy, w, h):
        self.cls, self.x, self.y, self.vx, self.vy, self.w, self.h = cls, x, y, vx, vy, w, h

    def step(self, dt, ego_x):
        # Trigger sudden crossing for cattle & pedestrians when AV gets within 28m
        if self.cls == 'cattle' and (self.x - ego_x) < 28.0 and self.vy == 0.0:
            self.vy = 1.25
        elif self.cls == 'pedestrian' and (self.x - ego_x) < 25.0 and self.vy == 0.0:
            self.vy = -0.95
        self.x += self.vx * dt
        self.y += self.vy * dt

dt = 0.05
ego_x, ego_y, ego_yaw, ego_v = 0.0, 0.0, 0.0, 9.5

# Initial obstacles + automatic continuous spawning ahead
obstacles = [
    Obstacle('pothole', 32.0, -0.6, 0.0, 0.0, 1.5, 1.4),
    Obstacle('pushcart', 68.0, 1.4, 0.2, 0.0, 2.2, 1.3),
    Obstacle('cattle', 108.0, -3.4, 0.0, 0.0, 2.0, 0.9),
    Obstacle('auto_rickshaw', 145.0, -1.1, 3.5, 0.15, 2.6, 1.4),
]
next_spawn_x = 185.0

plt.ion()
fig, ax = plt.subplots(figsize=(11, 4.2))

# Runs continuously all along the road until you close the simulation window!
while plt.fignum_exists(fig.number):
    # Spawn new Indian road obstacles ahead as the vehicle moves forward
    while next_spawn_x < ego_x + 120.0:
        cls, y0, vx, vy, w, h = random.choice(OBSTACLE_TEMPLATES)
        obstacles.append(Obstacle(cls, next_spawn_x, y0, vx, vy, w, h))
        next_spawn_x += random.uniform(34.0, 46.0)

    # Remove obstacles far behind the ego vehicle to keep rendering fast
    obstacles = [o for o in obstacles if o.x > ego_x - 20.0]

    min_ttc, target_y, obstacle_ahead = float('inf'), 0.0, False
    for obs in obstacles:
        obs.step(dt, ego_x)
        dx, dy, rad = obs.x - ego_x, obs.y - ego_y, SAFETY_RADII[obs.cls]

        if -1.5 < dx < 36.0 and abs(dy) < (rad + 1.0):
            obstacle_ahead = True
            target_y = np.clip(obs.y - rad - 0.8 if obs.y >= 0 else obs.y + rad + 0.8, -2.2, 2.2)
            if dx > 0 and abs(dy) < (obs.h / 2 + 0.95):
                rel_v = max(ego_v - obs.vx, 1.0)
                min_ttc = min(min_ttc, dx / rel_v)

    if min_ttc < 1.6:
        state, des_v = 'EMERGENCY_BRAKE', 1.5
    elif min_ttc <= 3.2:
        state, des_v = 'YIELD_OR_CREEP', 4.0
    elif obstacle_ahead:
        state, des_v = 'NUDGE_OVERTAKE', 8.0
    else:
        state, des_v, target_y = 'CRUISE', 10.5, 0.0

    ego_v = np.clip(ego_v + 2.8 * (des_v - ego_v) * dt, 0.0, 12.0)
    ego_yaw += 4.5 * (np.arctan2(target_y - ego_y, 6.0) - ego_yaw) * dt
    ego_x += ego_v * np.cos(ego_yaw) * dt
    ego_y += ego_v * np.sin(ego_yaw) * dt

    ax.clear()
    ax.axhline(3.3, color='black', linestyle='--')
    ax.axhline(-3.3, color='black', linestyle='--')
    ax.add_patch(patches.Rectangle((ego_x - 2.1, ego_y - 0.9), 4.2, 1.8, color='#1f77b4'))
    for obs in obstacles:
        ax.add_patch(patches.Circle((obs.x, obs.y), SAFETY_RADII[obs.cls], color='red', alpha=0.18))
        ax.add_patch(patches.Rectangle((obs.x - obs.w/2, obs.y - obs.h/2), obs.w, obs.h, color='#d62728'))
        ax.text(obs.x, obs.y + 0.9, obs.cls, fontsize=8, ha='center')
    ax.set_xlim(ego_x - 10, ego_x + 48)
    ax.set_ylim(-5.5, 5.5)
    ax.set_title(f'Indian AV Adaptive Planner | Dist: {ego_x:.0f} m | State: {state} | Speed: {ego_v:.1f} m/s')
    plt.pause(0.01)
