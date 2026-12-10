import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches

SAFETY_RADII = {'cattle': 2.5, 'pedestrian': 2.5, 'auto_rickshaw': 1.8, 'pushcart': 1.3, 'pothole': 1.2}

class Obstacle:
    def __init__(self, cls, x, y, vx, vy, w, h):
        self.cls, self.x, self.y, self.vx, self.vy, self.w, self.h = cls, x, y, vx, vy, w, h
    def step(self, dt, ego_x):
        if self.cls == 'cattle' and (self.x - ego_x) < 28.0:
            self.vy = 1.3
        self.x += self.vx * dt
        self.y += self.vy * dt

dt = 0.05
ego_x, ego_y, ego_yaw, ego_v = 0.0, 0.0, 0.0, 9.0
obstacles = [
    Obstacle('pothole', 32.0, -0.6, 0.0, 0.0, 1.5, 1.4),
    Obstacle('pushcart', 68.0, 1.4, 0.2, 0.0, 2.2, 1.3),
    Obstacle('cattle', 108.0, -3.4, 0.0, 0.0, 2.0, 0.9),
    Obstacle('auto_rickshaw', 142.0, -1.2, 3.5, 0.2, 2.6, 1.4),
]

plt.ion()
fig, ax = plt.subplots(figsize=(10, 4))
for _ in range(360):
    min_ttc, target_y, obstacle_ahead = float('inf'), 0.0, False
    for obs in obstacles:
        obs.step(dt, ego_x)
        dx, dy, rad = obs.x - ego_x, obs.y - ego_y, SAFETY_RADII[obs.cls]
        if 0 < dx < 32.0 and abs(dy) < (rad + 0.9):
            obstacle_ahead = True
            min_ttc = min(min_ttc, dx / max(ego_v - obs.vx, 0.5))
            target_y = np.clip(dy - rad - 0.7 if dy >= 0 else dy + rad + 0.7, -2.1, 2.1)
    if min_ttc < 1.8: state, des_v, target_y = 'EMERGENCY_BRAKE', 0.0, ego_y
    elif min_ttc <= 3.5: state, des_v = 'YIELD_OR_CREEP', 3.2
    elif obstacle_ahead: state, des_v = 'NUDGE_OVERTAKE', 7.5
    else: state, des_v, target_y = 'CRUISE', 10.0, 0.0
    ego_v = np.clip(ego_v + 2.5 * (des_v - ego_v) * dt, 0.0, 12.0)
    ego_yaw += 3.0 * (np.arctan2(target_y - ego_y, 7.5) - ego_yaw) * dt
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
    ax.set_xlim(ego_x - 10, ego_x + 45)
    ax.set_ylim(-5.5, 5.5)
    ax.set_title(f'Indian AV Adaptive Planner | State: {state} | Speed: {ego_v:.1f} m/s')
    plt.pause(0.01)
plt.ioff()
plt.show()