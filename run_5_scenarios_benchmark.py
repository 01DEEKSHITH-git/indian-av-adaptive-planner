import time
import csv
import numpy as np
import matplotlib.pyplot as plt

SAFETY_RADII = {
    "cattle": 2.5, "pedestrian": 2.5,
    "auto_rickshaw": 1.8, "two_wheeler": 1.8,
    "pushcart": 1.3, "pothole": 1.2, "barricade": 1.2, "truck": 1.5
}

def get_scenario_obstacles(scenario_id):
    # Each obstacle: [cls, x, y, vx, vy, length, width]
    if scenario_id == 1:   # Unmarked Village Road + Potholes & Barricade
        return [["pothole", 45.0, -0.7, 0.0, 0.0, 1.5, 1.5],
                ["barricade", 95.0, 1.1, 0.0, 0.0, 0.8, 2.0]]
    elif scenario_id == 2: # Busy Unsignalized 4-Way Urban Intersection
        return [["auto_rickshaw", 55.0, -2.5, 0.0, 1.8, 2.6, 1.4],
                ["two_wheeler", 75.0, 2.2, -2.0, -0.6, 1.9, 0.8]]
    elif scenario_id == 3: # Arterial Merge Around Slow-Moving Truck
        return [["truck", 45.0, -0.5, 3.8, 0.0, 7.5, 2.4]]
    elif scenario_id == 4: # Dense Market Stretch (Pushcarts + Stepping Pedestrian)
        return [["pushcart", 42.0, -1.8, 0.0, 0.0, 2.2, 1.3],
                ["pedestrian", 68.0, -3.0, 0.0, 0.9, 0.5, 0.5],
                ["pushcart", 92.0, 1.8, 0.0, 0.0, 2.2, 1.3]]
    else:                  # Scenario 5: Sudden Cattle Crossing
        return [["cattle", 65.0, -3.4, 0.0, 0.0, 2.0, 0.9]]

def simulate_scenario(scenario_id):
    dt = 0.05
    ego_x, ego_y, ego_yaw, ego_v = 0.0, 0.0, 0.0, 10.0
    obstacles = get_scenario_obstacles(scenario_id)
    collisions = 0
    latencies_ms = []
    y_hist = []

    for _ in range(360):
        t0 = time.perf_counter()
        min_ttc, target_y, obstacle_ahead = float("inf"), 0.0, False

        for obs in obstacles:
            cls, ox, oy, vx, vy, ol, ow = obs
            if cls == "cattle" and (ox - ego_x) < 28.0:
                vy = 1.25
                obs[4] = vy
            obs[1] += vx * dt
            obs[2] += vy * dt
            ox, oy = obs[1], obs[2]

            dx, dy = ox - ego_x, oy - ego_y
            rad = SAFETY_RADII[cls]

            # Collision check
            if abs(dx) < (ol / 2 + 2.0) and abs(dy) < (ow / 2 + 0.85):
                collisions += 1

            # 1. Start lateral nudge early if obstacle enters safety corridor
            if -1.5 < dx < 36.0 and abs(dy) < (rad + 1.0):
                obstacle_ahead = True
                target_y = np.clip(oy - rad - 0.8 if oy >= 0 else oy + rad + 0.8, -2.2, 2.2)

                # 2. Only trigger TTC braking if obstacle is STILL blocking current lateral path
                if dx > 0 and abs(dy) < (ow / 2 + 0.95):
                    rel_v = max(ego_v - vx, 1.0)
                    min_ttc = min(min_ttc, dx / rel_v)

        # Behavioral Decision State Machine
        if min_ttc < 1.6:
            des_v = 1.5  # Creep slowly while steering clear instead of dead-locking
        elif min_ttc <= 3.2:
            des_v = 4.0
        elif obstacle_ahead:
            des_v = 8.0
        else:
            des_v, target_y = 10.5, 0.0

        # Vehicle Kinematics (responsive steering to clear hazards smoothly)
        ego_v = np.clip(ego_v + 2.8 * (des_v - ego_v) * dt, 0.0, 12.0)
        ego_yaw += 4.5 * (np.arctan2(target_y - ego_y, 6.0) - ego_yaw) * dt
        ego_x += ego_v * np.cos(ego_yaw) * dt
        ego_y += ego_v * np.sin(ego_yaw) * dt

        latencies_ms.append((time.perf_counter() - t0) * 1000.0)
        y_hist.append(ego_y)

    lat_jerk = float(np.mean(np.abs(np.diff(y_hist, n=3))) / (dt ** 3))
    return {
        "Scenario": f"S{scenario_id}",
        "Collisions": collisions,
        "MeanLatency_ms": round(float(np.mean(latencies_ms)), 3),
        "MeanLatJerk": round(lat_jerk, 3),
        "Distance_m": round(float(ego_x), 1),
        "Status": "PASS" if collisions == 0 and ego_x > 110 else "FAIL"
    }

if __name__ == "__main__":
    names = ["S1: Potholes", "S2: Junction", "S3: Truck Merge", "S4: Market", "S5: Cattle"]
    results = [simulate_scenario(i) for i in range(1, 6)]

    with open("benchmark_results.csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=results[0].keys())
        writer.writeheader()
        writer.writerows(results)

    for r in results:
        print(r)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6))
    ax1.bar(names, [r["MeanLatency_ms"] for r in results], color="#1f77b4")
    ax1.axhline(50, color="red", linestyle="--", label="50 ms Real-Time Target")
    ax1.set_ylabel("Mean Latency (ms)")
    ax1.set_title("Closed-Loop Replanning Latency Across All 5 Indian Scenarios")
    ax1.legend()

    ax2.bar(names, [r["MeanLatJerk"] for r in results], color="#2ca02c")
    ax2.set_ylabel("Lateral Jerk (m/s^3)")
    ax2.set_title("Trajectory Smoothness (Lateral Jerk)")

    plt.tight_layout()
    plt.savefig("evaluation_summary.png", dpi=200)
    plt.show()
