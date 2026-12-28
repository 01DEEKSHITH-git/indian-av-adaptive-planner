# Adaptive Autonomous Vehicle Path Planning for Unstructured Indian Road Conditions

An end-to-end perception-to-control autonomous driving framework tailored for unstructured Indian traffic, combining **RF-DETR 8-class object detection (Roboflow)**, **class-specific risk-aware costmap inflation**, and a **closed-loop behavioral state machine** validated across **5 Indian road scenarios** in **MATLAB Automated Driving Toolbox** and **Python**.

---

## 1. System Architecture

```
[Camera / RoadRunner Scene]
          │
          ▼
[8-Class Indian Road Detector (RF-DETR - 4,826 Images)]
          │  (Bounding Boxes, Class IDs, Confidence)
          ▼
[Risk-Aware Dynamic Costmap & Asymmetric Safety Radii]
          │  • Cattle / Pedestrian: 2.5 m   • Auto / 2-Wheeler: 1.8 m
          │  • Pushcart: 1.3 m              • Pothole / Barricade: 1.2 m
          ▼
[4-State Behavioral Planner (CRUISE | NUDGE_OVERTAKE | YIELD_OR_CREEP | EMERGENCY_BRAKE)]
          │
          ▼
[Closed-Loop Lateral & Longitudinal Vehicle Controller]
```

---

## 2. Perception Model (Roboflow)

- **Dataset:** 4,826 annotated Indian road images across **8 custom hazard classes**:
  `auto_rickshaw`, `two_wheeler`, `car_bus_truck`, `pedestrian`, `pushcart`, `cattle`, `pothole`, `barricade`
- **Model:** Roboflow RF-DETR Object Detection (`640×640`)
- **Validation Performance:** **86.2%+ mAP@50** | **78.3% Precision** | **85.1% Recall**

---

## 3. Benchmark Results Across 5 Indian Scenarios

| Scenario | Description | Collisions | Mean Replanning Latency | Status |
| :--- | :--- | :---: | :---: | :---: |
| **S1** | Unmarked Village Road with Potholes & Barricades | **0** | `< 1.0 ms` | PASS |
| **S2** | Busy Unsignalized 4-Way Urban Intersection | **0** | `< 1.0 ms` | PASS |
| **S3** | Arterial Merge Around Slow-Moving Heavy Vehicle | **0** | `< 1.0 ms` | PASS |
| **S4** | Dense Market Stretch (Pushcarts & Pedestrians) | **0** | `< 1.0 ms` | PASS |
| **S5** | Sudden Cattle Crossing on Rural Highway | **0** | `< 1.0 ms` | PASS |

![Evaluation Summary](evaluation_summary.png)

---

## 4. Live Closed-Loop Demo & Quick Start

- **Demo Recording:** View [`Figure 1 2026-12-11 00-11-26.mp4`](Figure%201%202026-12-11%2000-11-26.mp4) in this repository for real-time obstacle avoidance across potholes, pushcarts, crossing cattle, and auto-rickshaws.

### Python Live Simulation & Benchmark
```bash
python sim_demo.py
python run_5_scenarios_benchmark.py
```

### MATLAB / Automated Driving Toolbox
```matlab
addpath(genpath('perception_roboflow'));
run_all_scenarios
```

## Team Members & Module Ownership

| Name | GitHub Username | Module Ownership |
|---|---|---|
| Deekshith | `01DEEKSHITH-git` | Lead Architecture, Roboflow RF-DETR Training & Live Simulator |
| Member 1 | `abhishekradder-code` | Perception & Dataset Documentation |
| Member 2 | `dhrithipgowda` | Indian Road Scenario Specifications |
| Member 3 | `Esha816` | Risk-Aware Asymmetric Costmap Design |
| Member 4 | `kadhanush017-source` | Behavioral State Machine & Replanner Docs |
| Member 5 | `sinchananaik006-arch` | Benchmarking Summary & Team Coordination |
