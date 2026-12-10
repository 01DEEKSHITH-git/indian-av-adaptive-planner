# indian-av-adaptive-planner
# Adaptive Path Planning for Autonomous Vehicles in Unstructured Indian Traffic

A closed-loop perception, risk-aware occupancy costmap, and local trajectory replanning framework designed for unmarked roads, unsignalized intersections, sudden cattle crossings, and heterogeneous traffic.

## System Architecture
1. **Perception (`perception_roboflow/`):** YOLOv8s trained on 8 Indian road classes (`auto_rickshaw`, `two_wheeler`, `car_bus_truck`, `pedestrian`, `pushcart`, `cattle`, `pothole`, `barricade`) exported to ONNX.
2. **Scenarios (`scenarios_roadrunner/`):** Unmarked village roads and unsignalized urban intersections modeled in Automated Driving Toolbox / RoadRunner.
3. **Risk-Aware Costmap & Planner (`planner_control/`):** Class-specific lateral inflation buffers (`2.5m` for cattle/pedestrians, `1.8m` for autos/2-wheelers, `1.2m` for potholes/pushcarts) + behavioral state machine (`CRUISE`, `YIELD_OR_CREEP`, `NUDGE_OVERTAKE`, `EMERGENCY_BRAKE`).
4. **Evaluation (`evaluation/`):** Automated batch runner measuring collision count, replanning latency, and lateral jerk.

## Quick Start
- **MATLAB:** Run `evaluation/run_all_scenarios.m` (Requires Automated Driving Toolbox & Navigation Toolbox).
- **Python Lightweight Demo:** Run `python planner_control/python_cosim_demo.py` for an instant 2D closed-loop simulation without MATLAB.
