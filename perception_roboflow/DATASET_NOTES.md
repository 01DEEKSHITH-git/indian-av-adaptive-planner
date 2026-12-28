# Perception & Dataset Notes (Roboflow)

## Dataset Overview
- **Total Images:** 4,826 annotated & augmented Indian road images
- **Resolution & Preprocessing:** Resized to `640x640` with lighting, blur, and horizontal flip augmentations
- **Model:** RF-DETR (Small)

## 8 Custom Indian Hazard Classes
1. `auto_rickshaw` — Three-wheelers with frequent sudden lane shifts
2. `two_wheeler` — Scooters and motorcycles weaving through gaps
3. `car_bus_truck` — Standard and heavy commercial vehicles
4. `pedestrian` — Unsignalized road crossers and roadside walkers
5. `pushcart` — Slow-moving street vendors occupying road edges
6. `cattle` — Stray cows/bulls crossing unpredictably
7. `pothole` — Road surface craters requiring lateral nudging
8. `barricade` — Temporary dividers and construction blocks

## Test Set Performance
- **mAP@50:** 80.1%
- **Precision:** 80.8%
- **Recall:** 80.9%
- **Inference Latency:** 8.7 ms per frame
