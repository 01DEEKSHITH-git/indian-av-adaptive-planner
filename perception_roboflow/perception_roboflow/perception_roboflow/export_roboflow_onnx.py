"""
Downloads your trained dataset/weights from Roboflow and exports an ONNX model
compatible with MATLAB's importNetworkFromONNX().
"""
from roboflow import Roboflow
from ultralytics import YOLO

# Replace with your Roboflow API key and workspace details
API_KEY = "YOUR_ROBOFLOW_API_KEY"
WORKSPACE = "your-workspace"
PROJECT = "indian-av-perception"
VERSION = 1

def main():
    rf = Roboflow(api_key=API_KEY)
    project = rf.workspace(WORKSPACE).project(PROJECT)
    dataset = project.version(VERSION).download("yolov8")

    # Train YOLOv8s on your Indian road dataset
    model = YOLO("yolov8s.pt")
    model.train(data=f"{dataset.location}/data.yaml", epochs=50, imgsz=640)

    # Export to ONNX (opset 12 ensures smooth MATLAB import)
    export_path = model.export(format="onnx", imgsz=640, opset=12, simplify=True)
    print(f"Exported ONNX model to: {export_path}")

if __name__ == "__main__":
    main()
