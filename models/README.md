# AirMouse Perception Models

This directory holds the neural-network model used by
`airmouse_perception/oakd_bridge_node.py` for onboard **Spatial-YOLO** detection
of survivor targets (`S1`–`S6`) with the OAK-D Lite.

| File | Purpose |
|---|---|
| `soldier_yolov8n.blob` | DepthAI/OpenVINO compiled YOLOv8n model (tracked file is a **placeholder**) |
| `prepare_model.sh` | Installs / validates a real `.blob`, or converts from ONNX |

## Placeholder behaviour (testing *without* a real `.blob`)

The tracked `soldier_yolov8n.blob` is a text placeholder. `oakd_bridge_node.py`
validates the file magic bytes (`ADAT`) and size at startup:

* **Placeholder / invalid** → pipeline runs in *camera-only* mode
  (RGB + stereo depth + IMU + MJPEG on `:8080`), `SpatialDetectionNetwork`
  disabled, warning logged, `/oakd/status` reports `"model_loaded": false`.
* **Valid `.blob`** → full pipeline including Spatial-YOLO
  (`/detections` = `vision_msgs/Detection3DArray` with 3-D spatial coordinates).

This lets you test the complete autonomy loop in `sitl` mode (mock detections
come from `airmouse_sim`) and on hardware with zero downloads.

## Installing a real model

```bash
# Option A: you already have a compiled blob
./models/prepare_model.sh /path/to/soldier_yolov8n.blob

# Option B: convert from ONNX (requires: pip install blobconverter)
#   1. export your trained YOLOv8n:  yolo export model=best.pt format=onnx imgsz=416
#   2. place it here as models/soldier_yolov8n.onnx
./models/prepare_model.sh --from-onnx

# Validate whatever is installed
./models/prepare_model.sh --check
```

### Manual conversion (what `prepare_model.sh --from-onnx` does)

```python
import blobconverter
blobconverter.from_onnx(
    model_paths="soldier_yolov8n.onnx",
    data_type="FP16",
    shaves=6,                       # OAK-D Lite (2x Myriad X) -> use 6
    version="2021.4",               # DepthAI runtime blob version
    output_dir=".",
    optimizer_params=["--reverse_input_channels", "--scale=255"],
)
```

## Model expectations

* **Architecture**: YOLOv8n (nano) — fits OAK-D Lite's 2x Myriad X @ ~20 fps.
* **Input**: `416 x 416`, RGB, letterboxed.
* **Classes** (training labels): at minimum `survivor` / `soldier`. The class
  index-to-name mapping is a ROS parameter (`oakd_bridge.labels`), so the
  workspace works with any single-class detector out of the box.
* **Outputs**: YOLOv8n head (`output0`, `[1, 84, 8400]`) — the wrapper uses
  `dai.node.YoloDetectionNetwork`-style decoding via the DepthAI YOLO support
  (`setNumClasses`, `setCoordinateSize`, anchors). For non-standard heads set
  `oakd_bridge.model_conf` / `oakd_bridge.model_iou` and adjust
  `oakd_bridge.labels`.

## Runtime parameters (`hardware.yaml`)

```yaml
oakd_bridge:
  ros__parameters:
    model_path: "models/soldier_yolov8n.blob"   # resolved relative to the ws root
    model_confidence: 0.55
    model_iou: 0.45
    labels: ["survivor"]
```

> **Opsec note:** real detector weights and `.blob` files stay out of git
> (`models/*.blob` is ignored except the placeholder).
