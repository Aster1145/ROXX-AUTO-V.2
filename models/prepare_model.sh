#!/usr/bin/env bash
#
# AirMouse — model installer / validator for models/soldier_yolov8n.blob
#
# Usage:
#   ./models/prepare_model.sh /path/to/soldier_yolov8n.blob   # install a real blob
#   ./models/prepare_model.sh --from-onnx                     # convert models/soldier_yolov8n.onnx
#   ./models/prepare_model.sh --check                         # validate current model file
#
set -euo pipefail

MODELS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET="${MODELS_DIR}/soldier_yolov8n.blob"
ONNX="${MODELS_DIR}/soldier_yolov8n.onnx"

is_placeholder() {
    # The tracked placeholder starts with this banner instead of the "ADAT" magic.
    head -c 32 "$1" 2>/dev/null | grep -q "AIRMOUSE MODEL PLACEHOLDER"
}

check_model() {
    if [[ ! -f "$TARGET" ]]; then
        echo "[check] MISSING: $TARGET"
        echo "[check] oakd_bridge_node.py will run camera-only (no Spatial-YOLO)."
        return 1
    fi
    if is_placeholder "$TARGET"; then
        echo "[check] PLACEHOLDER detected: $TARGET"
        echo "[check] oakd_bridge_node.py will run camera-only (no Spatial-YOLO)."
        echo "[check] Install a real blob:  $0 /path/to/model.blob   (or --from-onnx)"
        return 1
    fi
    local magic size
    magic="$(head -c 4 "$TARGET" | xxd -p 2>/dev/null || echo '?')"
    size="$(stat -c %s "$TARGET" 2>/dev/null || stat -f %z "$TARGET")"
    if [[ "$magic" != "41444154" ]]; then  # "ADAT"
        echo "[check] WARNING: unexpected magic bytes '$magic' (expected 41444154 = 'ADAT')."
        echo "[check] The file will probably fail to load on the OAK-D Lite."
    fi
    if (( size < 50000 )); then
        echo "[check] WARNING: file is only ${size} bytes — likely not a real blob."
    fi
    echo "[check] OK: $TARGET (${size} bytes, magic=${magic})"
    echo "[check] oakd_bridge_node.py will load this model for Spatial-YOLO."
    return 0
}

case "${1:-}" in
    --check)
        check_model
        ;;
    --from-onnx)
        if [[ ! -f "$ONNX" ]]; then
            echo "ERROR: expected ONNX weights at $ONNX" >&2
            echo "Export yours with: yolo export model=best.pt format=onnx imgsz=416" >&2
            exit 1
        fi
        echo "Converting $ONNX -> $TARGET via blobconverter (OpenVINO 2021.4, 6 shaves)..."
        python3 - "$ONNX" "$TARGET" <<'PYEOF'
import sys, blobconverter
src, dst = sys.argv[1], sys.argv[2]
blob = blobconverter.from_onnx(
    model_paths=src,
    data_type="FP16",
    shaves=6,
    version="2021.4",
    output_dir="/tmp",
    optimizer_params=["--reverse_input_channels", "--scale=255"],
)
import shutil; shutil.copy(blob, dst)
print("wrote", dst)
PYEOF
        check_model
        ;;
    "")
        echo "Usage: $0 <model.blob> | --from-onnx | --check" >&2
        exit 2
        ;;
    *)
        SRC="$1"
        if [[ ! -f "$SRC" ]]; then
            echo "ERROR: file not found: $SRC" >&2
            exit 1
        fi
        cp -v "$SRC" "$TARGET"
        check_model
        ;;
esac
