"""
Export the latest ML-Agents ONNX checkpoint to Assets/ with inlined weights.
Usage:
    python export_onnx.py                        # auto-find latest checkpoint
    python export_onnx.py results/reach_v4/RobotArm/RobotArm-2000000.onnx
"""
import sys
import glob
import os
import onnx

def find_latest_onnx(results_dir="results"):
    pattern = os.path.join(results_dir, "**", "*.onnx")
    files = [f for f in glob.glob(pattern, recursive=True)
             if not f.endswith(".data")
             and os.path.exists(f.replace(".onnx", ".onnx.data"))]
    if not files:
        raise FileNotFoundError(f"No .onnx checkpoints with .data found under {results_dir}/")
    return max(files, key=os.path.getmtime)

src = sys.argv[1] if len(sys.argv) > 1 else find_latest_onnx()
dst = "Assets/RobotArm.onnx"

print(f"Source : {src}")
m = onnx.load(src)
onnx.save_model(m, dst, save_as_external_data=False)
print(f"Exported to {dst}")

