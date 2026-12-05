#!/usr/bin/env python3
"""Ekspor bobot YOLO (.pt) ke ONNX / TensorRT FP16 untuk Jetson Orin Nano Super."""

import argparse
from ultralytics import YOLO


def main() -> None:
    parser = argparse.ArgumentParser(description="Export YOLO weights to ONNX or TensorRT FP16")
    parser.add_argument("--weights", default="cv/weights/best.pt")
    parser.add_argument("--format", choices=["onnx", "engine"], default="engine")
    parser.add_argument("--imgsz", type=int, default=640)
    args = parser.parse_args()

    model = YOLO(args.weights)
    out_path = model.export(format=args.format, imgsz=args.imgsz, half=(args.format == "engine"))
    print(f"Export selesai: {out_path}")


if __name__ == "__main__":
    main()
