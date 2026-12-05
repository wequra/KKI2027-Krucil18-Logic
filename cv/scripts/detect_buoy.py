#!/usr/bin/env python3
"""Inferensi YOLO deteksi buoy (OAK-D Lite / video / webcam) untuk ASV KKI 2027."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import Any

import cv2
import yaml
from ultralytics import YOLO


def load_config(config_path: Path) -> dict[str, Any]:
    with config_path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="ASV KKI 2027 Buoy Detector (YOLO)")
    parser.add_argument("--weights", type=str, default="cv/weights/best.pt", help="Path bobot .pt/.onnx/.engine")
    parser.add_argument("--config", type=str, default="cv/config/buoy_classes.yaml", help="Path YAML konfigurasi")
    parser.add_argument("--source", type=str, default="0", help="Index webcam (0) atau path file video")
    parser.add_argument("--conf", type=float, default=None, help="Override confidence threshold")
    parser.add_argument("--show", action="store_true", help="Tampilkan jendela preview OpenCV")
    parser.add_argument("--ros2", action="store_true", help="Publish JSON deteksi ke topik /asv/buoy_detections")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    cfg = load_config(Path(args.config))
    model_cfg = cfg.get("model", {})
    conf = args.conf if args.conf is not None else float(model_cfg.get("conf_threshold", 0.45))
    imgsz = int(model_cfg.get("imgsz", 640))

    ros_node = None
    ros_pub = None
    string_msg_cls = None
    if args.ros2:
        import rclpy
        from std_msgs.msg import String as StringMsg

        rclpy.init()
        ros_node = rclpy.create_node("asv_buoy_detector")
        ros_pub = ros_node.create_publisher(StringMsg, "/asv/buoy_detections", 10)
        string_msg_cls = StringMsg

    model = YOLO(args.weights)
    source: int | str = int(args.source) if args.source.isdigit() else args.source
    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        raise RuntimeError(f"Gagal membuka sumber video: {args.source}")

    try:
        while True:
            t0 = time.perf_counter()
            ok, frame = cap.read()
            if not ok:
                break

            results = model.predict(frame, imgsz=imgsz, conf=conf, verbose=False)[0]
            detections = []
            for box in results.boxes:
                cls_id = int(box.cls[0])
                x1, y1, x2, y2 = [round(float(v), 1) for v in box.xyxy[0]]
                detections.append({
                    "class_id": cls_id,
                    "label": model.names.get(cls_id, str(cls_id)),
                    "conf": round(float(box.conf[0]), 3),
                    "bbox_xyxy": [x1, y1, x2, y2],
                    "cx": round((x1 + x2) / 2.0, 1),
                    "cy": round((y1 + y2) / 2.0, 1),
                })

            fps = 1.0 / max(time.perf_counter() - t0, 1e-6)
            payload = {
                "timestamp_ms": int(time.time() * 1000),
                "fps": round(fps, 1),
                "detections": detections,
            }

            if ros_pub is not None and string_msg_cls is not None:
                msg = string_msg_cls()
                msg.data = json.dumps(payload)
                ros_pub.publish(msg)
            else:
                print(json.dumps(payload))

            if args.show:
                annotated = results.plot()
                cv2.putText(
                    annotated,
                    f"FPS: {fps:.1f}",
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 255, 0),
                    2,
                )
                cv2.imshow("ASV Buoy Detection", annotated)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    finally:
        cap.release()
        if args.show:
            cv2.destroyAllWindows()
        if ros_node is not None:
            import rclpy

            ros_node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
