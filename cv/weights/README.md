# Bobot Model YOLO — ASV KKI 2027

Taruh bobot hasil training di direktori ini dengan nama:
- `best.pt` — bobot PyTorch untuk evaluasi & ekspor.
- `best.engine` — bobot TensorRT FP16 (di-generate langsung di Jetson Orin Nano Super via `python3 cv/scripts/export_tensorrt.py`).

Untuk file bobot >50 MB, gunakan Git LFS (`git lfs track "*.pt"`).
