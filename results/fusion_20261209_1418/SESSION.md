# fusion_20261209_1418 (camera-LiDAR fusion assignment)
started: 2026-12-09 14:18, git 78c44db
MPPI + mppi_narrow.yaml + fine_costmap.yaml (2.5 cm); fusion steps add fusion.launch.py + fusion_layer.yaml
runs per step: 5, GO cue at 1.3 m (crossing), relay: true

## 9 Dec: step 2 (fusion) INVALID - renamed *_INVALID_nogpu
NVIDIA driver/library mismatch after a driver update (nvidia-smi: "Driver/library version mismatch",
torch.cuda.is_available() False). yolo_tracker_node (device '0') crashed on the first image:
the bag has 0 /detections, all 4317 /fusion/objects empty, /fusion/scan all inf.
Those 5 runs were LiDAR only with idle fusion nodes -> not fusion data. Redo step 2 after a PC reboot.
