# คำสั่งทั้งหมด + ที่เก็บไฟล์

> ⏳ = ยังไม่ได้เขียน (จะเพิ่มทีหลัง)

## 0. ทุกครั้งก่อนเริ่ม

**ฝั่งคอม: ทุก terminal**
```bash
source ~/Perception_Final/env.sh        # ROS Humble + venv + workspace, ROS_DOMAIN_ID=30, burger
```

**ฝั่งหุ่น** (ssh ubuntu@<ROBOT_IP>, IP เปลี่ยนตาม WiFi)
```bash
export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=burger
# R1: LiDAR + มอเตอร์ + odom + IMU
ros2 launch turtlebot3_bringup robot.launch.py
# R2: กล้อง (320x240, 10 fps, JPEG 60%: เบา ไม่ทำให้ WiFi ตัน)
ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:="/dev/video0" \
  -p image_size:="[320,240]" -p time_per_frame:="[1,10]" -p image_raw.jpeg_quality:=60
```

**เช็กว่าคอมเห็นหุ่น**
```bash
ros2 node list                      # ต้องเห็น /turtlebot3_node, /v4l2_camera
ros2 topic hz /scan                 # ~5 Hz
ros2 topic hz /image_raw/compressed # ~10 Hz
```

## 1. Build (เฉพาะตอนเพิ่ม node หรือไฟล์ใหม่)
```bash
cd ~/Perception_Final && ./build.sh
```
แก้ `.py` / `.yaml` / launch แล้วไม่ต้อง build ใหม่ ปิดแล้วเปิด node ใหม่ก็พอ

## 2. สร้าง map (ข้อ 1.1)
```bash
# C1: scan_fix + slam_toolbox + RViz   (PID ปิดไว้: WiFi หน่วง 2-3 s ทำให้ PID พาหุ่นหมุนเอง)
ros2 launch perception_final mapping.launch.py
# C2: ขับ (ตรงเข้าหุ่น ไม่ผ่าน PID)
ros2 run turtlebot3_teleop teleop_keyboard
#     ถ้าจะใช้ PID: mapping.launch.py use_pid:=true  แล้ว teleop ต้องใส่ --ros-args -r cmd_vel:=/cmd_vel_manual
# C3: อัด bag (ภาพ + scan + odom + tf)     ใส่ --no-image ถ้าไม่เอาภาพ
~/Perception_Final/tools/record_bag.sh mapping
# เสร็จแล้ว: บันทึก map (ตอน slam ยังเปิดอยู่) แล้ว Ctrl+C ที่ C3
ros2 run nav2_map_server map_saver_cli -f ~/Perception_Final/maps/l_field
```
ลืม save หรือ map_saver ไม่สร้างไฟล์: ดึง map ล่าสุดจาก bag แทนได้
```bash
python3 ~/Perception_Final/tools/map_from_bag.py ~/Perception_Final/bags/<bag> ~/Perception_Final/maps/l_field
```

## 3. ปรับจูนระหว่างรัน (ไม่ต้องปิด node)
```bash
ros2 param set /scan_fix_node yaw_offset_deg 2.0                    # มุม LiDAR
ros2 param set /drive_controller heading_gains "[3.0, 0.5, 0.0]"    # PID ล็อกทิศ
ros2 param set /drive_controller rate_gains "[0.5, 1.0, 0.0]"       # PID ความเร็วหมุน
ros2 param set /drive_controller enable_correction false            # ปิด PID (baseline)
ros2 param set /drive_controller max_correction 0.2                 # จำกัดแรงแก้ของ PID [rad/s]
ros2 topic echo /drive_controller/debug     # [mode, v_ref, w_ref, v_out, w_out, yaw, hold_yaw, heading_err, w_meas]
```
ถ้าค่าที่ลองแล้วดี ให้เอาไปใส่ใน `config/*.yaml` ด้วย ไม่งั้นเปิดรอบหน้าจะกลับเป็นค่าเดิม

## ★ การทดลองทั้งหมดในคำสั่งเดียว (อัด rosbag ทุกขั้น)
```bash
~/Perception_Final/tools/run_all.sh                 # เริ่ม session ใหม่ ทำ step 1-6
N_STATIC=10 N_CROSS=5 CUE=1.3 ~/Perception_Final/tools/run_all.sh   # ค่าเริ่มต้น
SESSION=final_20261202_0900 ~/Perception_Final/tools/run_all.sh 4   # ทำต่อจาก step 4 ใน session เดิม
```
| step | controller | กรณี | รอบ |
|---|---|---|---|
| 1 | DWB | สิ่งกีดขวางนิ่ง | N_STATIC (10) |
| 2 | MPPI | สิ่งกีดขวางนิ่ง | N_STATIC (10) |
| 3 | DWB | คนตัดหน้า ขวา→ซ้าย | N_CROSS (5) |
| 4 | DWB | คนตัดหน้า ซ้าย→ขวา | N_CROSS (5) |
| 5 | MPPI | คนตัดหน้า ขวา→ซ้าย | N_CROSS (5) |
| 6 | MPPI | คนตัดหน้า ซ้าย→ขวา | N_CROSS (5) |

สคริปต์เปิด/ปิด Nav2 + RViz และ rosbag ให้เองทุก step แต่ละ step จะบอกว่าต้องจัดสนามยังไงแล้วรอ Enter
ผล: `results/<SESSION>/<controller>_<case>/`, bag: `bags/<SESSION>/<step>_<controller>_<case>/`, log: `results/<SESSION>/logs/`
ต้องเปิดเองแค่ฝั่งหุ่น (`robot.launch.py`, ไม่ต้องเปิดกล้อง)

## ★ ทดสอบคนเดินตัดหน้าอย่างเดียว (40 รอบ + rosbag)
```bash
~/Perception_Final/tools/run_cross.sh                    # DWB R→L, DWB L→R, MPPI R→L, MPPI L→R  อย่างละ 10
SESSION=cross_20261202_1500 ~/Perception_Final/tools/run_cross.sh 5   # ทำต่อจาก step 5
```
ไม่มีสิ่งกีดขวางนิ่ง, GO ที่ 1.3 m, ผล `results/cross_<เวลา>/`, bag `bags/cross_<เวลา>/`

## 4. Nav2: DWB / MPPI
```bash
# map ต้องมีก่อน (ข้อ 2) — ค่าเริ่มต้นใช้ maps/l_field.yaml
ros2 launch perception_final navigation.launch.py controller:=dwb
ros2 launch perception_final navigation.launch.py controller:=mppi
#   map:=~/Perception_Final/maps/<ชื่อ>.yaml   ใช้ map อื่น
#   global_obstacles:=false   global planner ไม่เห็นสิ่งกีดขวาง → ให้ controller หลบเองล้วนๆ
#   use_pid:=false            Nav2 สั่ง /cmd_vel ตรง ไม่ผ่าน PID
#   rviz:=false
```
ใน RViz: กด **2D Pose Estimate** ตรงตำแหน่งหุ่นก่อน แล้วกด **Nav2 Goal**
ขับ teleop ระหว่างที่ Nav2 เปิดอยู่: `ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=/cmd_vel_manual` (manual ชนะ Nav2 เสมอ)

ดูใน RViz: `/trajectories` = เส้นที่ MPPI สุ่ม, `/marker` = เส้นโค้งที่ DWB สุ่ม

## 5. ⏳ ทดสอบวิ่งตรง / กล้อง / รันการทดลอง
(จะเพิ่มเมื่อเขียนเสร็จ)

## 6. Git
```bash
cd ~/Perception_Final
git add -A && git commit -m "ข้อความ"
git push
```
push ครั้งแรก (ยังไม่มี remote):
```bash
gh repo create babyshark42/Perception_Final --private --source=. --remote=origin --push
```

---

## ที่เก็บไฟล์

| อะไร | อยู่ที่ไหน | ขึ้น git |
|---|---|---|
| **parameter ทั้งหมด** | `ws/src/perception_final/config/` | ✅ |
| ├ มุม LiDAR, EKF | `config/localization.yaml` | ✅ |
| ├ PID | `config/control.yaml` | ✅ |
| ├ การสร้าง map | `config/slam_toolbox.yaml` | ✅ |
| ├ Nav2 ส่วนกลาง (AMCL, planner, costmap, smoother) | `config/nav2/nav2_common.yaml` | ✅ |
| ├ DWB | `config/nav2/controller_dwb.yaml` | ✅ |
| ├ MPPI | `config/nav2/controller_mppi.yaml` | ✅ |
| ├ โหมด reactive ล้วน | `config/nav2/global_reactive.yaml` | ✅ |
| └ ⏳ กล้อง, tracker, การทดลอง | `config/vision.yaml`, `config/perception.yaml`, `config/experiment.yaml` | ✅ |
| โค้ดแต่ละ node | `ws/src/perception_final/perception_final/<module>/` | ✅ |
| launch files | `ws/src/perception_final/launch/` | ✅ |
| RViz config | `ws/src/perception_final/rviz/` | ✅ |
| **map** | `maps/<ชื่อ>.pgm` + `maps/<ชื่อ>.yaml` | ✅ |
| **rosbag** (ภาพ + sensor) | `bags/<วันที่>_<เวลา>_<ชื่อ>/` | ❌ (ใหญ่ เก็บในเครื่อง) |
| ⏳ ผลการทดลอง (CSV, กราฟ) | `results/<controller>_<case>/` | ✅ |
| โจทย์ | `assignment/` | (รอตัดสินใจ) |
| build / install / log | `ws/build`, `ws/install`, `ws/log` | ❌ |
| YOLO model | `~/Perception_Week10/detector_test/yolov8n.pt` | ❌ |
| Python venv (torch, ultralytics) | `~/Perception_Week10/.venv` | ❌ |
