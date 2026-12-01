# FRA503 (AMR) Final: Reactive Obstacle Avoidance — DWA vs MPPI บน TurtleBot3 จริง

โจทย์: [assignment/FRA503_AMR-Assignment 10.pdf](assignment/FRA503_AMR-Assignment%2010.pdf)

**คำสั่งทั้งหมด + ที่เก็บไฟล์: [COMMANDS.md](COMMANDS.md)**  
**ปัญหาที่เจอและวิธีแก้: [docs/PROBLEMS.md](docs/PROBLEMS.md)**

- สนามกำแพงรูปตัว L ทดสอบเฉพาะการวิ่งเส้นตรง
- 1.1 สร้าง map → 1.2 เทียบ DWA กับ MPPI → 1.3 สิ่งกีดขวางนิ่ง 10 ครั้ง
  → 1.4 คนเดินตัดหน้า ขวา→ซ้าย / ซ้าย→ขวา อย่างละ 10 ครั้ง → 1.5 ทำ 1.3–1.4 ซ้ำด้วย MPPI

งานนี้รวมทุกอย่างที่เรียนมา แยกเป็น module ตามหัวข้อ แต่ละ module มีไฟล์ parameter ของตัวเองใน `config/`

| Module | ทำอะไร | มาจาก | สถานะ |
|---|---|---|---|
| `localization/` | `scan_fix_node` แก้ LiDAR เอียง 1.8°, `ekf_node` รวม odom + IMU | Week 8, Week 9 | ✅ |
| `control/` | `drive_controller` PID ให้หุ่นทำตามคำสั่งตรงๆ (ไม่เลี้ยวเอง) | Week 9 | ✅ |
| mapping | slam_toolbox + `mapping.launch.py` | — | ✅ |
| `vision/` | YOLO + ByteTrack หาคน | Week 10 | ⏳ |
| `perception/` | ติดตามสิ่งกีดขวางด้วย LiDAR + ติดป้าย "คน" จากกล้อง | Week 10/11 | ⏳ |
| navigation | Nav2 + `controller:=dwb\|mppi` (`navigation.launch.py`, `config/nav2/`) | Week 7/8 | ✅ (ทดสอบใน sim แล้ว) |
| `experiment/` | รันทดลองอัตโนมัติ + บันทึกผล | Week 8 | ⏳ |

## โครงสร้าง

```
Perception_Final/
├── env.sh                 source ทุก terminal ฝั่งคอม
├── build.sh               build workspace (ใช้ python ของ venv)
├── assignment/            โจทย์
├── maps/                  map ที่สร้างได้ (.pgm + .yaml)
├── results/               ผลการทดลอง (CSV, กราฟ)
├── tools/record_bag.sh    อัด rosbag (รวมภาพกล้อง) → bags/ (ไม่ขึ้น git)
└── ws/src/perception_final/
    ├── perception_final/
    │   ├── common/utils.py          wrap มุม, PID, ปิด node อย่างปลอดภัย
    │   ├── localization/            scan_fix_node.py, ekf_node.py
    │   └── control/                 drive_controller_node.py
    ├── config/                      ← แก้ parameter ที่นี่
    │   ├── localization.yaml        มุม LiDAR, noise ของ EKF
    │   ├── control.yaml             gain ของ PID
    │   └── slam_toolbox.yaml        การสร้าง map
    ├── launch/mapping.launch.py
    └── rviz/mapping.rviz
```

แก้ไฟล์ `.py` / `.yaml` / launch แล้วไม่ต้อง build ใหม่ (ใช้ `--symlink-install`) ปิดแล้วเปิด node ใหม่ก็พอ
ต้อง `./build.sh` ใหม่เฉพาะตอนเพิ่ม node หรือเพิ่มไฟล์ใหม่

## ติดตั้ง

ใช้ venv ของ Week 10 (มี torch/ultralytics และ numpy < 2) ไม่ต้องติดตั้งซ้ำ

```bash
cd ~/Perception_Final
./build.sh
```

**ทุก terminal ฝั่งคอม:** `source ~/Perception_Final/env.sh` (ตั้ง `ROS_DOMAIN_ID=30`, `TURTLEBOT3_MODEL=burger` ให้แล้ว)

## 1.1 สร้าง map

```bash
# หุ่น T1
ros2 launch turtlebot3_bringup robot.launch.py
# หุ่น T2: กล้อง (ถ้าจะอัดภาพไปด้วย)
ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:="/dev/video0" \
  -p image_size:="[320,240]" -p time_per_frame:="[1,10]" -p image_raw.jpeg_quality:=60

# คอม T1: scan_fix + slam_toolbox + RViz (PID ปิดไว้ ดูหมายเหตุด้านล่าง)
ros2 launch perception_final mapping.launch.py
# คอม T2: ขับตรงเข้าหุ่น
ros2 run turtlebot3_teleop teleop_keyboard
# คอม T3: อัด bag ไว้ (ภาพ + scan + odom + tf)
tools/record_bag.sh mapping
# เสร็จแล้วบันทึก map
ros2 run nav2_map_server map_saver_cli -f ~/Perception_Final/maps/l_field
```

**หมายเหตุ (เก็บ map ครั้งแรก 1 ธ.ค.):** หุ่นหมุนเองไปมาถึง ±150° เพราะ WiFi หน่วง 2–3 s
(วัดจาก bag: คำสั่ง `/cmd_vel` → gyro ตอบสนองช้า 2.0–2.9 s) ทำให้ PID โหมด HOLD แก้ทิศเกินไปเรื่อยๆ จนแกว่งหมุน
แก้: ปิด PID ตอนเก็บ map เป็นค่าเริ่มต้น, เพิ่ม `max_correction` (จำกัดแรงแก้) และ `feedback_timeout`
(ข้อมูล EKF ค้าง → ไม่แก้) ใน `config/control.yaml`

เทคนิค: ขับช้าๆ ให้เห็นทุกมุม วนกลับมาที่จุดเริ่มเพื่อให้เกิด loop closure และระวังอย่าให้คนเดินเข้าไปใน scan

## Topics หลัก

| Topic | จาก | ใช้ทำอะไร |
|---|---|---|
| `/scan_fixed` | scan_fix_node | ทุกอย่างที่ใช้ LiDAR (slam, AMCL, costmap) |
| `/ekf/odom` | ekf_node | yaw / yaw rate ให้ PID |
| `/cmd_vel_manual` | teleop | เข้า drive_controller |
| `/cmd_vel_auto` | Nav2 (velocity_smoother) | เข้า drive_controller |
| `/cmd_vel` | drive_controller | ไปที่หุ่น |
| `/drive_controller/debug` | drive_controller | mode, v/w ที่สั่ง/ส่งออก, yaw, error |
