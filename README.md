# Camera-LiDAR Fusion Navigation บน TurtleBot3 (ROS 2 Humble + Nav2)

FRA503 Autonomous Mobile Robots — งาน Final (ส่ง 9 ธ.ค. 2569)

**โจทย์:** พัฒนา package ที่ fuse ข้อมูลจาก camera และ LiDAR แล้วนำไปใช้ navigate, อธิบายการทำงานของโค้ด
และเปรียบเทียบข้อดีข้อด้อยระหว่างการ navigate ด้วย LiDAR อย่างเดียว กับ Camera-LiDAR fusion

| เอกสาร | เนื้อหา |
|---|---|
| [report/fusion_report.pdf](report/fusion_report.pdf) ([docx](report/fusion_report.docx)) | **รายงาน:** หลักการ, ผลการทดลอง, สถิติ, กราฟ, ข้อดีข้อด้อย, อภิธานศัพท์ |
| [docs/CODE_EXPLAINED.md](docs/CODE_EXPLAINED.md) ([PDF](report/code_explained.pdf)) | **อธิบายโค้ดทีละส่วน** |
| [docs/PROBLEMS.md](docs/PROBLEMS.md) | ปัญหาที่เจอระหว่างทดลอง พร้อมหลักฐานและวิธีแก้ |
| [COMMANDS.md](COMMANDS.md) | คำสั่งทั้งหมดแบบละเอียด |
| [docs/ASSIGNMENT10.md](docs/ASSIGNMENT10.md) | งานก่อนหน้า: DWB vs MPPI (ใช้ระบบเดียวกัน) |

---

## หลักการโดยย่อ

| เซนเซอร์ | รู้ | ไม่รู้ |
|---|---|---|
| กล้อง + YOLOv8n | วัตถุ**คืออะไร** (ขวด, คน) และอยู่**ทิศไหน** | ระยะ |
| LiDAR 2D (สูง ~17 cm) | **ระยะ** แม่นระดับ cm | ชนิดวัตถุ, ยิงทะลุของใส, ไม่เห็นของเตี้ย |

`fusion_node` รับกรอบวัตถุจาก YOLO แล้วหาระยะด้วย LiDAR ในกรอบนั้น ถ้า LiDAR ไม่เห็น (เช่น ขวดใส) จะคำนวณระยะจาก
จุดที่วัตถุแตะพื้นในภาพแทน (ground-plane) จากนั้นสร้าง **LaserScan เสมือน** `/fusion/scan` ส่งให้ Nav2
เป็น costmap layer แยก (`fusion_layer`) และเว้นระยะจากคนมากกว่าสิ่งของ

```
หุ่น: LiDAR /scan, odom, กล้อง JPEG ──WiFi──► PC: scan_fix ─► /scan_fixed ───────────────┐
                                             image_rotate ─► yolo_tracker ─► /detections ┴► fusion_node ─► /fusion/scan
                                             Nav2 (AMCL + MPPI), costmap = map + LiDAR + fusion_layer ─► /cmd_vel ─► หุ่น
```

## ผลโดยย่อ (หุ่นจริง, 5 รอบต่อกรณี, MPPI)

| กรณี | LiDAR: สำเร็จ / median เวลา | Fusion: สำเร็จ / median เวลา | Mann-Whitney p (เวลา) |
|---|---|---|---|
| ขวดใส | 4/5 / 35.5 s | 5/5 / 50.9 s | 0.016 |
| คนเดินขวาไปซ้าย | 5/5 / 39.2 s | 5/5 / 52.4 s | 0.008 |
| คนเดินซ้ายไปขวา | 5/5 / 38.4 s | 5/5 / 41.6 s | 0.151 |

ผู้ทดลองไม่พบการชนในทุกกรณี; fusion ช้ากว่าเพราะ "สิ่งกีดขวางผี" (YOLO ตรวจจับผิดและค่ากล้องคลาด) และ YOLO บน CPU ทำงานได้แค่ประมาณ 2 Hz
ระหว่างวิ่ง (ย้ายไป GPU แล้วได้ 23.5 Hz) — รายละเอียดและข้อจำกัดอยู่ใน[รายงาน](report/fusion_report.pdf)

![progress](report/figures/fusion_progress.png)

---

## ติดตั้ง

ต้องมี: Ubuntu 22.04, ROS 2 Humble, Nav2, `turtlebot3_msgs`, GPU (NVIDIA) แนะนำสำหรับ YOLO

```bash
git clone https://github.com/babyshark42/Perception_Final.git ~/Perception_Final
cd ~/Perception_Final
# venv ที่มี ultralytics (YOLOv8) — ค่าเริ่มต้นใน env.sh ชี้ไปที่ ~/Perception_Week10/.venv
#   และโมเดล yolov8n.pt (แก้ path ได้ที่ config/fusion.yaml: yolo_tracker_node.model)
./build.sh
```

`env.sh` ตั้งค่า ROS, venv, `ROS_DOMAIN_ID=30` และสร้าง FastDDS profile แบบ **unicast** ไปที่ `ROBOT_IP`
(router ในแล็บทำ multicast ขา PC→หุ่นหาย ทำให้หุ่นไม่ได้รับ `/cmd_vel`) — `ROBOT_IP=none` = multicast ปกติ

---

## วิธีรัน

### 1. ฝั่งหุ่น (ssh เข้า Raspberry Pi)
```bash
ssh ubuntu@<ROBOT_IP>
# นาฬิกา Pi ไม่มี RTC: ถ้า router ไม่มีเน็ต ให้ตั้งเวลาจากคอมก่อน (รันบนคอม)
#   ssh -t ubuntu@<ROBOT_IP> "sudo date -s @$(date +%s)"
export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=burger LDS_MODEL=LDS-01
ros2 launch turtlebot3_bringup robot.launch.py                 # terminal R1: LiDAR + มอเตอร์ + odom
ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:=/dev/video0 \
  -p image_size:="[320,240]" -p time_per_frame:="[1,10]" -p image_raw.jpeg_quality:=60   # R2: กล้อง (เฉพาะ fusion)
```

### 2. ฝั่งคอม: ทุก terminal
```bash
export ROBOT_IP=<ROBOT_IP>          # เช่น 192.168.0.100
source ~/Perception_Final/env.sh
python3 ~/Perception_Final/tools/check_robot.py --camera     # ต้องได้ ROBOT OK (odom ~20 Hz, scan ~5 Hz, delay < 0.5 s, torque ON)
```

### 3. ตรวจกล้องและ calibration (หุ่นไม่วิ่ง)
```bash
~/Perception_Final/tools/check_fusion.sh
```
หน้าต่างแสดงเส้นระยะบนพื้น (0.5–2 m), จุด LiDAR และกรอบ YOLO พร้อมระยะ — วางขวดที่ระยะที่รู้ค่า แล้วดูว่า
`/fusion/objects` ได้ระยะถูก จุด LiDAR ต้องพาดผ่านวัตถุที่สูงประมาณ 17 cm; ปรับค่า `cam_*` ใน
[`config/fusion.yaml`](ws/src/perception_final/config/fusion.yaml) (ไม่ต้อง build ใหม่)

### 4. การทดลองตามแผน (LiDAR vs Fusion)
```bash
STEPS="1 2" ~/Perception_Final/tools/run_fusion.sh     # ขวดใส: 1 = LiDAR, 2 = fusion
STEPS="3 4" ~/Perception_Final/tools/run_fusion.sh     # คนเดิน ขวา→ซ้าย
STEPS="5 6" ~/Perception_Final/tools/run_fusion.sh     # คนเดิน ซ้าย→ขวา
```
แต่ละ step = 5 รอบ (Enter เริ่มทีละรอบ, คนเดินเมื่อขึ้น **GO**); สคริปต์เปิด Nav2 (MPPI) + fusion (เฉพาะ step คู่)
+ RViz + อัด bag เอง; ผลอยู่ที่ `results/fusion_<วันเวลา>/` และ `bags/fusion_<วันเวลา>/`
ตัวเลือก: `RVIZ=false`, `RELAY=false`

ใช้ Nav2 + fusion เองโดยไม่ผ่านสคริปต์:
```bash
ros2 launch perception_final fusion.launch.py
ros2 launch perception_final navigation.launch.py controller:=mppi fusion:=true relay:=true \
  extra_params:=mppi_narrow.yaml,fine_costmap.yaml
```

### 5. วิเคราะห์ผล
```bash
python3 ~/Perception_Final/tools/analyze_fusion.py ~/Perception_Final/bags/fusion_<วันเวลา>   # จาก bag
python3 ~/Perception_Final/tools/report_stats.py                                            # สถิติ + กราฟในรายงาน
```

### 6. ปิดระบบและเก็บหุ่น
1. คอม: Ctrl+C ทุก terminal (`run_fusion.sh`, `check_fusion.sh`, Nav2)
2. หุ่น: Ctrl+C ที่ bringup (R1) และกล้อง (R2)
3. **สั่งปิด Pi ก่อนตัดไฟ** (ป้องกัน SD card เสีย): `sudo shutdown -h now` แล้วรอไฟเขียวบน Pi หยุดกะพริบ ~10–20 s
4. ปิดสวิตช์ OpenCR แล้วถอดแบตเตอรี่ (อย่าเก็บแบต LiPo ทิ้งไว้ต่อกับหุ่น)

---

## โครงสร้าง

```
ws/src/perception_final/
  perception_final/vision/        image_rotate_node, yolo_tracker_node (YOLOv8n + ByteTrack)
  perception_final/perception/    fusion_geometry (คณิตศาสตร์), fusion_node, fusion_view_node
  perception_final/localization/  scan_fix_node (มุม LiDAR 1.8°), robot_relay_node, ekf_node
  perception_final/control/       drive_controller_node (PID)
  perception_final/experiment/    experiment_runner_node, where_am_i
  config/                         fusion.yaml, localization.yaml, nav2/*.yaml (fusion_layer, mppi_narrow, fine_costmap)
  launch/                         navigation, fusion, check_fusion, mapping
tools/                            run_fusion.sh, check_fusion.sh, check_robot.py, analyze_fusion.py, report_stats.py
report/                           รายงาน (PDF/DOCX/HTML) + figures
docs/                             CODE_EXPLAINED.md, PROBLEMS.md, ASSIGNMENT10.md
maps/                             แผนที่สนาม L-field
```

## สถานะและข้อจำกัด
- ข้อมูลในรายงาน (8 ธ.ค.) เก็บด้วยกล้องตำแหน่งเดิม ค่าใน `config/fusion.yaml` ตอนนี้เป็นของ**กล้องตำแหน่งใหม่**:
  ตรวจแล้วว่าถูกที่กลางภาพ (ขวดที่ 1.20 m วัดได้ 1.20–1.26 m, มุม 0°) แต่ขอบภาพยังคลาด
  (roll ~7° ชดเชยใน config แล้ว, focal length ยังไม่ได้ calibrate; รายงานหัวข้อ 4.7) — งานต่อจากนี้อยู่ที่ branch `calib-wip`
- ขวดใสหน้าผนังสีขาว YOLO แทบมองไม่เห็น (fusion ช่วยได้เฉพาะเมื่อ YOLO เห็น)
- เวอร์ชันที่ส่งงาน: tag [`v1.1-submit`](https://github.com/babyshark42/Perception_Final/tree/v1.1-submit)
