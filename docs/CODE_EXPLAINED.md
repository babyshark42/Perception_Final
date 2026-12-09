# อธิบายโค้ด: Camera-LiDAR Fusion Navigation (package `perception_final`)

เอกสารนี้อธิบายโค้ดทีละส่วน เรียงตามเส้นทางของข้อมูล ตั้งแต่เซนเซอร์บนหุ่นจนถึงคำสั่งเคลื่อนที่ และเครื่องมือที่ใช้ทดลองและวิเคราะห์ผล
คำศัพท์เทคนิคใช้ทับศัพท์ ความหมายดูได้ใน [อภิธานศัพท์](#อภิธานศัพท์) ท้ายเอกสาร

โค้ดทั้งหมดอยู่ใน `ws/src/perception_final/` แบ่งเป็นโมดูลตามหน้าที่:

| โฟลเดอร์ | หน้าที่ | ไฟล์ |
|---|---|---|
| `vision/` | รับภาพจากหุ่น, ตรวจจับวัตถุด้วย YOLO | `image_rotate_node.py`, `yolo_tracker_node.py` |
| `perception/` | **fusion** กล้อง + LiDAR (หัวใจของงานนี้) | `fusion_geometry.py`, `fusion_node.py`, `fusion_view_node.py` |
| `localization/` | ปรับ LiDAR, ส่งต่อข้อมูลหุ่น, EKF | `scan_fix_node.py`, `robot_relay_node.py`, `ekf_node.py` |
| `control/` | PID คุมให้หุ่นวิ่งตามคำสั่งจริง | `drive_controller_node.py` |
| `experiment/` | ส่ง goal ซ้ำ, จับเวลา, บันทึกผล | `experiment_runner_node.py`, `where_am_i.py` |
| `common/` | ฟังก์ชันใช้ร่วม (มุม, PID, ปิด node อย่างปลอดภัย) | `utils.py` |
| `config/` | parameter ทุกตัว (แก้ได้โดยไม่ต้อง build) | `fusion.yaml`, `localization.yaml`, `nav2/*.yaml`, ... |
| `launch/` | เปิดหลาย node พร้อมกัน | `demo.launch.py`, `navigation.launch.py`, `fusion.launch.py`, `check_fusion.launch.py`, `mapping.launch.py` |

---

## สถาปัตยกรรมระบบ

![system architecture](architecture/system_architecture.png)

รวม 30 node (หุ่น 4, คอม 26). ตารางหน้าที่ของแต่ละ node และ topic สำคัญอยู่ใน [README](../README.md#สถาปัตยกรรมระบบ-system-architecture)

## 1. ภาพรวมการไหลของข้อมูล

```
หุ่น (Raspberry Pi)
  turtlebot3 bringup  ──► /odom, /tf, /scan (LiDAR 5 Hz)
  v4l2_camera         ──► /image_raw/compressed (JPEG 320x240, 30 fps)
        │  WiFi (FastDDS unicast)
        ▼
PC
  robot_relay        /odom,/tf ──► /odom_pc, /tf_pc         (รับครั้งเดียว แจกต่อในเครื่อง)
  scan_fix_node      /scan     ──► /scan_fixed              (แก้มุม LiDAR 1.8°)
  image_rotate_node  JPEG      ──► /camera/image_raw + camera_info (หมุนภาพ 90°)
  yolo_tracker_node  ภาพ       ──► /detections              (กรอบวัตถุ + ชนิด + track id)
  fusion_node        /detections + /scan_fixed ──► /fusion/scan, /fusion/objects, /fusion/markers
  Nav2               AMCL (หาตำแหน่ง) + Planner + MPPI controller
                     costmap = static_layer + obstacle_layer(/scan_fixed) + fusion_layer(/fusion/scan) + inflation
  drive_controller   /cmd_vel_auto ──► /cmd_vel ──► หุ่น
  experiment_runner  ส่ง goal, วัดผล ──► results/<session>/<case>/summary.csv
```

**แนวคิด:** กล้องรู้ว่าวัตถุ "คืออะไร" และ "อยู่ทิศไหน" แต่ไม่รู้ระยะ ส่วน LiDAR รู้ระยะแม่นแต่ไม่รู้ว่าชนอะไร และยิงทะลุของใส
fusion จึงใช้กล้องหาวัตถุ แล้วใช้ LiDAR (หรือเรขาคณิตของพื้น) หาระยะ จากนั้นแปลงผลเป็น LaserScan "เสมือน" ที่ Nav2 อ่านได้ทันทีโดยไม่ต้องแก้ Nav2

---

## 2. Vision: รับภาพและตรวจจับวัตถุ

### 2.1 `vision/image_rotate_node.py`
- **ปัญหา:** ภาพดิบ (raw) 640x480 มีขนาดประมาณ 0.9 MB ต่อเฟรม ถ้าส่งแบบนี้ WiFi ของหุ่นจะเต็ม และทำให้ `/scan` กับ `/odom` มาช้าตามไปด้วย
- **วิธี:** subscribe เฉพาะ `/image_raw/compressed` (JPEG) เพื่อลดปริมาณข้อมูลลงประมาณ 10–20 เท่า แล้ว decode และหมุนภาพ 90° บน PC (กล้องติดตะแคงอยู่บนหุ่น)
- **output:** `/camera/image_raw` (240x320 หลังหมุน) และ `/camera/camera_info` ซึ่งปรับ intrinsic matrix K ให้ตรงกับภาพที่หมุนแล้ว (สลับ fx↔fy และ cx↔cy)

### 2.2 `vision/yolo_tracker_node.py`
- ใช้ **YOLOv8n** (โมเดลเล็กที่สุดของ YOLOv8) ตรวจจับวัตถุ 80 class ของ COCO เช่น `person` และ `bottle` แล้วใช้ **ByteTrack** ติดตามวัตถุข้ามเฟรม ทำให้วัตถุเดิมได้ track id เดิม
- **output:** `/detections` (`vision_msgs/Detection2DArray`) แต่ละ detection มี class, score และ bbox (กึ่งกลาง + กว้าง × สูง เป็นพิกเซล)
- **parameter สำคัญ** (`config/fusion.yaml` ส่วน `yolo_tracker_node`):
  - `conf` 0.35: score ต่ำสุดที่ยอมรับ ตั้งต่ำไว้เพื่อให้เห็นขวดใส
  - `imgsz` 640: ขยายภาพ 240x320 ก่อนตรวจจับ ทำให้เห็นวัตถุเล็กได้ดีขึ้น
  - `device` `'0'`: ใช้ GPU ระหว่างวิ่ง GPU ได้ 23.5 Hz ส่วน CPU ได้แค่ 2.4 Hz (ดู PROBLEMS.md ข้อ 24)

---

## 3. Perception: Fusion (ส่วนหลักของงาน)

### 3.1 `perception/fusion_geometry.py`: คณิตศาสตร์ล้วน ไม่มี ROS
แยกออกมาเพื่อให้ทดสอบด้วย unit test ได้ และนำไปใช้ซ้ำในสคริปต์วิเคราะห์ได้

**Frame ที่ใช้**
- `base` (base_link): x ไปหน้า, y ไปซ้าย, z ขึ้น, z = 0 อยู่ที่พื้น
- `cam` (optical frame): z ไปหน้า, x ไปขวา, y ลงล่าง ตามมาตรฐานของ ROS

| ฟังก์ชัน | ทำอะไร |
|---|---|
| `scan_to_points()` | แปลง LaserScan (ระยะ r ที่มุม a) เป็นจุด (r·cos a, r·sin a, 0) และตัดค่า inf/NaN ทิ้ง |
| `camera_to_base()` (บรรทัด 107) | สร้าง rotation R และ translation t ของกล้องเทียบ base จาก `cam_x, cam_y, cam_z, roll, pitch, yaw` |
| `project()` | **pinhole model:** `u = fx·x/z + cx`, `v = fy·y/z + cy` แปลงจุด 3D เป็นพิกเซล |
| `lidar_points_in_box()` (บรรทัด 58) | project จุด LiDAR ทุกจุดลงภาพ แล้วเลือกจุดที่ตกในกรอบ YOLO |
| `ground_point()` (บรรทัด 75) | **ground-plane ranging:** ยิงรังสีจากกล้องผ่านพิกเซลขอบล่างของกรอบไปตัดพื้น z = 0 ได้ตำแหน่ง (x, y) ของวัตถุโดยใช้กล้องอย่างเดียว |
| `virtual_scan()` (บรรทัด 117) | สร้าง LaserScan จากรายการวัตถุ (x, y, รัศมี) |

**สมการของ `ground_point()`:**
```
d_cam = [(u − cx)/fx, (v − cy)/fy, 1]      ทิศของรังสีใน frame กล้อง
d     = R · d_cam                          หมุนเข้า frame base
p     = c + s·d,   s = −c_z / d_z          จุดที่รังสีตัดพื้น (c = ตำแหน่งกล้อง, c_z = ความสูงกล้อง)
```
ถ้า `d_z ≥ 0` แปลว่ารังสีชี้ขึ้นและไม่ตัดพื้น จึงคืนค่า None
ความแม่นของวิธีนี้ขึ้นกับความสูงและมุมก้มของกล้องมาก ระยะคลาดประมาณ Δd ≈ d²/h · Δθ: กล้องสูง 0.12 m ถ้ามุมก้มผิด 1° ที่ระยะ 1 m ระยะจะคลาด 13–17 cm และขอบล่างกรอบคลาด 10 px ทำให้คลาดประมาณ 30–40 cm จึงเชื่อค่านี้แค่ไม่เกิน 2 m (`ground_max_range`)

### 3.2 `perception/fusion_node.py`: รวมข้อมูลและส่งให้ Nav2

**`_on_dets()` (บรรทัด 141) ทำงานทุกครั้งที่มี detection ใหม่:**
1. **กรอง** เอาเฉพาะ class ที่อยู่ใน `classes` และมี score ≥ `min_score`
2. **หาจุดสัมผัสพื้นจากกล้อง** ด้วย `ground_point()` ที่พิกเซลกึ่งกลางขอบล่างของกรอบ ได้ระยะ `gp_d`
3. **หาจุด LiDAR ที่ตกในกรอบ** ด้วย `lidar_points_in_box()`
4. **ตัดพื้นหลัง (background rejection):** จุดที่ไกลกว่า `gp_d + max(background_gap, background_ratio·gp_d)` ถือว่าเป็นของที่อยู่ข้างหลัง
   เช่น ผนังที่มองทะลุขวดใส ปัญหานี้เจอใน simulation: ขวดอยู่ที่ 1.0 m แต่ถูกรายงานว่าอยู่ที่ 3.04 m ซึ่งเป็นระยะของผนัง
5. **เลือกแหล่งระยะ:**
   - เหลือจุด LiDAR ≥ `min_lidar_points` (3 จุด): ใช้ผิวหน้าของกลุ่มจุด (percentile 20 ของระยะ) → `source = lidar` (แม่นกว่า)
   - ไม่พอ (ขวดใส, ของเตี้ยกว่า LiDAR): ใช้จุดตัดพื้นจากข้อ 2 → `source = camera`
6. **รัศมีตาม class** (`_radius()`): ขวด 0.04 m, คน 0.20 + `person_margin` 0.25 = 0.45 m คนจึงได้ระยะเผื่อมากกว่า
7. เลื่อนตำแหน่งจากผิวหน้าออกไปที่จุดศูนย์กลางของวัตถุ แล้วเก็บลง `self.objects` พร้อมเวลา

**`_publish()` (บรรทัด 197) ทำงาน 10 ครั้งต่อวินาที:**
- ลบวัตถุที่ไม่ได้เห็นนานกว่า `hold_time` (0.4 s)
- สร้าง `/fusion/scan`: มุมที่วัตถุบังได้ระยะผิวหน้า มุมอื่นในมุมมองกล้องเป็น **+inf** เพื่อให้ Nav2 ล้าง (clear) วัตถุเก่าออกจาก costmap ได้
- `/fusion/objects` (JSON): label, x, y, distance, bearing, source, score ใช้ดีบักและวิเคราะห์ bag
- `/fusion/markers`: ทรงกระบอกและข้อความแสดงใน RViz

### 3.3 ทำไม `/fusion/scan` ต้องเป็น costmap layer แยก (`config/nav2/fusion_layer.yaml`)
ถ้าใส่ `/fusion/scan` เป็น observation source ใน `obstacle_layer` เดียวกับ LiDAR จริง รังสี LiDAR ที่ทะลุขวดใสจะ **raytrace clear**
ช่องที่ fusion เพิ่ง mark ไปทันที จึงสร้าง `fusion_layer` (ObstacleLayer อีกตัว) ที่อ่าน `/fusion/scan` อย่างเดียว

| parameter | ค่า | เหตุผล |
|---|---|---|
| `inf_is_valid` | True | ให้ค่า +inf ใช้ clear ได้ |
| `raytrace_min_range` | 0.6 | ไม่ลบวัตถุที่อยู่ใกล้กว่า 0.6 m ซึ่งหลุดจากมุมมองกล้องไปแล้วตอนหุ่นเข้าใกล้ |
| `footprint_clearing_enabled` | False | ไม่ลบวัตถุใต้ตัวหุ่น |

### 3.4 `perception/fusion_view_node.py`: ตรวจ calibration ด้วยตา
วาดลงบนภาพกล้องแล้วส่งเป็น `/fusion/debug_image` (เปิดดูใน RViz หรือหน้าต่าง OpenCV):
- **เส้นสีเขียว** ระยะ 0.5 / 1.0 / 1.5 / 2.0 m บนพื้น ถ้าวางเทปที่ 1.0 m จริงแล้วเส้นไม่ทับเทป แปลว่า `cam_pitch` หรือ `cam_z` ผิด
- **จุด LiDAR** (แดง = ใกล้, น้ำเงิน = ไกล) ต้องตกบนวัตถุจริงที่ความสูงประมาณ 17 cm ถ้าเลื่อนไปทางซ้ายหรือขวา แปลว่า `cam_yaw` หรือ `cam_y` ผิด
- **กรอบ YOLO** พร้อมระยะที่ fusion ได้ และแหล่งของระยะ (lidar หรือ camera)
- วาดแค่ 5 fps (`max_rate`) เพื่อไม่แย่ง CPU จาก Nav2

### 3.5 `config/fusion.yaml`: ค่าติดตั้งกล้อง (ค่าปัจจุบัน หลังย้ายกล้อง 8 ธ.ค. ค่ำ)
| ค่า | ความหมาย | ค่าที่ใช้ |
|---|---|---|
| `cam_x` | เลนส์อยู่หน้าจุดกลางหุ่น | 0.068 m (หน้า LiDAR 10 cm) |
| `cam_y` | เยื้องซ้าย (+) หรือขวา (−) | +0.04 m |
| `cam_z` | ความสูงเลนส์จากพื้น | 0.12 m |
| `cam_roll` | เอียงข้าง | −0.125 rad (ภาพเอียงประมาณ 7°) |
| `cam_pitch` | + = ก้ม, − = เงย | +0.036 rad (ก้มประมาณ 2°) |
| `cam_yaw` | + = หันซ้าย | −0.026 rad (ประมาณ −1.5°) |

pitch และ yaw หาจากขวดที่วางรู้ตำแหน่ง (1.20 m กลางทาง) ส่วน roll หาจากความลาดของขอบผนังในภาพ (รายงานหัวข้อ 4.7); x, y, z วัดด้วยไม้บรรทัด

---

## 4. Localization และเครือข่าย

### 4.1 `localization/scan_fix_node.py`
LiDAR ติดตั้งเอียงไปทางซ้าย 1.8° (วัดใน Week 8) node นี้เลื่อน `angle_min` และ `angle_max` ของทุก scan ไป +1.8° แล้วส่งเป็น `/scan_fixed`
ทุก node (AMCL, costmap, fusion) จึงใช้ `/scan_fixed` ทำให้หุ่นไม่วิ่งเฉียง

### 4.2 `localization/robot_relay_node.py`
ใน ROS 2 subscriber แต่ละตัวได้สำเนาข้อมูลแยกกัน ถ้าบน PC มีประมาณ 12 node ที่ฟัง `/tf` ของหุ่น Pi ต้องส่งข้อมูลเดิมซ้ำ 12 ครั้ง (เรียกว่า DDS fan-out)
Pi ทำงานหนักจนไฟตก และ `/odom` มาช้า 1–2 s
relay ช่วยโดยรับจากหุ่นแค่ครั้งเดียว แล้วส่งต่อในเครื่องเป็น `/odom_pc`, `/tf_pc`, `/tf_static_pc`
`navigation.launch.py relay:=true` จะ remap ทุก node ให้อ่านจาก topic ใหม่เหล่านี้

### 4.3 `localization/ekf_node.py`
Extended Kalman Filter รวม wheel odometry กับ gyro ของ IMU ทำให้ได้มุมหันและอัตราการหมุนที่เชื่อได้กว่าใช้ encoder อย่างเดียว ใช้ป้อนให้ PID ในหัวข้อ 5
state = [px, py, θ, v, ω] ใช้ unicycle model

---

## 5. Control: `control/drive_controller_node.py`
หุ่นมีแนวโน้มเลี้ยวเองประมาณ 1–2° ต่อเมตร node นี้อยู่ระหว่าง Nav2 กับหุ่น (`/cmd_vel_auto` → `/cmd_vel`)
ทำงานแบบ **RATE mode:** `ω_out = ω_ref + PID(ω_ref − ω_measured)` ทำให้อัตราการหมุนจริงตามที่ MPPI สั่ง
Nav2 ยังเป็นผู้ตัดสินว่าจะไปทางไหน PID แค่ลบความเบี้ยวของตัวหุ่นเอง

---

## 6. Navigation (Nav2)
- **AMCL:** หาตำแหน่งหุ่นบนแผนที่ด้วย particle filter
- **Planner:** วางเส้นทางบน global costmap
- **MPPI controller** (`controller_mppi.yaml` + `mppi_narrow.yaml`): สุ่ม trajectory หลายพันเส้น ให้คะแนนตาม cost แล้วเลือกคำสั่งความเร็ว
- **Costmap:** `static_layer` (แผนที่) + `obstacle_layer` (LiDAR) + **`fusion_layer`** (fusion) + `inflation_layer` (ขยายสิ่งกีดขวางออกตามขนาดหุ่น); `fine_costmap.yaml` ใช้ความละเอียด 2.5 cm
- `nav2_common.yaml`: `transform_tolerance: 2.0` แก้บั๊กของ Nav2 Humble ที่ goal กลายเป็น (0,0) ถ้า TF เก่า (PROBLEMS.md ข้อ 21)

**Launch files** (`launch/`):

| ไฟล์ | ใช้ทำอะไร |
|---|---|
| `demo.launch.py` | สาธิตด้วยคำสั่งเดียว: `navigation.launch.py` ด้วยค่าเดียวกับการทดลอง (mppi + `mppi_narrow.yaml`, `fine_costmap.yaml`, relay, PID) และ `fusion:=true/false` |
| `navigation.launch.py` | AMCL + Nav2; argument `controller`, `fusion`, `relay`, `use_pid`, `extra_params`, `rviz` |
| `fusion.launch.py` | image_rotate + yolo_tracker + fusion_node + fusion_view + static TF ของกล้อง (navigation `fusion:=true` เรียกให้) |
| `check_fusion.launch.py` | ตรวจ calibration โดยไม่เปิด Nav2 |
| `mapping.launch.py` | ทำแผนที่ (slam_toolbox) |

**ไฟล์ ↔ node:** node ที่เขียนเองแยกไฟล์ละ 1 node รันเดี่ยวได้ด้วย `ros2 run perception_final <executable>`
(ชื่อ executable = ชื่อ node ยกเว้น `robot_relay_node.py` → `robot_relay`, `drive_controller_node.py` → `drive_controller`,
`experiment_runner_node.py` → `experiment_runner`; ลงทะเบียนใน `setup.py`)

---

## 7. Experiment: `experiment/experiment_runner_node.py`
1. รอผู้ทดลองกด Enter
2. ส่ง initial pose (รอบแรก)
3. **รอ TF สด** (`wait_fresh_tf`) ก่อนส่ง goal
4. ส่ง `NavigateToPose` แล้วเริ่มจับเวลาตอน Nav2 รับ goal
5. ระหว่างวิ่งบันทึกตำแหน่ง, คำสั่งความเร็ว, ระยะ LiDAR ใกล้สุด และ recovery
6. ในกรณีคนเดินตัด เมื่อหุ่นวิ่งถึง 1.3 m ในขาที่สอง (นับจากหัวมุม, `cue_along`) จะขึ้น **GO** พร้อมเสียง ให้คนเริ่มเดิน
7. จบรอบ: คำนวณตัวชี้วัดแล้วเขียน `run_XX.csv` และ `summary.csv`; ถ้า SUCCEEDED ใน < 5 s จะติดป้าย `FAKE_SUCCESS`
8. ขับกลับจุดเริ่มอัตโนมัติ

**ตัวชี้วัดใน summary.csv:** `t_total` (เวลารวม), `t_straight` (เวลาในช่วงทางตรง), `max_abs_lat` (เบี่ยงข้างสูงสุด),
`min_front` และ `min_all` (ระยะ LiDAR ใกล้สุดด้านหน้า/รอบตัว), `n_stops` (จำนวนครั้งที่หยุด), `recoveries`, `note` (หมายเหตุที่ผู้ทดลองพิมพ์)

---

## 8. เครื่องมือ (`tools/`)
| ไฟล์ | ใช้ทำอะไร |
|---|---|
| `check_robot.py [--camera]` | ตรวจว่า `/odom`, `/scan` และกล้องมาครบ ไม่ช้า, ตรวจ torque มอเตอร์และแบตเตอรี่, วินิจฉัยนาฬิกาหุ่นคลาด |
| `check_fusion.sh` | ตรวจหุ่นแล้วเปิดหน้าต่าง fusion check (หุ่นไม่วิ่ง) และพิมพ์ `/fusion/objects` ทุก 2 s |
| `run_fusion.sh` | รันแผนการทดลอง 6 step (`STEPS="1 2 3 4 5 6"`): LiDAR/fusion × ขวด/คนเดิน ขวา→ซ้าย/ซ้าย→ขวา พร้อมอัด bag |
| `analyze_fusion.py` | อ่าน bag: แยกรอบ, นับ detection ของ fusion ตาม class และแหล่งระยะ, ความเร็ว YOLO |
| `report_stats.py` | สถิติ (mean, SD, median, Mann-Whitney U) และกราฟในรายงาน |
| `run_all.sh`, `analyze.py` | การทดลอง DWB vs MPPI ของ Assignment 10 |

**วิธีรันแบบย่อ**
```bash
source ~/Perception_Final/env.sh            # ROS, venv, DDS unicast (ROBOT_IP)
~/Perception_Final/tools/check_fusion.sh    # ตรวจกล้อง + LiDAR + calibration
STEPS="1 2" ~/Perception_Final/tools/run_fusion.sh   # LiDAR vs fusion กับขวดใส
python3 ~/Perception_Final/tools/report_stats.py      # สถิติ + กราฟ
```

---

## อภิธานศัพท์

| คำศัพท์ | ความหมาย |
|---|---|
| **AMCL** | Adaptive Monte Carlo Localization: หาตำแหน่งหุ่นบนแผนที่ด้วยการสุ่มจุดเดาจำนวนมาก (particle) แล้วเทียบกับ LiDAR |
| **bbox (bounding box)** | กรอบสี่เหลี่ยมรอบวัตถุที่ YOLO ตรวจจับได้ |
| **ByteTrack** | อัลกอริทึมติดตามวัตถุข้ามเฟรม ให้ id เดิมกับวัตถุเดิม |
| **calibration** | การหาค่าตำแหน่งและมุมจริงของเซนเซอร์ |
| **camera_info / intrinsic (K)** | ค่าภายในของกล้อง: fx, fy (focal length เป็นพิกเซล), cx, cy (จุดกึ่งกลางภาพ) |
| **costmap** | แผนที่ตาราง (grid) ที่แต่ละช่องมี "ราคา" สูงถ้าใกล้สิ่งกีดขวาง Nav2 ใช้วางเส้นทาง |
| **DDS / FastDDS** | ระบบสื่อสารที่ ROS 2 ใช้ส่งข้อมูลระหว่างเครื่อง |
| **discovery (multicast / unicast)** | วิธีที่ node ค้นหากัน: multicast = ประกาศหาทุกเครื่อง, unicast = ระบุ IP ปลายทางตรง ๆ |
| **EKF** | Extended Kalman Filter: รวมข้อมูลหลายเซนเซอร์ที่มีสัญญาณรบกวนให้ได้ค่าประมาณที่ดีกว่า |
| **false positive** | ระบบตรวจจับว่ามีวัตถุ ทั้งที่ไม่มี หรือระบุชนิดผิด |
| **frame** | ระบบพิกัด เช่น map, odom, base_link, camera |
| **fusion** | การรวมข้อมูลจากหลายเซนเซอร์ให้ได้ข้อมูลที่ดีกว่าเซนเซอร์เดี่ยว |
| **ground-plane ranging** | หาระยะวัตถุจากตำแหน่งที่วัตถุแตะพื้นในภาพ โดยรู้ความสูงและมุมของกล้อง |
| **inflation** | การขยายขอบสิ่งกีดขวางใน costmap ให้หุ่นเว้นระยะ |
| **LaserScan** | ข้อความ ROS ของ LiDAR: ระยะทางที่แต่ละมุม |
| **LiDAR** | เซนเซอร์ยิงเลเซอร์วัดระยะรอบตัว (ของหุ่นนี้เป็น 2D ระนาบเดียว สูงประมาณ 17 cm) |
| **Mann-Whitney U test** | การทดสอบทางสถิติว่าสองกลุ่มต่างกันไหม โดยใช้ลำดับของข้อมูล (rank) ไม่ต้องสมมติว่าข้อมูลกระจายแบบปกติ เหมาะกับข้อมูลน้อย |
| **median** | ค่ากลางเมื่อเรียงข้อมูล ทนต่อค่าผิดปกติ (outlier) ดีกว่าค่าเฉลี่ย |
| **MPPI** | Model Predictive Path Integral: controller ที่สุ่ม trajectory จำนวนมากแล้วเลือกคำสั่งจากต้นทุนรวม |
| **Nav2** | ชุดซอฟต์แวร์นำทางของ ROS 2 (localization, planner, controller, recovery) |
| **odom / odometry** | การประมาณการเคลื่อนที่จากล้อ (encoder) |
| **p-value** | ความน่าจะเป็นที่จะเห็นความต่างขนาดนี้ หากจริง ๆ แล้วสองกลุ่มไม่ต่างกัน; p < 0.05 ถือว่าต่างอย่างมีนัยสำคัญ |
| **phantom obstacle** | phantom obstacle: ระบบคิดว่ามีสิ่งกีดขวาง แต่จริง ๆ ไม่มี |
| **pinhole model** | แบบจำลองกล้องรูเข็ม ใช้แปลงจุด 3D เป็นพิกเซล |
| **pitch / yaw / roll** | มุมก้ม-เงย / มุมหันซ้าย-ขวา / มุมเอียงข้าง |
| **raytrace / clearing** | ไล่ตามแนวลำแสง แล้วลบสิ่งกีดขวางเก่าในช่องที่ลำแสงผ่าน |
| **recovery** | พฤติกรรมกู้สถานการณ์ของ Nav2 เมื่อติด เช่น หมุนตัว ถอยหลัง หรือล้าง costmap |
| **relay** | node ที่รับข้อมูลครั้งเดียวแล้วส่งต่อในเครื่อง |
| **ROS 2 / topic / node** | ระบบซอฟต์แวร์หุ่นยนต์ / ช่องข้อมูล / โปรแกรมย่อย |
| **rosbag** | ไฟล์บันทึกข้อความ ROS ระหว่างการทดลอง ใช้วิเคราะห์ย้อนหลัง |
| **SD (standard deviation)** | ส่วนเบี่ยงเบนมาตรฐาน: ข้อมูลกระจายห่างจากค่าเฉลี่ยมากแค่ไหน |
| **TF / transform** | ความสัมพันธ์ตำแหน่งและมุมระหว่าง frame |
| **throttled / under-voltage** | Raspberry Pi ลดความเร็ว CPU เพราะไฟเลี้ยงไม่พอ |
| **virtual scan** | LaserScan ที่สร้างขึ้นจากผล fusion (ไม่ได้มาจากเซนเซอร์จริง) |
| **YOLO (YOLOv8n)** | You Only Look Once: โมเดล deep learning ตรวจจับวัตถุในภาพครั้งเดียว; n = nano (เล็กสุด เร็วสุด) |
