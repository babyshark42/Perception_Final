# Camera-LiDAR Fusion Navigation บน TurtleBot3 (ROS 2 Humble + Nav2)

FRA503 Autonomous Mobile Robots — งาน Final (ส่ง 9 ธ.ค. 2569)

**โจทย์:** พัฒนา package ที่ fuse ข้อมูลจาก camera และ LiDAR แล้วนำไปใช้ navigate, อธิบายการทำงานของโค้ด
และเปรียบเทียบข้อดีข้อด้อยระหว่างการ navigate ด้วย LiDAR อย่างเดียว กับ Camera-LiDAR fusion

| เอกสาร | เนื้อหา |
|---|---|
| [report/fusion_report.pdf](report/fusion_report.pdf) ([docx](report/fusion_report.docx)) | **รายงาน:** หลักการ, ผลการทดลอง, สถิติ, กราฟ, ข้อดีข้อด้อย, อภิธานศัพท์ |
| [report/FRA503(AMR)_Assignment 11_68401.pdf](<report/FRA503(AMR)_Assignment 11_68401.pdf>) | **ไฟล์ที่ใช้ส่ง** (ชื่อตามรูปแบบรายวิชา) — เนื้อหาเหมือน `fusion_report.pdf` ทุกหน้า |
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

## สถาปัตยกรรมระบบ (System architecture)

![system architecture](docs/architecture/system_architecture.png)

การ์ดละ 1 node: ชื่อไฟล์, ชื่อ node, แล้ว Publishers / Subscribers / Service servers / Service clients / Action servers / Action clients
(`ชื่อ : ชนิด message`) เส้นเขียว = topic จาก publisher ไปทุก subscriber ที่ชื่อตรงกัน, เส้นส้ม = service, เส้นประส้ม = action,
การ์ดกรอบส้ม = `fusion_node` — สร้างด้วย [`tools/arch_diagram.py`](tools/arch_diagram.py) (ไฟล์ขยายได้: [SVG](docs/architecture/system_architecture.svg))

ภาพรวมแบบย่อ (เรียงตามลำดับการทำงาน): [`docs/architecture/overview.png`](docs/architecture/overview.png)

**หน้าที่ของแต่ละ node** (รวม 30 node: บนหุ่น 4, เขียนเอง 9, Nav2 15 (นับจากไฟล์ launch), TF คงที่ 2 — การเชื่อมต่อด้วย topic/service/action ดูได้จากแผนภาพด้านบน)

| กลุ่ม | Node | หน้าที่ |
|---|---|---|
| บนหุ่น (Raspberry Pi) | `turtlebot3_node` | คุยกับบอร์ด OpenCR: รับ /cmd_vel ไปขับมอเตอร์, ส่ง /odom (encoder), /imu, /joint_states, service /motor_power |
|  | `robot_state_publisher` | ส่ง TF ของชิ้นส่วนหุ่นตาม URDF (base_link → base_scan ฯลฯ) |
|  | `hlds_laser_publisher` | driver ของ LiDAR LDS-01 → /scan 360° 5 Hz |
|  | `v4l2_camera` | driver กล้อง USB → /image_raw/compressed (JPEG 320×240) + /camera_info |
| เขียนเอง (perception_final) | `robot_relay` | รับ /odom, /tf, /tf_static จากหุ่นครั้งเดียวแล้วแจกในคอมเป็น /odom_pc, /tf_pc (แก้ DDS fan-out) |
|  | `scan_fix_node` | แก้มุม LiDAR ที่ติดเอียง 1.8° : /scan → /scan_fixed |
|  | `ekf_node` | EKF รวมความเร็วล้อ + gyro → /ekf/odom (อัตราหมุนที่แม่นกว่า encoder) |
|  | `drive_controller` | PID แก้อัตราหมุนให้ตรงคำสั่งของ Nav2: /cmd_vel_auto → /cmd_vel |
|  | `image_rotate_node` | decode JPEG + หมุนภาพ 90° + ปรับ camera_info → /camera/image_raw |
|  | `yolo_tracker_node` | YOLOv8n + ByteTrack บน GPU → /detections (กรอบ, class, score, track id) |
|  | `fusion_node ★` | รวมกรอบ YOLO กับจุด LiDAR (หรือ ground-plane) → ตำแหน่งวัตถุ → /fusion/scan ให้ costmap, /fusion/objects, /fusion/markers |
|  | `fusion_view_node` | วาดภาพตรวจ calibration (เส้นระยะพื้น, จุด LiDAR, กรอบ) → /fusion/debug_image |
|  | `experiment_runner` | ส่ง goal (action navigate_to_pose), สัญญาณ GO ให้คนเดิน, จับเวลา/วัดระยะ → summary.csv |
| Nav2 | `map_server` | โหลดแผนที่ maps/l_field → /map |
|  | `amcl` | particle filter หาตำแหน่งหุ่นบนแผนที่ → TF map→odom |
|  | `bt_navigator (+2 node ย่อย)` | Behavior Tree รับ goal แล้วสั่งวางทาง → ตามทาง → recovery; node ย่อยคือ navigate_to_pose / navigate_through_poses |
|  | `planner_server` | NavFn (Dijkstra) วางเส้นทางบน global costmap → /plan |
|  | `smoother_server` | ทำเส้นทางให้เรียบ |
|  | `controller_server` | MPPI คำนวณ (v, ω) 20 Hz ตามเส้นทางและหลบสิ่งกีดขวาง → /cmd_vel_nav |
|  | `global_costmap / local_costmap` | ตารางราคาสิ่งกีดขวาง: static + LiDAR + fusion_layer + inflation (local 3×3 m, 2.5 cm) |
|  | `behavior_server` | recovery: spin, backup, wait |
|  | `velocity_smoother` | จำกัดความเร่ง: /cmd_vel_nav → /cmd_vel_auto |
|  | `waypoint_follower` | วิ่งผ่านหลายจุด (เปิดไว้ตามมาตรฐาน ไม่ได้ใช้ในการทดลอง) |
|  | `lifecycle_manager ×2` | เปิด node ของ localization และ navigation ตามลำดับ (configure → activate) |
| TF คงที่ของกล้อง | `tf_camera_mount` | base_link → camera_link จากค่า cam_* ใน fusion.yaml |
|  | `tf_camera_optical` | camera_link → camera_optical_frame (หมุนแกนเป็นมาตรฐานกล้อง) |

Action หลัก: `navigate_to_pose` (runner → bt_navigator), `compute_path_to_pose`, `follow_path`, `spin`/`backup`

**Topic สำคัญของ fusion**

| Topic | ชนิด | จาก → ไป | ความถี่ |
|---|---|---|---|
| `/image_raw/compressed` | CompressedImage | หุ่น → image_rotate_node | ~30 Hz (WiFi) |
| `/camera/image_raw`, `/camera/camera_info` | Image, CameraInfo | image_rotate_node → yolo, fusion, view | ~30 Hz |
| `/scan` → `/scan_fixed` | LaserScan | หุ่น → scan_fix_node → fusion, amcl, costmap | 5 Hz |
| `/detections` | vision_msgs/Detection2DArray | yolo_tracker_node → fusion_node | 23.5 Hz (GPU) |
| `/fusion/scan` | LaserScan (virtual) | fusion_node → `fusion_layer` ของ global/local costmap | 10 Hz |
| `/fusion/objects` | String (JSON) | fusion_node → fusion_view_node, bag | 10 Hz |
| `/fusion/markers`, `/fusion/debug_image` | MarkerArray, Image | → rviz2 | 10 / 5 Hz |
| `/cmd_vel_nav` → `/cmd_vel_auto` → `/cmd_vel` | Twist | MPPI → smoother → PID → หุ่น | 20 Hz |

---

## ผลการทดลอง (หุ่นจริง, 5 รอบต่อกรณี, Nav2 MPPI, 8 ธ.ค. 2569)

### ตารางรวม
| กรณี | โหมด | สำเร็จ | เวลาเฉลี่ย (s) | median (s) | min_front เฉลี่ย (m) | min_all เฉลี่ย (m) | หยุดรวม | recovery รวม | YOLO |
|---|---|---|---|---|---|---|---|---|---|
| ขวดใส | LiDAR | 4/5 | 35.4 | 35.5 | 0.265 | 0.145 | 0 | 16 | — |
| ขวดใส | Fusion | 5/5 | 58.7 | 50.9 | 0.291 | 0.164 | 5 | 14 | CPU ~2 Hz |
| คนเดิน ขวา→ซ้าย | LiDAR | 5/5 | 39.7 | 39.2 | 0.206 | 0.152 | 7 | 6 | — |
| คนเดิน ขวา→ซ้าย | Fusion | 5/5 | 52.9 | 52.4 | 0.227 | 0.174 | 11 | 15 | CPU ~2 Hz |
| คนเดิน ซ้าย→ขวา | LiDAR | 5/5 | 50.6* | 38.4 | 0.224 | 0.166 | 6 | 5 | — |
| คนเดิน ซ้าย→ขวา | Fusion | 5/5 | 45.5 | 41.6 | 0.169 | 0.157 | 6 | 12 | CPU 2.4 Hz |
| ขวดใส (หลังปรับปรุง) | Fusion | 1/1 | 83.3 | — | 0.237 | 0.123 | 0 | 3 | GPU 23.5 Hz |

\* รอบ 2 ใช้ 102 s (ผู้ทดลองบันทึกว่าถึงจุดแล้วแต่คำสั่งไม่หยุด สันนิษฐานว่าเกิดจาก odom delay); LiDAR ขวดใส รอบ 2 ABORTED (ไม่ทราบสาเหตุ);
Fusion ขวดใส รอบ 3 มีคนเดินไปชนกำแพงสนามระหว่างวิ่ง ("wall error");
ผู้ทดลองยืนยันว่าไม่มีการชนในชุดขวดใสและคนเดินขวา→ซ้าย (ชุดอื่นไม่ได้บันทึกเรื่องการชน) — ข้อมูลรายรอบอยู่ในภาคผนวกของ[รายงาน](report/fusion_report.pdf) และ `results/*/summary.csv`

### การวิเคราะห์ทางสถิติ
ใช้ **Mann-Whitney U test** (two-sided; exact เมื่อไม่มีค่าซ้ำ, † = มีค่าซ้ำ ใช้ normal approximation + tie correction) เทียบ LiDAR กับ Fusion ในแต่ละกรณี — เลือกเพราะ n = 5 ต่อกลุ่ม
ไม่ควรสมมติการกระจายแบบปกติ จึงใช้ลำดับ (rank) ซึ่งทนต่อรอบผิดปกติ; เวลาใช้เฉพาะรอบที่สำเร็จ
(สคริปต์: [`tools/report_stats.py`](tools/report_stats.py), ผล: [`report/fusion_stats.csv`](report/fusion_stats.csv))

| กรณี | ตัวชี้วัด | LiDAR mean ± SD | LiDAR median | Fusion mean ± SD | Fusion median | p | แปลผล (α = 0.05) |
|---|---|---|---|---|---|---|---|
| ขวดใส | เวลา (s) | 35.4 ± 0.6 (n=4) | 35.5 | 58.7 ± 19.9 (n=5) | 50.9 | 0.016 | **ต่างอย่างมีนัยสำคัญ** |
| ขวดใส | min_front (m) | 0.265 ± 0.119 (n=5) | 0.262 | 0.291 ± 0.018 (n=5) | 0.299 | 0.841 | ไม่พบความต่าง |
| ขวดใส | recovery/รอบ | 3.2 ± 7.2 (n=5) | 0.0 | 2.8 ± 4.1 (n=5) | 1.0 | 0.264† | ไม่พบความต่าง |
| คนเดิน ขวา→ซ้าย | เวลา (s) | 39.7 ± 1.5 (n=5) | 39.2 | 52.9 ± 6.5 (n=5) | 52.4 | 0.008 | **ต่างอย่างมีนัยสำคัญ** |
| คนเดิน ขวา→ซ้าย | min_front (m) | 0.206 ± 0.062 (n=5) | 0.176 | 0.227 ± 0.043 (n=5) | 0.218 | 0.421 | ไม่พบความต่าง |
| คนเดิน ขวา→ซ้าย | recovery/รอบ | 1.2 ± 1.6 (n=5) | 0.0 | 3.0 ± 2.5 (n=5) | 2.0 | 0.202† | ไม่พบความต่าง |
| คนเดิน ซ้าย→ขวา | เวลา (s) | 50.6 ± 29.0 (n=5) | 38.4 | 45.5 ± 7.4 (n=5) | 41.6 | 0.151 | ไม่พบความต่าง |
| คนเดิน ซ้าย→ขวา | min_front (m) | 0.224 ± 0.020 (n=5) | 0.219 | 0.169 ± 0.028 (n=5) | 0.165 | 0.008 | **ต่างอย่างมีนัยสำคัญ** |
| คนเดิน ซ้าย→ขวา | recovery/รอบ | 1.0 ± 2.2 (n=5) | 0.0 | 2.4 ± 1.7 (n=5) | 2.0 | 0.104† | ไม่พบความต่าง |

**สรุป:** fusion ช้ากว่าอย่างมีนัยสำคัญในกรณีขวดใสและคนเดินขวา→ซ้าย; คนเดินซ้าย→ขวา fusion เข้าใกล้คนมากกว่า
(ทั้งที่ควรเว้นระยะมากกว่า — สอดคล้องกับ YOLO บน CPU ที่ได้แค่ 2.4 Hz จน fusion แทบไม่เห็นคน); recovery ไม่ต่างอย่างมีนัยสำคัญ
**ข้อจำกัด:** n = 5 ต่อกลุ่ม (p ต่ำสุดที่เป็นไปได้ = 0.008), ทดสอบ 9 คู่จึงอาจมีผลบวกลวงได้บ้าง, "ไม่พบความต่าง" ≠ "เหมือนกัน"

### กราฟ
**ผลทุกรอบ** (จุด = 1 รอบ, เส้นดำ = median, จุดกลวง = ไม่สำเร็จ)
![metrics](report/figures/fusion_metrics.png)

**ระยะที่วิ่งได้หลังส่ง goal** — LiDAR ออกตัวทันที, fusion หลายรอบค้างที่ ~0.2 m นาน 15–40 s (phantom obstacle)
![progress](report/figures/fusion_progress.png)

**เส้นทางในแผนที่ กรณีขวดใส**
![paths](report/figures/fusion_paths.png)

**ความเร็ว YOLO** — บน CPU ระหว่างวิ่งเหลือ 2.4 Hz, ย้ายไป GPU ได้ 23.5 Hz
![yolo](report/figures/fusion_yolo_rate.png)

**การ calibrate กล้อง** — (a) ค่าเดา: ขวดกลางทางไปอยู่ขอบขวาของภาพ (b) หลัง calibrate: ขวดใส 1.20 m วัดได้ 1.23 m, มุม 0°
(c) ขวดทึบเยื้องซ้าย: LiDAR ยิงโดน แต่กรอบ YOLO ไม่ถึงก้นขวด ทำให้ระยะจากกล้องคลาด
![calib](report/figures/fusion_calib.png)

### ข้อดีข้อด้อย (สรุปจากข้อมูล)
| หัวข้อ | LiDAR อย่างเดียว | Camera-LiDAR Fusion |
|---|---|---|
| วัตถุใส / เตี้ย | ❌ ไม่เห็น (ขวดใสโปร่งต่อ laser) | ✅ เห็นจากกล้อง — แต่เฉพาะเมื่อพื้นหลังมี contrast; หน้าผนังขาว YOLO ไม่เห็นเลย |
| รู้ชนิดวัตถุ | ❌ | ✅ เว้นระยะจากคนมากกว่า (+0.25 m) |
| ความแม่นของระยะ | ✅ ระดับ cm | ⚠️ ระยะจากกล้องขึ้นกับ calibration และขอบล่างของกรอบ YOLO |
| ความน่าเชื่อถือ | ✅ ไม่มี phantom obstacle, ผลสม่ำเสมอ | ❌ false positive → หุ่นค้าง/หมุน (ช้ากว่า 13–23 s อย่างมีนัยสำคัญ) |
| มุมมอง | ✅ 360° | ⚠️ ~48° ด้านหน้า |
| ทรัพยากร | ✅ เบา | ❌ ภาพ 30 fps ผ่าน WiFi, ต้องใช้ GPU |
| การติดตั้ง | ✅ ใช้ได้ทันที | ❌ ต้อง calibrate กล้อง (6 ค่า + intrinsic) |

---

## อธิบายโค้ด

ฉบับเต็ม (ทุก node, สมการ, เลขบรรทัด, อภิธานศัพท์): [docs/CODE_EXPLAINED.md](docs/CODE_EXPLAINED.md) ([PDF](report/code_explained.pdf))

### โมดูล
| โฟลเดอร์ (`ws/src/perception_final/perception_final/`) | หน้าที่ |
|---|---|
| `vision/image_rotate_node.py` | รับภาพ JPEG จากหุ่น (ประหยัด WiFi) → decode + หมุน 90° → `/camera/image_raw` + `camera_info` |
| `vision/yolo_tracker_node.py` | YOLOv8n + ByteTrack → `/detections` (class, score, bbox, track id); `device: '0'` = GPU |
| `perception/fusion_geometry.py` | คณิตศาสตร์ล้วน (ไม่มี ROS, unit-test ได้): transform, pinhole projection, ground-plane, virtual scan |
| `perception/fusion_node.py` | **หัวใจ:** รวม detection + LiDAR → `/fusion/scan`, `/fusion/objects`, `/fusion/markers` |
| `perception/fusion_view_node.py` | วาดเส้นระยะบนพื้น, จุด LiDAR, กรอบ YOLO ลงภาพ → ใช้ตรวจ calibration |
| `localization/scan_fix_node.py` | แก้มุม LiDAR 1.8° → `/scan_fixed` |
| `localization/robot_relay_node.py` | รับ `/odom` `/tf` จากหุ่นครั้งเดียวแล้วแจกในเครื่อง (ลดภาระ Pi) |
| `localization/ekf_node.py`, `control/drive_controller_node.py` | EKF (ล้อ + gyro) และ PID ให้หุ่นหมุนตามคำสั่งจริง |
| `experiment/experiment_runner_node.py` | ส่ง goal ซ้ำ, จับเวลา, สัญญาณ GO ให้คนเดิน, บันทึก `summary.csv` |

### ขั้นตอนใน `fusion_node` (ต่อ 1 detection)
1. **กรอง** class ที่สนใจ (bottle, person, cup, chair, …) และ score ≥ 0.35
2. **จุดแตะพื้นจากกล้อง** (`ground_point`) — ยิงรังสีจากกล้องผ่านพิกเซลกึ่งกลางขอบล่างของกรอบไปตัดพื้น z = 0:
   ```
   d_cam = [(u − cx)/fx, (v − cy)/fy, 1]      ทิศรังสีใน frame กล้อง
   d     = R · d_cam                          หมุนเข้า frame หุ่น (R จาก cam_roll/pitch/yaw)
   p     = c + s·d ,  s = −c_z / d_z          จุดตัดพื้น (c = ตำแหน่งกล้อง, c_z = ความสูง)
   ```
3. **จุด LiDAR ในกรอบ** (`lidar_points_in_box`) — project ทุกจุดด้วย pinhole `u = fx·x/z + cx`, `v = fy·y/z + cy`
4. **ตัดพื้นหลัง** — จุดที่ไกลกว่า `ระยะจุดแตะพื้น + max(0.30 m, 30%)` คือของที่อยู่หลังวัตถุ (เช่น ผนังที่มองทะลุขวดใส)
5. **เลือกแหล่งระยะ** — เหลือจุด LiDAR ≥ 3 → ใช้ผิวหน้า (percentile 20) `source = lidar`; ไม่พอ → ใช้จุดแตะพื้น `source = camera`
6. **รัศมีตาม class** — ขวด 0.04 m, คน 0.20 + social margin 0.25 m
7. **Virtual LaserScan** (10 Hz) — มุมที่วัตถุบังได้ระยะผิวหน้า มุมอื่นในมุมมองกล้องเป็น +inf (ให้ Nav2 ล้าง costmap ได้); เก็บวัตถุไว้ 0.4 s

### ทำไมต้องเป็น costmap layer แยก (`config/nav2/fusion_layer.yaml`)
ถ้าใส่ `/fusion/scan` ใน `obstacle_layer` เดียวกับ LiDAR รังสี LiDAR ที่ทะลุขวดใสจะ **raytrace clear** ช่องที่ fusion mark ไว้ทันที
จึงแยกเป็น `fusion_layer` (`inf_is_valid: true`, `raytrace_min_range: 0.6` ไม่ลบวัตถุใกล้ที่หลุดจากมุมกล้องไปแล้ว)

### ค่าที่ปรับได้ (`config/fusion.yaml`, ไม่ต้อง build ใหม่)
`cam_x/y/z/roll/pitch/yaw` (ตำแหน่ง-มุมกล้อง), `classes`, `radius_<class>`, `person_margin`, `min_score`, `min_lidar_points`,
`background_gap/ratio`, `ground_max_range` (2 m), `hold_time`, และของ YOLO: `model`, `conf`, `imgsz`, `device`

---

## Node และ launch file

node ที่เขียนเอง **แยกไฟล์ละ 1 node** (`ws/src/perception_final/perception_final/`); รันเดี่ยวได้ด้วย `ros2 run perception_final <executable>`

| ไฟล์ | node | executable | เปิดโดย launch |
|---|---|---|---|
| `vision/image_rotate_node.py` | `/image_rotate_node` | `image_rotate_node` | fusion |
| `vision/yolo_tracker_node.py` | `/yolo_tracker_node` | `yolo_tracker_node` | fusion |
| `perception/fusion_node.py` | `/fusion_node` | `fusion_node` | fusion |
| `perception/fusion_view_node.py` | `/fusion_view_node` | `fusion_view_node` | fusion, check_fusion |
| `localization/scan_fix_node.py` | `/scan_fix_node` | `scan_fix_node` | navigation, check_fusion, mapping |
| `localization/robot_relay_node.py` | `/robot_relay` | `robot_relay` | navigation (`relay:=true`) |
| `localization/ekf_node.py` | `/ekf_node` | `ekf_node` | navigation, mapping (`use_pid:=true`) |
| `control/drive_controller_node.py` | `/drive_controller` | `drive_controller` | navigation, mapping (`use_pid:=true`) |
| `experiment/experiment_runner_node.py` | `/experiment_runner` | `experiment_runner` | `tools/run_fusion.sh` (ros2 run) |

ไฟล์ที่ไม่ใช่ node: `perception/fusion_geometry.py` (คณิตศาสตร์ของ fusion), `common/utils.py` (ฟังก์ชันใช้ร่วม), `experiment/where_am_i.py` (พิมพ์ตำแหน่งหุ่น)

| launch file (`ws/src/perception_final/launch/`) | ใช้ทำอะไร |
|---|---|
| `demo.launch.py` | **สาธิตด้วยคำสั่งเดียว**: navigation + fusion ด้วยค่าเดียวกับการทดลอง (`fusion:=false` = LiDAR อย่างเดียว) |
| `navigation.launch.py` | AMCL + Nav2 (`controller:=dwb\|mppi`, `fusion`, `relay`, `use_pid`, `extra_params`, `rviz`) |
| `fusion.launch.py` | กล้อง → YOLO → fusion_node → `/fusion/scan` (+ fusion_view, TF กล้อง); navigation `fusion:=true` เรียกให้เอง |
| `check_fusion.launch.py` | ตรวจ calibration กล้อง/LiDAR โดยไม่เปิด Nav2 (หุ่นไม่วิ่ง) |
| `mapping.launch.py` | ทำแผนที่ด้วย slam_toolbox |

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
# นาฬิกา Pi ไม่มี RTC: ถ้า check_robot.py บอกว่า topic ทุกตัวคลาด +N s ให้รันบนหุ่น
#   sudo date -s "+N seconds"        (N จาก check_robot.py แล้วรีสตาร์ท bringup)
# (ssh "sudo date -s @$(date +%s)" จากคอมจะคลาดเท่าเวลาที่พิมพ์รหัส: 9 ธ.ค. คลาด 6-23 s)
export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=burger LDS_MODEL=LDS-01
ros2 launch turtlebot3_bringup robot.launch.py                 # terminal R1: LiDAR + มอเตอร์ + odom
# terminal R2: กล้อง (เฉพาะ fusion)
ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:=/dev/video0 \
  -p image_size:="[320,240]" -p time_per_frame:="[1,10]" -p image_raw.jpeg_quality:=60
```

### 2. ฝั่งคอม: ทุก terminal
```bash
export ROBOT_IP=<ROBOT_IP>          # เช่น 192.168.0.100
source ~/Perception_Final/env.sh
# ต้องได้ ROBOT OK (odom ~20 Hz, scan ~5 Hz, delay < 0.5 s, torque ON)
python3 ~/Perception_Final/tools/check_robot.py --camera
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
แต่ละ step = 5 รอบ; สคริปต์เปิด Nav2 (MPPI) + fusion (เฉพาะ step คู่) + RViz + อัด bag เอง;
ผลอยู่ที่ `results/fusion_<วันเวลา>/` และ `bags/fusion_<วันเวลา>/`; ตัวเลือก: `RVIZ=false`, `RELAY=false`, `N=10`, `MAP=...`

**เตรียมสนามแต่ละ step**

| step | โหมด | กรณี | กล้องบนหุ่น | จัดสนาม / คนทำอะไร |
|---|---|---|---|---|
| 1 | LiDAR | ขวดใส | **ปิด** | ขวดใสในขาแรก ห่างเทปจุดเริ่ม 1.20 m ห่างผนังขวา ~30 cm (อยู่บนแนวที่หุ่นวิ่ง); ไม่มีของอื่น |
| 2 | Fusion | ขวดใส | **เปิด** | เหมือน step 1 |
| 3 | LiDAR | คน ขวา→ซ้าย | ปิด | ไม่มีของวาง; คนยืนนอกทางด้าน**ขวา**ของหุ่นในขาที่สอง (~1.3–2 m หลังหัวมุม); ได้ยิน **GO** แล้วเดินข้ามด้วยความเร็วคงที่ |
| 4 | Fusion | คน ขวา→ซ้าย | เปิด | เหมือน step 3 |
| 5 | LiDAR | คน ซ้าย→ขวา | ปิด | เหมือน step 3 แต่คนยืนด้าน**ซ้าย** |
| 6 | Fusion | คน ซ้าย→ขวา | เปิด | เหมือน step 5 |

เปิด/ปิดกล้องที่หุ่น (terminal R2): เปิดด้วยคำสั่ง `v4l2_camera_node` ในขั้น 1, ปิดด้วย Ctrl+C;
สคริปต์ตรวจกล้องให้เองก่อน step fusion (`check_robot.py --camera`)

**ทำอะไรในแต่ละรอบ** (สคริปต์ถามทีละขั้นใน terminal)
1. สคริปต์แสดงวิธีจัดสนามของ step → จัดสนาม → **Enter** (หรือ `s` = ข้าม step)
2. สคริปต์ตรวจหุ่น (`check_robot.py`) → เปิด Nav2 + fusion + อัด bag อัตโนมัติ
3. วางหุ่นบนเทปจุดเริ่ม หันไปตามทาง → `[run 1/5] Enter = start` (รอบแรกส่ง initial pose ให้เอง;
   ถ้า AMCL ไม่ตรง ให้ใช้ 2D Pose Estimate ใน RViz แล้วกด `i`)
4. หุ่นวิ่งเอง (กรณีคน: มีเสียงและคำว่า **GO** เมื่อหุ่นถึง 1.3 m ในขาที่สอง → คนเริ่มเดิน)
5. จบรอบ สคริปต์แสดงผล → พิมพ์**หมายเหตุ** (เช่น "ชนขวด", "คนเดินช้า") หรือ Enter = ไม่มี; `x` = ทิ้งรอบนี้ (ไม่บันทึก แล้วทำรอบเดิมซ้ำ)
   — สคริปต์เตือนให้ทิ้งเองถ้า `/odom` ช้าเกิน 0.5 s หรือหุ่นขยับไม่ถึง 0.5 m
6. `clear the field, Enter` → เก็บของ/คนออกจากทาง → Enter → หุ่นขับกลับจุดเริ่มเอง → กลับไปข้อ 3 จนครบ 5 รอบ
7. ครบ step สคริปต์ปิด Nav2 และ bag แล้วไป step ถัดไป; ทำต่อจากที่ค้าง: `SESSION=fusion_<วันเวลา> tools/run_fusion.sh <step>`

**สาธิตด้วยคำสั่งเดียว (ไม่ผ่านสคริปต์ทดลอง)** — ใช้ค่าเดียวกับการทดลอง แล้วส่ง goal เองใน RViz ("2D Goal Pose"):
```bash
ros2 launch perception_final demo.launch.py                  # Camera-LiDAR fusion
ros2 launch perception_final demo.launch.py fusion:=false    # LiDAR อย่างเดียว (ไว้เปรียบเทียบ)
```
ตรวจกล้อง/fusion โดยหุ่นไม่วิ่ง: `ros2 launch perception_final check_fusion.launch.py` (หรือ `tools/check_fusion.sh`)

สนามอื่น: ทำ map ด้วย `ros2 launch perception_final mapping.launch.py` + teleop แล้ว `ros2 run nav2_map_server map_saver_cli -f ~/Perception_Final/maps/<ชื่อ>` จากนั้นเพิ่ม `map:=~/Perception_Final/maps/<ชื่อ>.yaml` ท้ายคำสั่ง demo (หรือ `MAP=... tools/run_fusion.sh`); คำสั่งรันแยกทีละ node อยู่ใน [cheat sheet หัวข้อ 16–17](docs/CHEAT_SHEET.md)

### 5. วิเคราะห์ผล
```bash
cd ~/Perception_Final
python3 tools/analyze_fusion.py bags/fusion_<วันเวลา>   # วิเคราะห์จาก bag
python3 tools/report_stats.py         # สถิติ + กราฟในรายงาน
python3 tools/arch_diagram.py         # แผนภาพ architecture (SVG/PNG)
python3 tools/build_code_appendix.py  # ภาคผนวก ก + ค ของรายงาน (ต้องมี pip markdown)
tools/build_report_pdf.sh             # รายงาน PDF/DOCX (หน้า architecture เป็น A3)
```

### 6. ปิดระบบและเก็บหุ่น
1. คอม: Ctrl+C ทุก terminal (`run_fusion.sh`, `check_fusion.sh`, Nav2)
2. หุ่น: Ctrl+C ที่ bringup (R1) และกล้อง (R2)
3. **สั่งปิด Pi ก่อนตัดไฟ** (ป้องกัน SD card เสีย): `sudo shutdown -h now` แล้วรอไฟเขียวบน Pi หยุดกะพริบ ~10–20 s
4. ปิดสวิตช์ OpenCR แล้วถอดแบตเตอรี่ (อย่าเก็บแบต LiPo ทิ้งไว้ต่อกับหุ่น)

---

## แผนที่ไฟล์: อะไรอยู่ไหน

### ส่งงาน (อ่านตรงนี้ก่อน)
| ต้องการ | ไฟล์ |
|---|---|
| **รายงานฉบับเต็ม (ไฟล์เดียว: รวมอธิบายโค้ดเป็นภาคผนวก ก)** | [`report/fusion_report.pdf`](report/fusion_report.pdf) (มี `.docx`, `.html`) |
| อธิบายโค้ด (แยกไฟล์) | [`report/code_explained.pdf`](report/code_explained.pdf), ต้นฉบับ [`docs/CODE_EXPLAINED.md`](docs/CODE_EXPLAINED.md) |
| แผนภาพ system architecture | [`docs/architecture/`](docs/architecture/) (`.png`, `.svg`, `.dot`) |
| ปัญหาที่พบ ข้อ 1–33 | [`docs/PROBLEMS.md`](docs/PROBLEMS.md) |
| กราฟทั้งหมดในรายงาน | [`report/figures/`](report/figures/) |
| ตารางสถิติ (Mann-Whitney) | [`report/fusion_stats.csv`](report/fusion_stats.csv), [`report/fusion_stats.html`](report/fusion_stats.html) |

### ข้อมูลการทดลอง
| ต้องการ | ไฟล์ |
|---|---|
| **ดัชนีข้อมูลทุก session** (โฟลเดอร์ไหนคือกรณีไหน ใช้ที่หัวข้อไหน) | [`results/README.md`](results/README.md) |
| ผลรายรอบของงาน fusion | `results/fusion_20261208_{1442,1603,1612,1643}/<กรณี>/summary.csv` |
| กราฟรายรอบ | `results/<session>/<กรณี>/per_run/` |
| log ของทุก node | `results/<session>/logs/` |
| session ที่หยุดกลางทาง (ไม่ใช้ในรายงาน) | `results/trials/` |
| rosbag | `bags/<session>/` — อยู่ในเครื่องที่ทดลองเท่านั้น (666 MB, ไม่ขึ้น git) |
| รูปหน้าจอ + วิดีโอระหว่างทดลอง | [`รูป+วิดีโอการทดลอง/`](รูป+วิดีโอการทดลอง/) |
| แผนที่สนาม | `maps/l_field.{pgm,yaml}`, รูปสนามจริง `maps_pics/` |

### โค้ด
```
ws/src/perception_final/                ROS 2 package (colcon build ด้วย ./build.sh)
  perception_final/vision/              image_rotate_node, yolo_tracker_node (YOLOv8n + ByteTrack)
  perception_final/perception/          fusion_geometry (คณิตศาสตร์), fusion_node, fusion_view_node
  perception_final/localization/        scan_fix_node (มุม LiDAR 1.8°), robot_relay_node, ekf_node
  perception_final/control/             drive_controller_node (PID)
  perception_final/experiment/          experiment_runner_node, where_am_i
  config/fusion.yaml                    ค่ากล้อง + fusion + YOLO (แก้ได้ไม่ต้อง build)
  config/nav2/                          nav2_common, controller_mppi/dwb, mppi_narrow, fine_costmap, fusion_layer
  launch/                               demo (สาธิตคำสั่งเดียว), navigation, fusion, check_fusion, mapping
tools/                                  สคริปต์รันทดลอง (run_fusion.sh, check_fusion.sh, check_robot.py)
                                        และวิเคราะห์ (analyze_fusion.py, report_stats.py, per_run.py)
env.sh, config_dds/                     ตั้งค่า ROS/FastDDS ฝั่งคอม (ตั้ง ROBOT_IP ก่อน)
COMMANDS.md                             คำสั่งทั้งหมดแบบละเอียด
```

### งานก่อนหน้า (Assignment 10: DWB vs MPPI)
[`docs/ASSIGNMENT10.md`](docs/ASSIGNMENT10.md), โจทย์ `assignment/`, รายงาน `report/FRA503(AMR)_ Assignment 10_68401.pdf`

## สถานะและข้อจำกัด
- ข้อมูลในรายงาน (8 ธ.ค.) เก็บด้วยกล้องตำแหน่งเดิม ค่าใน `config/fusion.yaml` ตอนนี้เป็นของ**กล้องตำแหน่งใหม่**:
  ตรวจแล้วว่าถูกที่กลางภาพ (ขวดที่ 1.20 m วัดได้ 1.20–1.26 m, มุม 0°) แต่ขอบภาพยังคลาด
  (roll ~7° ชดเชยใน config แล้ว, focal length ยังไม่ได้ calibrate; รายงานหัวข้อ 4.7) — งานต่อจากนี้อยู่ที่ branch `calib-wip`
- ขวดใสหน้าผนังสีขาว YOLO แทบมองไม่เห็น (fusion ช่วยได้เฉพาะเมื่อ YOLO เห็น)
- เวอร์ชันที่ส่งงาน: tag [`v2.22-submit`](https://github.com/babyshark42/Perception_Final/tree/v2.22-submit)
