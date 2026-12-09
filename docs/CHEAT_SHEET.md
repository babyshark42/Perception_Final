# Cheat Sheet: Camera-LiDAR Fusion Navigation (FRA503 Final)

อ่านจากบนลงล่าง: สรุป 1 นาที → หลักการ → แต่ละส่วนของระบบ → คณิตศาสตร์ → ผล → คำถามที่น่าจะโดนถาม
ตัวเลขทุกตัวมาจากโค้ด/config/ผลทดลองจริงใน repo นี้

---

## 0. สรุป 1 นาที (พูดเปิดได้เลย)

> LiDAR 2D ของ TurtleBot3 วัดระยะแม่นแต่ **ไม่รู้ว่าเป็นอะไร** และ **ยิงทะลุของใส** (ขวดน้ำ) ส่วนกล้อง **รู้ว่าเป็นอะไร/อยู่ทิศไหน** แต่ **ไม่รู้ระยะ**
> package `perception_final` ใช้ **YOLOv8n** หาวัตถุในภาพ แล้วหาระยะด้วย **จุด LiDAR ที่ตกในกรอบ** (ถ้ามี) หรือ **จุดที่วัตถุแตะพื้นในภาพ (ground-plane)** (ถ้า LiDAR ไม่เห็น)
> จากนั้นแปลงเป็น **LaserScan เสมือน `/fusion/scan`** ป้อนเข้า **costmap layer แยก (`fusion_layer`)** ของ Nav2 — Nav2 จึงหลบวัตถุที่ LiDAR มองไม่เห็นได้ โดยไม่ต้องแก้ Nav2 และเว้นระยะจาก **คน** มากกว่าสิ่งของ (+0.25 m)
> ผลจริง 5 รอบ/กรณี: fusion **สำเร็จ 15/15** (LiDAR 14/15) แต่ **ช้ากว่า 13–23 s อย่างมีนัยสำคัญ** เพราะ phantom obstacle จาก calibration กล้องและ YOLO บน CPU ช้า (2.4 Hz → ย้ายไป GPU ได้ 23.5 Hz)
> สรุป: fusion **เพิ่มความสามารถ** (เห็นของใส, รู้ชนิด) แต่ **ขึ้นกับ calibration, กำลังประมวลผล และความแม่นของ detector**

---

## 1. โจทย์และสิ่งที่ส่ง

| โจทย์ | ทำอะไร / อยู่ที่ไหน |
|---|---|
| package ที่ fuse camera + LiDAR แล้วใช้ navigate | `ws/src/perception_final` → `fusion_node` → `/fusion/scan` → `fusion_layer` ใน Nav2 |
| อธิบายโค้ด | รายงานหัวข้อ 2 + ภาคผนวก ก (`docs/CODE_EXPLAINED.md`) |
| เปรียบเทียบข้อดีข้อด้อย LiDAR vs fusion | ทดลองจริง 3 กรณี × 2 โหมด × 5 รอบ + สถิติ Mann-Whitney (รายงานหัวข้อ 4–5) |

---

## 2. ฮาร์ดแวร์และข้อมูลเข้า

| อุปกรณ์ | รายละเอียดที่ควรจำ |
|---|---|
| TurtleBot3 Burger | Raspberry Pi 4 + OpenCR (มอเตอร์, IMU), กว้าง 138 × 178 mm → `robot_radius` 0.105 m |
| LiDAR LDS-01 | 2D 360°, **5 Hz**, ระนาบสแกนสูง **~17 cm** (`lidar_z` 0.172), อยู่หลังจุดกลางหุ่น 3.2 cm, ติดเอียง **1.8°** (แก้ด้วย `scan_fix_node`) |
| กล้อง USB (v4l2_camera) | 320×240 **JPEG** 30 fps ผ่าน WiFi, ติดตะแคง → หมุน 90° บน PC เป็น 240×320, มุมมองแนวนอน **~48.5°** |
| PC | Ubuntu 22.04, ROS 2 Humble, Nav2, GPU GTX 960M (รัน YOLO) |
| เครือข่าย | WiFi, FastDDS **unicast** ไปที่ `ROBOT_IP`, `ROS_DOMAIN_ID=30` |

**ทำไมส่ง JPEG ไม่ส่งภาพดิบ:** ภาพดิบ 640×480 ≈ 0.9 MB/เฟรม × 30 fps = WiFi เต็ม → `/scan` `/odom` ช้าไปด้วย; JPEG เล็กกว่า 10–20 เท่า

---

## 3. ROS 2 พื้นฐานที่ใช้ในงาน (ถูกถามบ่อย)

- **node** = โปรแกรม 1 ตัว; **topic** = ช่องส่งข้อมูลแบบ publish/subscribe (หลายต่อหลาย, ไม่รอคำตอบ)
- **service** = ถาม-ตอบครั้งเดียว (เช่น `/motor_power`, `/controller_server/get_parameters`)
- **action** = งานยาวที่มี feedback และยกเลิกได้ (เช่น `navigate_to_pose` ที่ experiment_runner ส่งให้ Nav2)
- **QoS sensor data** = best-effort, เก็บค่าล่าสุด → ไม่ค้างถ้าข้อมูลหาย (ใช้กับ scan, ภาพ)
- **TF tree:** `map → odom` (AMCL) `→ base_footprint → base_link → base_scan` (LiDAR) และ `base_link → camera_link → camera_optical_frame` (static TF จาก `fusion.yaml`)
- **Lifecycle node** (Nav2): configure → activate; `lifecycle_manager` คุมลำดับ
- **DDS discovery:** ปกติใช้ multicast — router ในแล็บทำ multicast ขา PC→หุ่นหาย (หุ่นไม่ได้ `/cmd_vel`) จึงใช้ **unicast** (initial peers = IP หุ่น) ใน `env.sh`

**จำนวน node:** **30** (หุ่น 4, เขียนเอง 9, Nav2 15 นับจากไฟล์ launch, static TF 2) — ไม่ต้องจำจำนวน topic; อธิบายจาก diagram แทน

---

## 4. ภาพรวมเส้นทางข้อมูล (วาดบนกระดานได้)

```
หุ่น:  LDS-01 ─/scan─► scan_fix_node ─/scan_fixed─┬─► fusion_node ─/fusion/scan─► Nav2 fusion_layer
       กล้อง ─/image_raw/compressed─► image_rotate ─/camera/image_raw─► yolo_tracker ─/detections─┘
       turtlebot3_node ─/odom,/tf─► robot_relay ─/odom_pc,/tf_pc─► AMCL, Nav2, ekf_node
                                                                     │
Nav2: AMCL + NavFn (global) + MPPI (local) ─/cmd_vel_nav─► velocity_smoother ─/cmd_vel_auto─►
      drive_controller (PID, ใช้ /ekf/odom) ─/cmd_vel─► หุ่น
```

### node ที่เขียนเอง (ไฟล์ละ 1 node)

| node | เข้า → ออก | หน้าที่/เหตุผล |
|---|---|---|
| `image_rotate_node` | `/image_raw/compressed`, `/camera_info` → `/camera/image_raw`, `/camera/camera_info` | decode JPEG + หมุน 90°; ปรับ K ให้ตรงภาพที่หมุน (สลับ fx↔fy, cx↔cy) |
| `yolo_tracker_node` | ภาพ → `/detections` (`vision_msgs/Detection2DArray`) | YOLOv8n + ByteTrack (track id ข้ามเฟรม), `conf` 0.35, `imgsz` 640, GPU |
| `fusion_node` ★ | `/detections` + `/scan_fixed` + `camera_info` → `/fusion/scan`, `/fusion/objects` (JSON), `/fusion/markers` | หัวใจของงาน (หัวข้อ 5) |
| `fusion_view_node` | ภาพ + scan + detections + objects → `/fusion/debug_image` | วาดเส้นระยะพื้น 0.5–2 m, จุด LiDAR, กรอบ YOLO → ใช้ตรวจ calibration ด้วยตา (5 fps) |
| `scan_fix_node` | `/scan` → `/scan_fixed` | เลื่อน `angle_min/max` +1.8° (LiDAR ติดเอียง) |
| `robot_relay` | `/odom`, `/tf`, `/tf_static` → `/odom_pc`, `/tf_pc`, `/tf_static_pc` | แก้ **DDS fan-out** (หัวข้อ 7) |
| `ekf_node` | `/odom_pc` + `/imu` → `/ekf/odom` | รวมล้อ + gyro (หัวข้อ 7) |
| `drive_controller` | `/cmd_vel_auto` (+`/cmd_vel_manual`) + `/ekf/odom` → `/cmd_vel` | PID RATE mode ให้หุ่นหมุนตามคำสั่งจริง (หัวข้อ 8) |
| `experiment_runner` | ส่ง goal (action), `/initialpose`, `/experiment/cue` | จับเวลา, สัญญาณ GO, บันทึก `summary.csv` |

### launch files
`demo.launch.py` (สาธิต 1 คำสั่ง, `fusion:=false` = LiDAR อย่างเดียว) · `navigation.launch.py` · `fusion.launch.py` · `check_fusion.launch.py` (ตรวจกล้อง หุ่นไม่วิ่ง) · `mapping.launch.py`

---

## 5. Fusion ละเอียด (ส่วนที่ต้องอธิบายได้ลึกที่สุด)

### 5.1 Frame และค่าติดตั้งกล้อง (extrinsic)
- `base_link`: x หน้า, y ซ้าย, z ขึ้น (z = 0 ที่พื้น)
- `camera_optical_frame`: **z หน้า, x ขวา, y ลง** (มาตรฐาน ROS ของกล้อง)
- ค่าใน `config/fusion.yaml` (ตำแหน่งกล้องใหม่): `cam_x` 0.068, `cam_y` +0.04, `cam_z` **0.12 m**, `cam_roll` −0.125 rad (~7°), `cam_pitch` +0.036 (~2° ก้ม), `cam_yaw` −0.026 (~−1.5°)
- `camera_to_base()` สร้าง **R** (หมุน) และ **t** (เลื่อน) ของกล้องเทียบ base_link จาก 6 ค่านี้

### 5.2 Intrinsic (K) และ pinhole model
- K = (fx, fy, cx, cy); ภาพหมุนแล้ว 240×320: **f ≈ 266 px**, cx ≈ 119, cy ≈ 160
- f มาจากมุมมอง: `f = (w/2) / tan(hfov/2) = 120 / tan(24.25°) ≈ 266 px` — **ค่า hfov เป็นค่าเดา ยังไม่ได้ intrinsic calibration**
- **Projection (3D → pixel):** จุดใน frame กล้อง (x, y, z): `u = fx·x/z + cx`, `v = fy·y/z + cy` (ต้อง z > 0 = อยู่หน้ากล้อง)

### 5.3 ขั้นตอนต่อ 1 detection (`_on_dets`, ทำทุกครั้งที่มี `/detections`)
1. **กรอง:** class อยู่ใน `[bottle, person, cup, chair, backpack, suitcase]` และ score ≥ 0.35
2. **จุดแตะพื้นจากกล้อง (ground-plane):** ยิงรังสีผ่านพิกเซล **กึ่งกลางขอบล่างของกรอบ** ไปตัดพื้น → ได้ระยะ `gp_d` (เชื่อถึง 2 m)
3. **จุด LiDAR ในกรอบ:** แปลงทุกจุดของ `/scan_fixed` เข้า frame กล้อง แล้ว project; เก็บจุดที่ตกในกรอบ (ขยายกรอบ 4 px)
4. **ตัดพื้นหลัง (background rejection):** ทิ้งจุดที่ไกลกว่า `gp_d + max(0.30 m, 0.30·gp_d)` — เพราะ LiDAR ทะลุขวดใสไปโดน **ผนังข้างหลัง** (ใน sim: ขวดที่ 1.0 m ถูกรายงานเป็น 3.04 m = ผนัง)
5. **เลือกแหล่งระยะ:**
   - เหลือจุด LiDAR **≥ 3** → ผิวหน้า = percentile 20 ของระยะ, เอาจุดในช่วง +10 cm แล้ว median (x, y) → `source = lidar` (แม่นระดับ cm)
   - ไม่พอ (ขวดใส, ของเตี้ยกว่า 17 cm) → ใช้จุดแตะพื้นข้อ 2 → `source = camera`
6. **รัศมีตาม class:** ขวด 0.04, ค่าเริ่มต้น 0.06, **คน 0.20 + 0.25 (social margin) = 0.45 m**
7. **เลื่อนจากผิวหน้าไปจุดศูนย์กลาง** (ออกห่างหุ่นอีก r) แล้วเก็บใน `self.objects` พร้อมเวลา (key = track id)

### 5.4 สมการ ground-plane (เขียนบนกระดานได้)
```
d_cam = [(u − cx)/fx , (v − cy)/fy , 1]     ทิศรังสีใน frame กล้อง
d     = R · d_cam                           หมุนเข้า base_link
p     = c + s·d ,   s = −c_z / d_z          จุดตัดพื้น z = 0  (c = ตำแหน่งกล้อง, c_z = 0.12)
ถ้า d_z ≥ 0 → รังสีไม่ลงพื้น → ไม่มีคำตอบ
```
**ความไว (สำคัญ จะโดนถามว่าทำไมระยะจากกล้องคลาด):** มุมกดลงหาวัตถุ θ = atan(h/d) → `Δd ≈ d²/h · Δθ`
- กล้องสูง h = 0.12 m, วัตถุ 1 m: มุมผิด **1° → ระยะคลาด 13–17 cm**; ขอบล่างกรอบคลาด **10 px (≈2.2°) → 30–40 cm**
- กล้องยิ่งต่ำ/วัตถุยิ่งไกล ยิ่งคลาด (โตตาม d²) → จึงเชื่อแค่ ≤ 2 m และใช้ LiDAR เมื่อมี

### 5.5 Virtual LaserScan (`_publish`, 10 Hz)
- ลบวัตถุที่ไม่เห็นนานกว่า **0.4 s** (`hold_time`) — กันกระพริบเมื่อ YOLO หลุดบางเฟรม
- มุมของ scan = มุมมองกล้อง: `±(atan((w/2)/fx) + 3°)`, ทีละ 0.5°
- แต่ละวัตถุ (x, y, r): ระยะ `near = d − r`, บังมุม `b ± asin(r/d)` (b = atan2(y, x)), เอาค่าน้อยสุดถ้าซ้อน
- มุมอื่นในมุมมองกล้อง = **+inf** → Nav2 ใช้ **clear** ช่องที่เคย mark ไว้ (เมื่อวัตถุหายไป)

### 5.6 ทำไม `fusion_layer` ต้องแยกจาก `obstacle_layer`
- ถ้าใส่ `/fusion/scan` ใน layer เดียวกับ LiDAR: รังสี LiDAR ที่ **ทะลุขวดใส** จะ **raytrace clear** ช่องที่ fusion เพิ่ง mark → ขวดหายจาก costmap ทันที
- แยกเป็น `fusion_layer` (ObstacleLayer อีกตัว) อ่าน `/fusion/scan` อย่างเดียว:
  `inf_is_valid: true` (ให้ +inf clear ได้), **`raytrace_min_range: 0.6`** (ไม่ลบวัตถุใกล้กว่า 0.6 m ที่หลุดมุมกล้องไปแล้วตอนหุ่นเข้าใกล้), `obstacle_max_range` 2.5
- ใช้ทั้ง global (planner วางทางอ้อม) และ local costmap (MPPI หลบ)

### 5.7 `fusion_view_node` / calibration ด้วยตา
- เส้นเขียว 0.5/1.0/1.5/2.0 m บนพื้น: ไม่ทับเทปจริง → `cam_pitch` / `cam_z` ผิด
- จุด LiDAR ต้องพาดผ่านวัตถุที่ความสูง ~17 cm: เลื่อนซ้าย/ขวา → `cam_yaw` / `cam_y` ผิด
- ขอบผนังในภาพเอียง → `cam_roll`

---

![Ground-plane](../report/figures/principle_ground_plane.png)

![Fusion](../report/figures/principle_fusion.png)

## 6. Nav2 (ส่วนที่ใช้ แต่ไม่ได้เขียนเอง — ต้องอธิบายหลักการได้)

| ส่วน | หลักการ | ค่าที่ใช้ |
|---|---|---|
| **AMCL** | particle filter: สุ่มตำแหน่งเดา (particle) → ขยับตาม odom + noise → ให้น้ำหนักตามความเข้ากันของ LiDAR กับแผนที่ (likelihood field) → resample | 500–2000 particles, alpha1–5 = 0.2 |
| **Global planner (NavFn)** | **Dijkstra** บน global costmap (`use_astar: false`) + SimpleSmoother | tolerance 0.5 m |
| **MPPI controller** | ดูข้อ 6.1 | 20 Hz, `vx_max` 0.15 m/s, `wz_max` 1.0 rad/s |
| **Costmap** | ตารางราคา: static (แผนที่) + obstacle (LiDAR) + **fusion_layer** + inflation | ละเอียด 2.5 cm (`fine_costmap.yaml`), local 3×3 m อัปเดต 10 Hz |
| **Inflation** | ราคาลดแบบ exponential ตามระยะจากสิ่งกีดขวาง: `cost ≈ 252·exp(−k·(dist − r_robot))` | `inflation_radius` 0.20, k (`cost_scaling_factor`) 10 |
| **BT navigator** | Behavior Tree: ComputePathToPose → FollowPath → ถ้าติดทำ recovery | — |
| **Recovery (behavior_server)** | Spin, BackUp, Wait, ล้าง costmap | นับเป็น `recoveries` |
| **Goal checker** | ถึงจุดหมายเมื่อ | xy 0.15 m, yaw 0.5 rad (~29°) |

### 6.1 MPPI (Model Predictive Path Integral) — ต้องอธิบายเป็นขั้น
1. เริ่มจากลำดับคำสั่ง (v, ω) ที่ดีที่สุดของรอบก่อน
2. เติม noise สุ่ม → **2000 ลำดับ** (`batch_size`) ยาว **56 step × 0.05 s = 2.8 s**
3. จำลองการเคลื่อนที่แต่ละลำดับด้วยโมเดล DiffDrive → 2000 trajectory
4. **critics** ให้ cost: Constraint, **Obstacles** (ใช้ costmap → fusion มีผลตรงนี้), Goal, GoalAngle, PathAlign, PathFollow, PathAngle, PreferForward
5. น้ำหนัก `w = exp(−(cost − cost_min)/λ)`, **λ (temperature) = 0.3** → ค่าเฉลี่ยถ่วงน้ำหนัก = คำสั่งใหม่
6. ส่งคำสั่งแรกออกไป แล้วเลื่อนลำดับไป 1 step (receding horizon) ทำซ้ำ 20 ครั้ง/วินาที
- `mppi_narrow.yaml` (ทางแคบ 77 cm): `collision_margin_distance` 0.10→0.03, `repulsion_weight` 1.5→0.5, `critical_weight` 20→10 (ไม่ให้กลัวผนังจนไม่ยอมผ่าน)
- **ต่างจาก DWB:** DWB สุ่ม (v, ω) **คงที่** ทั้ง trajectory แล้วเลือกตัวดีสุดตัวเดียว; MPPI ให้ (v, ω) **เปลี่ยนได้ทุก step** แล้วเฉลี่ยถ่วงน้ำหนัก → ทางโค้ง/หลบลื่นกว่า

---

![AMCL](../report/figures/principle_amcl.png)

## 7. Localization และเครือข่าย

- **`scan_fix_node`:** LiDAR ติดหมุนไปทางซ้าย 1.8° (วัดใน Week 8) → เลื่อนมุมทุก scan +1.8° → แผนที่/AMCL/fusion ไม่เบี้ยว
- **DDS fan-out → `robot_relay`:** ใน ROS 2 แต่ละ subscriber ข้ามเครื่องได้ **สำเนาแยก** — PC มี ~12 node ฟัง `/tf` → Pi ส่ง 12 ครั้ง → Pi ทำงานหนัก/ไฟตก, `/odom` ช้า 1–2 s
  แก้: relay รับจากหุ่น **ครั้งเดียว** แล้วแจกในเครื่องเป็น `/odom_pc`, `/tf_pc`, `/tf_static_pc` (`relay:=true` remap ทุก node)
- **`ekf_node` (Extended Kalman Filter):** state `[x, y, θ, v, ω]`, โมเดล unicycle (`x += v·cosθ·dt`, `y += v·sinθ·dt`, `θ += ω·dt`)
  วัด: ความเร็วล้อ v (σ 0.02), ω จากล้อ (σ 0.10 — ล้อลื่นตอนเลี้ยว), **ω จาก gyro (σ 0.02 — เชื่อกว่า)** → ได้อัตราหมุนที่ดีกว่า encoder อย่างเดียว
- **เวลา:** Pi ไม่มี RTC + router ไม่มีเน็ต → เวลา Pi ผิดเป็นชั่วโมง/วัน → TF "extrapolation" → ต้องตั้งเวลาจากคอม (`sudo date -s @…`)

![EKF](../report/figures/principle_ekf.png)

## 8. Control: `drive_controller` (PID)
- ปัญหา: หุ่นเลี้ยวเองประมาณ 1–2°/m (ล้อไม่เท่ากัน)
- **RATE mode:** `ω_out = ω_ref + PID(ω_ref − ω_measured)` (ω_measured จาก EKF) gains `[kp, ki, kd] = [0.5, 1.0, 0]`, แก้ได้ไม่เกิน ±0.3 rad/s, EKF ขาดเกิน 0.3 s → ส่งผ่านไม่แก้ (PASS)
- **Nav2 ยังเป็นคนตัดสินเส้นทาง** PID แค่ทำให้หุ่นหมุนได้ตามที่สั่งจริง

---

![PID](../report/figures/principle_pid.png)

## 9. การทดลอง

- สนามรูปตัว L ทางกว้าง **~77 cm**: ขาแรก ~2.65 m → เลี้ยวขวา → ขาที่สอง ~2.3 m (รวม ~4.85 m), MPPI + costmap 2.5 cm + relay + PID **เหมือนกันทุกโหมด** ต่างแค่มี/ไม่มี fusion
- กรณี: (1) **ขวดใส** ห่างจุดเริ่ม 1.20 m (ห่างผนังขวา ~30 cm) (2) **คนเดินตัด ขวา→ซ้าย** (3) **คนเดินตัด ซ้าย→ขวา** — คนเริ่มเดินเมื่อหุ่นถึง 1.3 m ในขาที่สอง (นับจากหัวมุม) (สคริปต์ขึ้น **GO** + เสียง)
- 5 รอบ/กรณี/โหมด; ตัวชี้วัด: สถานะ, `t_total`, `min_front` / `min_all` (ระยะ LiDAR ใกล้สุด), จำนวนหยุด, `recoveries`, การชน (ผู้ทดลองดู)
- กัน "สำเร็จปลอม": Nav2 Humble ถ้า TF เก่า goal กลายเป็น (0,0) → SUCCEEDED ทันที → runner รอ TF สดก่อนส่ง goal + ติดป้าย `FAKE_SUCCESS` ถ้า < 5 s

## 10. ผลที่ต้องจำ

| กรณี | LiDAR (สำเร็จ, median เวลา) | Fusion (สำเร็จ, median เวลา) | p เวลา |
|---|---|---|---|
| ขวดใส | 4/5, 35.5 s | 5/5, 50.9 s | **0.016** |
| คน ขวา→ซ้าย | 5/5, 39.2 s | 5/5, 52.4 s | **0.008** |
| คน ซ้าย→ขวา | 5/5, 38.4 s (มีรอบ 102 s) | 5/5, 41.6 s | 0.151 |

- **min_front คน ซ้าย→ขวา:** fusion 0.169 vs LiDAR 0.224 m, **p = 0.008** → fusion เข้าใกล้คน *มากกว่า* (ผิดคาด) เพราะ YOLO บน CPU 2.4 Hz → 3 ใน 5 รอบ fusion **ไม่ได้ detection ของคนเลย** (คนผ่านมุมกล้อง 48° ใน < 1 s)
- recovery: fusion มากกว่าแต่ไม่มีนัยสำคัญ
- รอบปรับปรุง (GPU + calibrate) 1 รอบ: 83 s — ค้างที่จุดเริ่ม ~80 s เพราะ phantom "bottle" ที่ขอบขวาของภาพ (~240 detection) → หลังย้ายกล้องไม่พบอีก
- **sim (Gazebo):** LiDAR อย่างเดียวทับตำแหน่งขวด (−13 cm = ชน), fusion อ้อมห่าง +8.7 cm → หลักการใช้ได้เมื่อ calibration ถูก
- **การชน:** ผู้ทดลองยืนยันไม่ชนในชุดขวดใส + คน ขวา→ซ้าย (ชุดอื่นไม่ได้บันทึก)

### 10.1 สถิติ (Mann-Whitney U) — อธิบายให้ได้
- ทำไม: n = 5/กลุ่ม น้อย ไม่ควรสมมติ normal → ใช้ **อันดับ (rank)** ไม่ใช้ค่าจริง, ทน outlier (รอบ 102 s)
- วิธี: รวมสองกลุ่มเรียงอันดับ → `U = R₁ − n₁(n₁+1)/2` (R₁ = ผลรวมอันดับกลุ่ม 1) → p two-sided, α = 0.05
- **exact p** ใช้ได้เมื่อไม่มีค่าซ้ำ (เวลา, min_front); **recovery มีค่าซ้ำเยอะ (0 หลายรอบ)** → normal approximation + tie correction: p 0.264 / 0.202 / 0.104 (ไม่มีนัยสำคัญทั้งหมด)
- **p ต่ำสุดที่เป็นไปได้:** n 5 กับ 5 = 2/C(10,5) = **0.008**; n 4 กับ 5 = 2/C(9,4) = **0.016**
  → p = 0.008 (คน ขวา→ซ้าย) และ 0.016 (ขวด) แปลว่า **ทุกรอบของ fusion ช้ากว่าทุกรอบของ LiDAR** (แยกกันสมบูรณ์)
- ข้อจำกัด: n น้อย, ทดสอบ 9 คู่ (อาจมีผลบวกลวง), "ไม่พบความต่าง" ≠ "เหมือนกัน"

---

## 11. ข้อดีข้อด้อย (ตอบแบบมีหลักฐาน)

| | LiDAR อย่างเดียว | Camera-LiDAR fusion |
|---|---|---|
| ของใส/เตี้ย | ❌ ทะลุ/ไม่เห็น (หลักฐาน: Assignment 10 DWB **ชนขวดใสรอบ 9**; sim ทับขวด −13 cm) | ✅ เห็นจากกล้อง — **แต่** ต้องมี contrast (ขวดใสหน้าผนังขาว YOLO ไม่เห็นเลย แม้ conf 0.05) |
| รู้ชนิด | ❌ | ✅ เว้นระยะคนมากกว่า (+0.25 m) |
| ระยะ | ✅ แม่นระดับ cm | ⚠️ จากกล้องไวต่อ calibration มาก (Δd ≈ d²/h·Δθ) |
| ความน่าเชื่อถือ | ✅ ไม่มี phantom obstacle | ❌ false positive → ค้าง/หมุน (ช้ากว่า 13–23 s) |
| มุมมอง | ✅ 360° | ⚠️ ~48° ด้านหน้า |
| ทรัพยากร | ✅ เบา | ❌ ภาพ 30 fps ผ่าน WiFi (ping ถึง 345 ms), ต้อง GPU |
| ติดตั้ง | ✅ ใช้ได้เลย | ❌ calibrate 6 ค่า extrinsic + intrinsic |

**ประโยคสรุป:** fusion จำเป็นเมื่อมีวัตถุที่ LiDAR มองไม่เห็นในเส้นทาง แต่ในสนามนี้ (ส่วนใหญ่ LiDAR เห็น) LiDAR อย่างเดียวเร็วและสม่ำเสมอกว่า

---

## 12. ปัญหาที่เจอและวิธีแก้ (เล่าเป็น story ได้)

| ปัญหา | สาเหตุ | แก้ |
|---|---|---|
| delay ทุก topic เป็นชั่วโมง | Pi ไม่มี RTC | ตั้งเวลาผ่าน ssh, `check_robot.py` ตรวจ |
| Pi ไฟตก (throttled 600 MHz) | ไฟจาก OpenCR + โหลดสูง | relay, ปิดกล้องตอนไม่ใช้ |
| `/odom` ช้า 2.3 s, Nav2 ไม่พร้อม | DDS fan-out | `robot_relay` |
| SUCCEEDED ทันทีโดยไม่ขยับ | TF เก่า → goal (0,0) (บั๊ก Nav2 Humble) | `transform_tolerance` 2.0, รอ TF สด, `FAKE_SUCCESS` |
| หุ่นไม่วิ่ง | torque OFF / multicast PC→หุ่นหาย | `/motor_power`, FastDDS unicast |
| fusion ไม่เห็นคน | YOLO CPU 2.4 Hz | GPU 23.5 Hz, ลดภาพ debug เหลือ 5 fps |
| ระยะจากกล้องได้ครึ่งเดียว (1.20 → 0.61 m) | ค่ากล้องเดา (สูง 0.20, ไม่ก้ม) | วัดจริง 0.12 m + หามุมจากภาพ |
| phantom "bottle" ที่ขอบขวาของภาพ | กล้องตำแหน่งเดิม/YOLO ผิด | ย้ายกล้อง → ไม่พบอีก |
| ภาพเอียง 7° | ขายึดกล้องเอียง | `cam_roll` −0.125 (จากความลาดขอบผนัง) |
| ระยะคลาดที่ขอบภาพ (1.78 vs ~1.05 m) | กรอบ YOLO ไม่ถึงก้นขวดใส + f เดา | ⏳ intrinsic calibration (ArUco/checkerboard) |

## 13. Calibration (เล่าลำดับได้)
1. **ค่าเดา:** สูง 0.20 m ตรงกลาง ไม่ก้ม → ขวดจริง 1.20 m วัดได้ 0.61 m, มุมคลาด −12..−19°
2. **วัดด้วยไม้บรรทัด:** x 0.068 (หน้า LiDAR 10 cm), y +0.04, **z 0.12** + หามุมโดยเทียบจุด LiDAR บนผนังกับภาพ → pitch −8° (เงย), yaw +8° → มุมขวดเหลือ −1.5..−2.7°
3. **ย้ายกล้องให้ตรง:** ขวดที่ 1.20 m กลางทางวัดได้ **1.20–1.26 m มุม 0.0°**; roll 7° หาจากขอบแนวตั้ง (Hough, median 7.3°) และความลาดขอบผนังปลายทาง
4. **ยังเหลือ:** intrinsic (focal length) ยังเดาจาก hfov; ขอบภาพยังคลาด

---

## 14. คำถามที่น่าจะโดนถาม + คำตอบสั้น

1. **fusion ของคุณเป็นแบบไหน (early/late)?** — **late / object-level fusion**: แต่ละเซนเซอร์ประมวลผลก่อน (YOLO ได้กรอบ, LiDAR ได้จุด) แล้วรวมกันที่ระดับวัตถุ จากนั้นส่งออกเป็น LaserScan
2. **ทำไมไม่ใช้ depth camera?** — อุปกรณ์มีแค่กล้อง RGB ตัวเดียว; จึงใช้ LiDAR + geometry ของพื้นหาระยะแทน
3. **ถ้า LiDAR เห็นวัตถุอยู่แล้ว fusion ช่วยอะไร?** — รู้ชนิด → ปรับรัศมี (คน +0.25 m) และยืนยันวัตถุ; ระยะยังใช้ของ LiDAR (แม่นกว่า)
4. **ขวดใส LiDAR ไม่เห็น แล้วหาระยะยังไง?** — ground-plane: รังสีผ่านขอบล่างกรอบไปตัดพื้น z = 0 (สมการหัวข้อ 5.4)
5. **ทำไมจุด LiDAR ในกรอบของขวดใสถึงต้องตัดทิ้ง?** — เป็นผนังข้างหลังที่ LiDAR มองทะลุ; ตัดด้วย `gp_d + max(0.3, 0.3·gp_d)`
6. **ทำไมส่งเป็น LaserScan ไม่เขียน costmap plugin เอง?** — Nav2 อ่าน LaserScan ได้อยู่แล้ว (ObstacleLayer) → ไม่ต้องแก้/คอมไพล์ Nav2, ได้ raytrace clearing ฟรี
7. **ทำไมต้อง layer แยก?** — กัน LiDAR ที่ทะลุขวด clear ช่องของ fusion (หัวข้อ 5.6)
8. **+inf ใน virtual scan มีไว้ทำไม?** — บอกว่า "มุมนี้ว่าง" → Nav2 ลบวัตถุเก่าที่ไม่อยู่แล้ว
9. **`raytrace_min_range` 0.6 ทำไม?** — วัตถุใกล้มากหลุดมุมกล้องด้านล่าง → ถ้า clear จะลืมวัตถุตอนกำลังผ่าน
10. **hold_time 0.4 s ทำไม?** — YOLO หลุดบางเฟรม → กันวัตถุกระพริบหายจาก costmap
11. **ทำไม fusion ช้ากว่า?** — phantom obstacle (false positive + ระยะคลาด) → หุ่นค้าง/หมุนหลบตอนเริ่ม 15–40 s (เห็นในกราฟระยะ-เวลา) + YOLO ช้า
12. **ทำไม fusion เข้าใกล้คนมากกว่าในกรณีซ้าย→ขวา?** — YOLO 2.4 Hz บน CPU → 3/5 รอบไม่เห็นคนเลย → เท่ากับ LiDAR + ภาระเพิ่ม
13. **calibrate ยังไง?** — วัด x,y,z ด้วยไม้บรรทัด, หา pitch/yaw จากวัตถุที่รู้ตำแหน่ง/จุด LiDAR บนผนัง, roll จากความเอียงของขอบในภาพ; ดูผลใน `fusion_view_node`
14. **ระยะจากกล้องคลาดเท่าไร ทำไม?** — Δd ≈ d²/h·Δθ: h 0.12 m ที่ 1 m มุมผิด 1° → 13–17 cm; 10 px → 30–40 cm
15. **MPPI ทำงานยังไง ต่างจาก DWB?** — หัวข้อ 6.1
16. **AMCL ทำงานยังไง?** — particle filter + likelihood field
17. **Mann-Whitney คืออะไร ทำไมใช้?** — หัวข้อ 10.1
18. **p = 0.016 กับ 0.008 หมายถึงอะไร?** — ต่ำสุดเท่าที่ n นี้จะได้ = fusion ช้ากว่าทุกรอบ
19. **relay แก้อะไร?** — DDS fan-out ข้ามเครื่อง (หัวข้อ 7)
20. **ทำไมใช้ PID ทั้งที่มี Nav2?** — หุ่นเลี้ยวเอง 1–2°/m; PID ทำให้อัตราหมุนจริงตรงคำสั่ง, Nav2 ยังวางทาง
21. **ByteTrack มีไว้ทำไม?** — ให้ id เดิมข้ามเฟรม → `self.objects` อัปเดตวัตถุเดิม ไม่สร้างซ้ำ
22. **ถ้าทำต่อจะปรับอะไร?** — intrinsic calibration (ArUco/checkerboard), วัดตำแหน่งวัตถุหลายจุดทั่วภาพ, กรอง detection ด้วยหลายเฟรม (ต้องเห็นติดกัน N เฟรม), ใช้ GPU/ภาพบน PC ใกล้หุ่น, รอบปรับปรุงให้ครบ 5 รอบ
23. **ข้อจำกัดของการทดลอง?** — n = 5, ตำแหน่งวัตถุเป็นค่าประมาณ, การชนตัดสินด้วยตา (บางชุดไม่ได้บันทึก), ข้อมูลหลักเก็บด้วยค่ากล้องเดา
24. **มีกี่ node?** — 30 node: หุ่น 4, เขียนเอง 9, Nav2 15, TF 2 (หัวข้อ 3); topic ชี้ใน diagram
25. **สาธิตยังไง?** — `ros2 launch perception_final demo.launch.py` (หรือ `fusion:=false`) แล้ว "2D Goal Pose" ใน RViz

---

## 15. ตัวเลขที่ควรจำ (ท่องก่อนเข้าห้อง)

| ค่า | ตัวเลข |
|---|---|
| LiDAR | 5 Hz, สูง 17 cm, แก้มุม 1.8° |
| กล้อง | 320×240 JPEG 30 fps, หมุน 90°, hfov ~48.5°, f ≈ 266 px, สูง 0.12 m |
| YOLO | v8n, conf 0.35, imgsz 640, CPU 2.4 Hz → GPU 23.5 Hz |
| fusion | ≥ 3 จุด LiDAR, percentile 20, background 0.30 m / 30%, ground ≤ 2 m, hold 0.4 s, publish 10 Hz |
| รัศมี | ขวด 0.04, คน 0.20 + 0.25 = 0.45 m |
| fusion_layer | inf_is_valid, raytrace_min 0.6 m |
| Nav2 | MPPI 2000 × 56 × 0.05 s (2.8 s), λ 0.3, 20 Hz, vx 0.15 m/s, ω 1.0 rad/s; costmap 2.5 cm; inflation 0.20 m; robot r 0.105 m; goal 0.15 m / 0.5 rad |
| AMCL | 500–2000 particles, likelihood field |
| สนาม | ทาง 77 cm, ขาแรก 2.65 m + ขาสอง 2.3 m, ขวด 1.20 m (ขาแรก), GO ที่ 1.3 m ของขาสอง, 5 รอบ/กรณี |
| ระบบ | 30 node (9 node เขียนเอง) |
| ผล | fusion ช้ากว่า 13–23 s (p 0.016, 0.008), สำเร็จ 15/15 vs 14/15 |

---

## 16. ถ้าวันสอบเป็นสนามใหม่: ทำ map ใหม่ แล้วใช้ map นั้น

ทุกคำสั่งฝั่งคอมต้องทำ `source ~/Perception_Final/env.sh` ก่อน (ตั้ง ROS, venv, DDS unicast; ต้อง `export ROBOT_IP=<IP หุ่น>` ก่อน)

**ฝั่งหุ่น** (ssh): ตั้งเวลา → `export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=burger LDS_MODEL=LDS-01` → `ros2 launch turtlebot3_bringup robot.launch.py`
(ทำ map **ไม่ต้องเปิดกล้อง**) แล้วฝั่งคอมเช็ก: `python3 ~/Perception_Final/tools/check_robot.py` → ต้องได้ ROBOT OK

**1) ทำ map** (วางหุ่นที่จุดเริ่ม: จุดนี้จะเป็น (0, 0) ของแผนที่)
```bash
# scan_fix + slam_toolbox (0.025 m/ช่อง) + RViz
ros2 launch perception_final mapping.launch.py
# อีก terminal: ขับช้า ๆ ให้ LiDAR เห็นผนังครบ
ros2 run turtlebot3_teleop teleop_keyboard
# (ไม่บังคับ) อัด bag ไว้กันพลาด
~/Perception_Final/tools/record_bag.sh mapping --no-image
# บันทึก map -> exam_field.pgm + exam_field.yaml
ros2 run nav2_map_server map_saver_cli -f ~/Perception_Final/maps/exam_field
# ถ้า map_saver ไม่สร้างไฟล์:
python3 ~/Perception_Final/tools/map_from_bag.py bags/<bag> maps/exam_field
```
ตั้งชื่อใหม่เสมอ (**อย่าทับ `l_field`** ซึ่งเป็น map ของผลทดลองในรายงาน)

**map ที่มีอยู่แล้วใน `maps/`** (ดู `maps/README.md`): `l_field` (สนาม L, ผลในรายงาน), `big_room` (ห้องใหญ่ 26 ส.ค.), `square_room_icp` (ห้องสี่เหลี่ยม Week 8, แนะนำ), `square_room_hw7` (ห้องเดิม HW7) — ถ้าสอบในห้องเหล่านี้ใช้ `map:=` ได้เลย แต่ถ้าเฟอร์นิเจอร์ถูกย้าย ให้ทำ map ใหม่

**2) ใช้ map ใหม่**
```bash
# Camera-LiDAR fusion
ros2 launch perception_final demo.launch.py map:=~/Perception_Final/maps/exam_field.yaml
# LiDAR อย่างเดียว (เทียบ)
ros2 launch perception_final demo.launch.py map:=~/Perception_Final/maps/exam_field.yaml fusion:=false
```
ใน RViz: **2D Pose Estimate** (ชี้ตำแหน่ง+ทิศหุ่น) → **2D Goal Pose** (ชี้จุดหมาย)

**3) ถ้าจะรันการทดลองอัตโนมัติบนสนามใหม่** (ไม่จำเป็นสำหรับการสาธิต)
- ขับหุ่นไปจุดเริ่ม/จุดหมายแล้วอ่านพิกัด: `ros2 run perception_final where_am_i` → แก้ `start`, `goal`, `seg_a`, `seg_b` ใน `config/experiment.yaml`
- `MAP=~/Perception_Final/maps/exam_field.yaml STEPS="1 2" ~/Perception_Final/tools/run_fusion.sh`

**ทดสอบหลบขวด LiDAR vs Fusion บน map ไหนก็ได้** (เป้าหมาย = ตรงไปข้างหน้า DIST m จากจุดที่หุ่นยืน ไม่ต้องหาพิกัด):
```bash
MAP=~/Perception_Final/maps/big_room.yaml ~/Perception_Final/tools/bottle_test.sh
# ตัวเลือก: N=3 DIST=2.5 BOTTLE_AT=1.2 BOTTLE_LAT=0 MODES="lidar fusion"
```
สคริปต์: เช็คหุ่น → เปิด Nav2 (+fusion) → ให้กด 2D Pose Estimate ครั้งแรก (จำจุดเริ่มไว้ใช้ทั้งสองโหมด) → วางขวด →
Enter ทีละรอบ (พิมพ์ `hit` ในหมายเหตุถ้าชน) → จบแล้วพิมพ์ตาราง avoided / hit / เวลา / ระยะห่างขวด (`bottle_report.py`)

**fusion ทำงานจริงไหม:** step fusion ของ `run_fusion.sh` / `bottle_test.sh` จะหยุดเองถ้า 30 s ไม่มี `/detections`
(9 ธ.ค. driver NVIDIA อัปเดตแล้วไม่รีบูต → YOLO crash → รอบ "fusion" 5 รอบเป็น LiDAR ล้วน ต้องทิ้ง)
เช็คเอง: `nvidia-smi` ต้องเห็นการ์ด, `ros2 topic hz /detections` ต้องมีค่า
**ทำคลิปจาก bag:** `python3 tools/bag_to_video.py bags/<SESSION>/<step>` → `<step>.mp4` (ภาพมีกรอบ YOLO)

## 17. รันแยกทีละ node (โชว์ทีละส่วน)

ตั้ง `C=~/Perception_Final/ws/src/perception_final/config` ก่อน ทุกคำสั่งทดสอบแล้วว่ารันแยกได้
(รันแยกแบบนี้ = **ไม่ใช้ relay**: node อ่าน `/odom`, `/tf` จากหุ่นตรง ๆ)

| ส่วน | คำสั่ง | ดูผล |
|---|---|---|
| แก้มุม LiDAR | `ros2 run perception_final scan_fix_node --ros-args --params-file $C/localization.yaml` | `ros2 topic hz /scan_fixed` (~5 Hz) |
| relay | `ros2 run perception_final robot_relay` | `ros2 topic hz /odom_pc` |
| EKF | `ros2 run perception_final ekf_node --ros-args --params-file $C/localization.yaml` | `ros2 topic echo /ekf/odom --field twist.twist` |
| PID | `ros2 run perception_final drive_controller --ros-args --params-file $C/control.yaml` | teleop เข้า `/cmd_vel_manual`, ดู `/drive_controller/debug` |
| ภาพกล้อง | `ros2 run perception_final image_rotate_node --ros-args --params-file $C/fusion.yaml` | `ros2 topic hz /camera/image_raw` (~30 Hz), RViz Image |
| YOLO | `ros2 run perception_final yolo_tracker_node --ros-args --params-file $C/fusion.yaml` | `ros2 topic echo /detections --field detections` |
| fusion ★ | `ros2 run perception_final fusion_node --ros-args --params-file $C/fusion.yaml` | `ros2 topic echo /fusion/objects`, RViz LaserScan `/fusion/scan` |
| ภาพตรวจ calibration | `ros2 launch perception_final check_fusion.launch.py` (เปิด fusion ทั้งชุด + หน้าต่างภาพ, หุ่นไม่วิ่ง) | หน้าต่าง OpenCV / `/fusion/debug_image` |
| TF กล้อง | `ros2 run tf2_ros static_transform_publisher --x 0.068 --y 0.04 --z 0.12 --roll -0.125 --pitch 0.036 --yaw -0.026 --frame-id base_footprint --child-frame-id camera_link` | `ros2 run tf2_ros tf2_echo base_link camera_link` |
| ตำแหน่งหุ่น | `ros2 run perception_final where_am_i` (ต้องมี AMCL) | พิมพ์ `[x, y, yaw]` ทุก 1 s |

**ลำดับที่แนะนำตอนโชว์ fusion แยกส่วน** (หุ่นเปิด bringup + กล้อง):
`scan_fix_node` → `image_rotate_node` → `yolo_tracker_node` (โชว์ `/detections`) → `fusion_node` (โชว์ `/fusion/objects` ว่า source = lidar/camera)
→ ปิดทั้งหมดแล้ว `demo.launch.py` เพื่อโชว์ Nav2 หลบ

**launch ทีละชุด:** `fusion.launch.py` (กล้อง+YOLO+fusion+TF), `navigation.launch.py controller:=mppi fusion:=true relay:=true use_pid:=true extra_params:=mppi_narrow.yaml,fine_costmap.yaml` (= demo), `mapping.launch.py`

**คำสั่งดูระบบที่ใช้บ่อย:** `ros2 node list` · `ros2 topic list -t` (มีชนิด) · `ros2 topic info /fusion/scan -v` · `ros2 topic hz <topic>` ·
`ros2 interface show vision_msgs/msg/Detection2DArray` (ดูโครงสร้าง message) · `ros2 param get /fusion_node cam_z` · `rqt_graph`

## 18. รูปแบบและชนิดของข้อมูล

| message | topic | field ที่ใช้ |
|---|---|---|
| `sensor_msgs/LaserScan` | `/scan`, `/scan_fixed`, `/fusion/scan` | `ranges[]` [m], `angle_min`, `angle_increment` [rad]; มุม i = angle_min + i·inc; `inf` = ว่าง |
| `sensor_msgs/CompressedImage` → `Image` | `/image_raw/compressed` → `/camera/image_raw` | JPEG → BGR 240×320 |
| `sensor_msgs/CameraInfo` | `/camera/camera_info` | `k[9]`: fx = k[0], fy = k[4], cx = k[2], cy = k[5] |
| `vision_msgs/Detection2DArray` | `/detections` | `bbox.center.position.x/y`, `bbox.size_x/y` [px], `results[0].hypothesis.class_id/score`, `id` (track) |
| `std_msgs/String` (JSON) | `/fusion/objects` | `label, x, y, radius, distance, bearing_deg, source (lidar/camera), score` (x, y ใน base_link [m]) |
| `nav_msgs/Odometry` | `/odom`, `/ekf/odom` | `pose.pose`, `twist.twist.linear.x` (v), `angular.z` (ω) |
| `sensor_msgs/Imu` | `/imu` | `angular_velocity.z` (gyro) |
| `geometry_msgs/Twist` | `/cmd_vel*` | `linear.x` [m/s], `angular.z` [rad/s] |
| `nav_msgs/OccupancyGrid` | `/map`, costmap | int8: −1 ไม่รู้, 0 ว่าง, 100 มีสิ่งกีดขวาง; 0.025 m/ช่อง |

**ไฟล์:** `summary.csv` (1 แถว/รอบ: status, t_total, min_front, min_all, n_stops, recoveries, note, …) ·
`run_XX.csv` (20 Hz: t, x, y, yaw, v_cmd, w_cmd, min_front, cue, …) · `bags/` rosbag2 (.db3) · `maps/*.pgm + .yaml`

### 18.1 ตัวอย่างค่าจริง (ดึงจาก bag `fusion_20261208_1442/2_fusion_static_bottle` และไฟล์ผล)

**`/detections`** (`Detection2DArray`, ขวดใส 1 ใบ)
```
header.frame_id: camera
detections[0]: id "1"   bbox.center (182.3, 191.1) px   size_x 51.9  size_y 144.0 px
               results[0].hypothesis: class_id "bottle"  score 0.934
```

**`/fusion/objects`** (`std_msgs/String` เป็น JSON) จาก detection ข้างบน
```json
[{"label": "bottle", "x": 0.605, "y": -0.131, "radius": 0.04, "distance": 0.62,
  "bearing_deg": -12.2, "source": "camera", "score": 0.93}]
```
→ LiDAR ไม่เห็นขวดใส จึงใช้ระยะจากกล้อง (`source: camera`) แต่ได้ **0.62 m ทั้งที่ขวดอยู่ 1.20 m** และมุม −12°
เพราะชุดนี้ยังใช้ calibration ค่าเดา (สูง 20 cm, ไม่ก้ม) → ปัญหา "ระยะครึ่งเดียว" ที่แก้ทีหลัง (หัวข้อ 13)

**`/fusion/scan`** (`LaserScan` เสมือน)
```
frame_id: base_link   angle_min −0.476  angle_max +0.476 rad (±27° = FOV 48.5° + 3°)
angle_increment 0.00873 rad (0.5°)   range_min 0.05  range_max 3.0   ranges: 110 ค่า
มุมที่ 22–38 (17 ค่า) = 0.58 m (= 0.62 − รัศมี 0.04)   ค่าที่เหลือ = inf (ว่าง)
```

**`/scan_fixed`** (`LaserScan` จาก LiDAR)
```
frame_id: base_scan   angle_min 0.0314 rad (= 1.8° ที่ scan_fix เลื่อน)   angle_increment 0.01745 (1°)
range_min 0.12  range_max 3.5   ranges: 360 ค่า   เช่น [3.086, 1.328, 1.333, 0.0, 3.109, ...]
(0.0 = ไม่มีค่าสะท้อนกลับ)
```

**`/odom_pc`** (`Odometry`) — `frame odom → base_footprint`, `position (10.458, −11.384)`, `orientation z −0.0173 w −0.9998`,
`twist linear.x 0.105 m/s, angular.z 0.028 rad/s` (ตำแหน่ง odom สะสมตั้งแต่เปิดหุ่น จึงไม่ใช่พิกัดบน map)

**`/amcl_pose`** — `frame map`, `position (0.002, −0.001)`, `orientation z −0.0014 w 1.0` (= หัน 0°), covariance x 0.00145 m²

**`/cmd_vel`** (`Twist`) — `linear.x 0.081 m/s, angular.z 0.002 rad/s`

**`/camera/camera_info`** (คำนวณจาก FOV 48.5° บนภาพ 240×320 หลังหมุน) — `k = [266, 0, 120, 0, 266, 160, 0, 0, 1]`

**`summary.csv`** (1 แถว/รอบ)
```
run,controller,case,stamp,status,t_total,t_straight,path_len,max_abs_lat,
    mean_abs_lat,heading_drift_deg,min_front,min_all,n_stops,recoveries,final_err,note
1,mppi_fusion,static_bottle,2026-12-08 14:56:35,SUCCEEDED,39.2,19.2,5.043,0.202,
    0.103,-2.235,0.286,0.169,0,0,0.069,first round ok
(บรรทัดที่ย่อหน้า = ต่อจากบรรทัดบน; ในไฟล์จริงเป็นบรรทัดเดียว)
```

**`run_01.csv`** (20 Hz)
```
t,x,y,yaw,along,lateral,v_cmd,w_cmd,v_odom,w_odom,min_front,min_all,recoveries,cue
9.8946,1.1902,-0.1368,-0.391,-0.3316,-1.4558,0.1502,0.2635,0.1864,0.2685,0.39,0.224,0,0
```

**`maps/l_field.yaml`** — `image: l_field.pgm, resolution: 0.025, origin: [-0.2826, -3.3581, 0], occupied_thresh 0.65, free_thresh 0.25`
**`maps/l_field.pgm`** — 222 × 153 pixel: 0 (ผนัง) 1,410 px, 254 (ว่าง) 9,642 px, 205 (ไม่รู้) 22,914 px

**`report/fusion_stats.csv`**
```
case,metric,n_lidar,mean_lidar,sd_lidar,median_lidar,
    n_fusion,mean_fusion,sd_fusion,median_fusion,p_mannwhitney
ขวดใส,t_total,4,35.43,0.62,35.47,5,58.66,19.92,50.88,0.0159
```
