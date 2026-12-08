# Assignment 10: Reactive Obstacle Avoidance: DWA vs MPPI บน TurtleBot3 จริง

เปรียบเทียบ local controller ของ Nav2 สองแบบ คือ **DWB** (Dynamic Window Approach) กับ **MPPI**
(Model Predictive Path Integral) บนหุ่น TurtleBot3 Burger จริง ในสนามกำแพงรูปตัว L กว้าง 77 cm
ทดสอบทั้งสิ่งกีดขวางนิ่ง และคนเดินตัดหน้า โดยรวมสิ่งที่เรียนมา (แก้มุม LiDAR, EKF, PID, SLAM, Nav2,
การทดลองอัตโนมัติ) แยกเป็น module และแต่ละ module มีไฟล์ parameter ของตัวเอง

| เอกสาร | เนื้อหา |
|---|---|
| [assignment/](../assignment/FRA503_AMR-Assignment%2010.pdf) | โจทย์ |
| [report/ (Word + PDF, 11 หน้า)](../report/) | **รายงานสรุป** — [PDF](../report/FRA503(AMR)_%20Assignment%2010_68401.pdf) |
| [COMMANDS.md](../COMMANDS.md) | คำสั่งทั้งหมด + ที่เก็บไฟล์ |
| [docs/PROBLEMS.md](PROBLEMS.md) | ปัญหาที่เจอ 16 ข้อ พร้อมหลักฐานและวิธีแก้ |

**โจทย์:** 1.1 สร้าง map → 1.2 เทียบ DWA กับ MPPI → 1.3 สิ่งกีดขวางนิ่ง 10 ครั้ง →
1.4 คนเดินตัดหน้า ขวา→ซ้าย / ซ้าย→ขวา อย่างละ 10 ครั้ง → 1.5 ทำ 1.3–1.4 ซ้ำด้วย MPPI

---

## ผลสรุป

| กรณี | รอบ | ถึง goal | เวลารวม [s] | เวลาช่วงเส้นตรง [s] | ใกล้สิ่งกีดขวางสุด [m] | หยุดนิ่ง [s/รอบ] |
|---|---|---|---|---|---|---|
| DWB นิ่ง (inflation 0.35, tol 0.10) | 10 | 9/10 | 60.9 ± 29.1 (ไม่นับ 2 รอบที่ stall หน้า goal: 47.3 ± 4.8) | 31.4 ± 28.0 (18.1 ± 0.7) | 0.16 ± 0.04 | 5.2 |
| MPPI นิ่ง (รอบ 10 มีวัตถุเพิ่ม) | 10 | 10/10 | 39.5 ± 3.9 | 15.9 ± 0.4 | 0.30 ± 0.02 | 2.5 |
| DWB คนตัดหน้า ขวา→ซ้าย | 5 | 5/5 | 36.7 ± 1.2 | 17.1 ± 1.3 | 0.34 ± 0.12 | 0.0 |
| MPPI คนตัดหน้า ขวา→ซ้าย | 5 | 5/5 | 34.9 ± 1.7 | 16.4 ± 0.6 | 0.39 ± 0.01 | 0.3 |

- **DWB** เข้าใกล้สิ่งกีดขวางมากกว่า (clearance ต่ำกว่า) มี oscillation และชะลอเป็นช่วงๆ เส้นทางแต่ละรอบไม่ซ้ำกัน
- **MPPI** หลบเป็นเส้นโค้งต่อเนื่องที่ทำซ้ำได้ รักษา clearance ได้มากกว่า
  แต่บางรอบ stall หน้าช่องแคบนาน และ**ต้อง tune `ObstaclesCritic`** ไม่เช่นนั้นจะไม่ผ่านทาง 77 cm
- ⚠️ **ข้อจำกัด:** จำนวนรอบน้อยกว่าที่โจทย์กำหนด, คนเดิน ซ้าย→ขวา ไม่ทันส่ง (ทำเพิ่ม 8 ธ.ค. ดู[หัวข้อถัดไป](#ข้อมูลเพิ่มเติมหลังส่ง-8-ธค-2569-คนเดินตัด-ซ้ายขวา)),
  DWB กับ MPPI สิ่งกีดขวางอยู่ขาแรกใกล้กันแต่ param costmap ต่างกัน, ในกรณีตัดหน้า GO ขึ้นเร็วไปจนคนข้ามพ้นก่อนหุ่นมาถึงเกือบทุกรอบ
  (รายละเอียดในรายงานหัวข้อ 8 และ [PROBLEMS.md](PROBLEMS.md) ข้อ 11–12)

หยุดนิ่ง = เวลาที่ความเร็ว < 0.03 m/s (ไม่นับช่วงออกตัวและจอด)
กรณีนิ่ง: สิ่งกีดขวาง 2 ชิ้น — ขวดในขาแรก (DWB รอบ 1–9 เป็นขวดใส, ชนในรอบ 9 จึงหุ้มพลาสติกตั้งแต่ DWB รอบ 10 และ MPPI ทุกรอบ)
และขวดแอลกอฮอล์ใสวางกลางทางในขาที่สอง (กรณีคนตัดหน้าเอาออกทั้งหมด) DWB ทดลองก่อนปรับ param costmap
DWB รอบขวดใส clearance 0.12–0.19 m → หลังหุ้ม 0.26 m (MPPI 0.27–0.34 m): ระยะห่างที่ต่างกันมาจากความชัดของสิ่งกีดขวางด้วย
(DWB อีก 5 รอบที่ใช้ param ใหม่ใช้ขวดใสในขาที่สอง หุ่นวิ่งไม่ตรง จึงไม่ใช้ — อยู่ใน `results/not_used/`)

**เส้นทางทุกรอบ:** สิ่งกีดขวางนิ่ง (DWB, MPPI)

![paths static](../report/figures/paths_static.png)

**คนตัดหน้า ขวา→ซ้าย**

![paths cross](../report/figures/paths_cross.png)

**ความเร็วตามระยะทาง**

![speed](../report/figures/speed.png)

### ความเร็วและความนุ่มนวลของคำสั่ง เทียบกับทฤษฎี (รายงานหัวข้อ 7.4)

ตั้งไว้ v ≤ 0.15 m/s, ω ≤ 1.0 rad/s ค่าจาก `/cmd_vel` ทุกรอบ (หลัง velocity smoother และ PID)

| ชุด | v สูงสุด | v median | v ต่ำสุด > 0 | จำนวนค่า v | \|ω\| สูงสุด | อัตราเปลี่ยน ω p95 [rad/s²] | อัตราเปลี่ยน v p95 [m/s²] | ω กลับทิศ [ครั้ง/s] |
|---|---|---|---|---|---|---|---|---|
| DWB นิ่ง | 0.150 | 0.134 | 0.0026 | 57 | 1.30 | 3.82 | 0.63 | 0.35 |
| MPPI นิ่ง | 0.158 | 0.150 | 0.0011 | 939 | 0.92 | 1.82 | 0.16 | 0.04 |
| DWB ตัดหน้า | 0.156 | 0.149 | 0.0016 | 196 | 1.14 | 2.61 | 0.47 | 0.14 |
| MPPI ตัดหน้า | 0.156 | 0.150 | 0.0021 | 312 | 0.88 | 1.41 | 0.06 | 0.01 |

![commands](../report/figures/commands.png)

| ทฤษฎี | ผล | |
|---|---|---|
| DWB เลือก (v, ω) จากตาราง 20 × 40 ขั้น | ใน rosbag (`/cmd_vel_nav`) ทุกค่า v เป็นจำนวนเต็มเท่าของ 0.0079 m/s (0.15/19), ≤ 19 ค่า, ω ≤ 41 ค่า | ✅ |
| MPPI ได้คำสั่งต่อเนื่อง (ค่าเฉลี่ยถ่วงน้ำหนัก) | v ต่างกัน 939 ค่า เทียบกับ DWB 57 | ✅ |
| MPPI นุ่มนวลกว่า | อัตราเปลี่ยน ω 1.4–1.8 เทียบกับ 2.6–3.8 rad/s², อัตราเปลี่ยน v ต่ำกว่า 3–8 เท่า | ✅ |
| DWB มี oscillation มากกว่า | ω กลับทิศ 0.14–0.35 เทียบกับ 0.01–0.04 ครั้ง/s | ✅ |
| MPPI รักษา clearance มากกว่า | 0.30 m เทียบกับ 0.16 m (inflation ต่างกันด้วย) | ✅ |
| ข้อจำกัดความเร็วของ MPPI เป็นแบบ soft (ConstraintCritic) | v สูงสุด 0.158 เกิน 0.15 เล็กน้อย | ✅ |

หมายเหตุ: ω 1.30 ของ DWB เป็นค่าหลัง PID (+ไม่เกิน 0.3), v จาก odometry (p99 0.21–0.23) สูงกว่าค่าสั่งเพราะ encoder noise,
ความเร็วต่ำสุด 0.0079 m/s ในตารางของ DWB คือสาเหตุที่หุ่น stall หน้า goal, ยังไม่มีคำสั่งดิบของ MPPI ใน rosbag

---

## ข้อมูลเพิ่มเติมหลังส่ง (8 ธ.ค. 2569): คนเดินตัด ซ้าย→ขวา

เก็บหลังส่งรายงาน (รายงาน PDF ของ Assignment 10 ไม่ได้แก้) ด้วย `run_all.sh` step 4 (DWB) และ 6 (MPPI)

| Controller | รอบ | ถึง goal | เวลารวม [s] | เวลาช่วงเส้นตรง [s] | min_front [m] | หยุด (ครั้งรวม) | recovery (รวม) |
|---|---|---|---|---|---|---|---|
| DWB | 5 | 5/5 | 39.2 ± 0.4 | 19.3 ± 0.7 | 0.221 ± 0.027 | 4 | 1 |
| MPPI | 5 | 4/5 | 39.8 ± 4.7 | 21.8 ± 4.3 | 0.175 ± 0.037 | 7 | 16 |

เวลาเฉลี่ยเฉพาะรอบที่ถึง goal; min_front เฉลี่ยทุกรอบ (ระยะ LiDAR ใกล้สุดด้านหน้า ±30°) — หน่วยต่างจากตารางผลสรุปด้านบน
(คอลัมน์ "หยุดนิ่ง" ด้านบนเป็นวินาทีต่อรอบ) จึงแยกตาราง

- **MPPI รอบ 5:** TIMEOUT 121 s แต่ผู้ทดลองบันทึกว่าหุ่นถึงจุดหมายจริง (`docs/PROBLEMS.md` ข้อ 29); recovery ต่อรอบ 4, 0, 4, 0, 8
- **DWB** วิ่งสม่ำเสมอกว่า (SD เวลา 0.4 s) และเว้นระยะจากคนมากกว่า (min_front 0.221 vs 0.175 m) ในชุดนี้
- **เงื่อนไข** เทียบกับชุด 1 ธ.ค. (commit `0a1b46c` → `d438ea6`, ตรวจด้วย `git diff`):
  - เหมือนเดิม: `controller_dwb.yaml`, `controller_mppi.yaml`, `mppi_narrow.yaml`, costmap (inflation 0.20, scaling 10, 5 cm),
    goal tolerance, `control.yaml` (PID), `localization.yaml` (EKF), `experiment.yaml`, วิธีคำนวณตัวชี้วัด
  - **ต่าง:** จุด GO 1.0 → **1.3 m** (วัดจาก log รายรอบ: 1.30–1.34 m) ตามข้อเสนอแก้ "GO ขึ้นเร็วไป" ของรายงานนี้;
    เพิ่ม `robot_relay` และ `transform_tolerance` 2.0 s (แก้ปัญหา WiFi ไม่เปลี่ยนพฤติกรรมการขับ);
    runner รอ TF สดและตรวจตำแหน่งเริ่มก่อนส่ง goal
  - DWB กับ MPPI ชุดนี้รันวันเดียวกัน (15:40 / 15:50) เงื่อนไขเดียวกันทุกอย่าง จึงเทียบกันเองได้ตรง ๆ;
    แต่ไม่ควรเทียบตัวเลขตรง ๆ กับชุดคนเดิน ขวา→ซ้าย วันที่ 1 ธ.ค. เพราะจุด GO และทิศเดินต่างกัน
- ผล: `results/final_20261208_1550/dwb_cross_lr/`, `results/final_20261208_1540/mppi_cross_lr/` (มี `SESSION.md` + `logs/`)

## รูปและวิดีโอการทดลอง

โฟลเดอร์ [`รูป+วิดีโอการทดลอง/`](../%E0%B8%A3%E0%B8%B9%E0%B8%9B%2B%E0%B8%A7%E0%B8%B4%E0%B8%94%E0%B8%B5%E0%B9%82%E0%B8%AD%E0%B8%81%E0%B8%B2%E0%B8%A3%E0%B8%97%E0%B8%94%E0%B8%A5%E0%B8%AD%E0%B8%87/)

| สนามระหว่างทดสอบ (มองจากปลายขาที่สอง) | ช่วงเส้นตรงขาที่สอง |
|---|---|
| ![field run](../%E0%B8%A3%E0%B8%B9%E0%B8%9B%2B%E0%B8%A7%E0%B8%B4%E0%B8%94%E0%B8%B5%E0%B9%82%E0%B8%AD%E0%B8%81%E0%B8%B2%E0%B8%A3%E0%B8%97%E0%B8%94%E0%B8%A5%E0%B8%AD%E0%B8%87/S__37486616.jpg) | ![leg 2](../%E0%B8%A3%E0%B8%B9%E0%B8%9B%2B%E0%B8%A7%E0%B8%B4%E0%B8%94%E0%B8%B5%E0%B9%82%E0%B8%AD%E0%B8%81%E0%B8%B2%E0%B8%A3%E0%B8%97%E0%B8%94%E0%B8%A5%E0%B8%AD%E0%B8%87/S__37486617.jpg) |

- รูปซ้าย: หุ่นอยู่ที่จุดเริ่ม (มุมขวาไกล) มีสิ่งกีดขวางวางในขาแรก และขวดใสวางในขาที่สอง
- รูปขวา: ขาที่สองกับเทปตำแหน่งสิ่งกีดขวาง (ขวดใส) และช่องคนเดินที่เปิดทั้งสองฝั่ง
  — ขวดใสใช้เป็นสิ่งกีดขวางไม่ได้ เพราะ LiDAR มองไม่เห็น ([PROBLEMS.md](PROBLEMS.md) ข้อ 7)
- [สนามมุมกว้าง](../%E0%B8%A3%E0%B8%B9%E0%B8%9B%2B%E0%B8%A7%E0%B8%B4%E0%B8%94%E0%B8%B5%E0%B9%82%E0%B8%AD%E0%B8%81%E0%B8%B2%E0%B8%A3%E0%B8%97%E0%B8%94%E0%B8%A5%E0%B8%AD%E0%B8%87/S__37486598.jpg)
- วิดีโอ: [c7cff965…mp4](../%E0%B8%A3%E0%B8%B9%E0%B8%9B%2B%E0%B8%A7%E0%B8%B4%E0%B8%94%E0%B8%B5%E0%B9%82%E0%B8%AD%E0%B8%81%E0%B8%B2%E0%B8%A3%E0%B8%97%E0%B8%94%E0%B8%A5%E0%B8%AD%E0%B8%87/c7cff965-a7f4-4cdd-b508-0c525d071569.mp4),
  [d78a69a1…mp4](../%E0%B8%A3%E0%B8%B9%E0%B8%9B%2B%E0%B8%A7%E0%B8%B4%E0%B8%94%E0%B8%B5%E0%B9%82%E0%B8%AD%E0%B8%81%E0%B8%B2%E0%B8%A3%E0%B8%97%E0%B8%94%E0%B8%A5%E0%B8%AD%E0%B8%87/d78a69a1-03b4-4818-bfca-0ade9d5093bf.mp4)

---

## สนามและ map

| แบบสนาม | map ที่สร้างได้ (`maps/l_field`) |
|---|---|
| ![field](../maps_pics/Grey%20Modern%20Minimalist%20Business%20case%20Study%20Presentation%20(1).jpg) | ![map](../maps/l_field_preview.png) |

- ทางกว้าง 77 cm, ขาแรก 315 cm, ขาที่สอง 360 cm, ช่องคนเดิน 77 cm เปิดทั้งสองฝั่ง
- map: slam_toolbox ความละเอียด 2.5 cm, ทางกว้าง 75–80 cm ในแผนที่, ขาแรกตรง ±2.5 cm
- พิกัด (map frame, หุ่นบนเทปจุดเริ่ม = (0,0) หันไป +x): goal = **(2.679, −2.755, −90°)**,
  ช่วงเส้นตรงที่วัดผล (2.65, −0.45) → goal, ช่องคนเดิน y ≈ −1.75 … −2.5

---

## ระบบ

![system](../report/figures/system.png)

| Module | Node / ไฟล์ | ทำอะไร | มาจาก |
|---|---|---|---|
| localization | `scan_fix_node` | หมุน `/scan` +1.8° แก้ LiDAR ติดเอียง → `/scan_fixed` | Week 8 |
| localization | `ekf_node` | EKF รวม wheel odom + gyro → `/ekf/odom` | Week 9 |
| control | `drive_controller` | PID วงในให้อัตราหมุนจริงตรงกับคำสั่ง (จำกัดแรงแก้ ±0.3 rad/s, ข้อมูลค้าง → ไม่แก้) | Week 9 |
| mapping | `mapping.launch.py` + slam_toolbox | สร้าง map จาก `/scan_fixed` | — |
| navigation | `navigation.launch.py` + `config/nav2/` | AMCL + NavFn + **DWB หรือ MPPI** (`controller:=dwb\|mppi`) | Week 7/8 |
| experiment | `experiment_runner` | ส่ง goal เดิมทุกรอบ ตั้ง initial pose, จับเวลา, GO cue, บันทึก CSV 20 Hz | Week 8 |
| experiment | `where_am_i` | พิมพ์ตำแหน่งหุ่นบน map ไว้ใส่ `experiment.yaml` | — |
| tools | `run_all.sh` | การทดลองทั้งหมดในคำสั่งเดียว + rosbag ทุกขั้น | — |
| tools | `check_robot.py` | เช็กว่า `/odom` `/scan` จากหุ่นมาครบและไม่ช้า | — |
| tools | `analyze.py`, `command_figs.py`, `concept_figs.py` | กราฟ + ตารางสรุปจาก CSV (เส้นทาง, ความเร็ว, เวลา, คำสั่ง, แผนภาพ) | — |
| tools | `map_from_bag.py` | ดึง map จาก bag เมื่อ map_saver ไม่สร้างไฟล์ | — |
| vision / perception | (โฟลเดอร์ว่าง) | **ไม่ได้ทำ**: กล้องบน TurtleBot ต่ำเกินจะเห็นคนช่วงที่ต้องหลบ และกล้องทำให้ WiFi congestion — Nav2 ใช้แค่ LiDAR | Week 10/11 |

**การไหลของคำสั่ง:** `controller_server` → `/cmd_vel_nav` → `velocity_smoother` → `/cmd_vel_auto` →
`drive_controller` (PID) → `/cmd_vel` → หุ่น (teleop เข้าทาง `/cmd_vel_manual` และชนะ Nav2 เสมอ)

---

## โครงสร้างไฟล์

```
Perception_Final/
├── env.sh                    source ทุก terminal ฝั่งคอม (ROS + venv + ws, ROS_DOMAIN_ID=30)
├── build.sh                  build workspace ด้วย python ของ venv
├── COMMANDS.md               คำสั่งทั้งหมด
├── assignment/               โจทย์
├── docs/PROBLEMS.md          บันทึกปัญหา
├── maps/                     l_field.pgm/.yaml (+ preview)
├── maps_pics/                แบบสนาม + รูปสนามจริง
├── report/                   รายงาน .docx + .pdf, figures/, build_report.js (สร้างรายงาน)
├── results/                  ผลการทดลอง (ดูหัวข้อ "ข้อมูล")
├── bags/                     rosbag (ไม่ขึ้น git)
├── tools/                    run_all.sh, check_robot.py, analyze.py, command_figs.py, concept_figs.py,
│                             map_from_bag.py, record_bag.sh
└── ws/src/perception_final/
    ├── perception_final/
    │   ├── common/utils.py                 wrap มุม, PID, ปิด node อย่างปลอดภัย
    │   ├── localization/                   scan_fix_node.py, ekf_node.py
    │   ├── control/                        drive_controller_node.py
    │   └── experiment/                     experiment_runner_node.py, where_am_i.py
    ├── config/                             ← แก้ parameter ที่นี่ (ไม่ต้อง build ใหม่)
    │   ├── localization.yaml               มุม LiDAR, noise ของ EKF
    │   ├── control.yaml                    gain + ตัวป้องกันของ PID
    │   ├── slam_toolbox.yaml               การสร้าง map
    │   ├── experiment.yaml                 start / goal / ช่วงเส้นตรง / GO cue / timeout
    │   └── nav2/
    │       ├── nav2_common.yaml            ทุกอย่างของ Nav2 ยกเว้น controller (ใช้ร่วมกัน)
    │       ├── controller_dwb.yaml         DWB + คำอธิบาย critic
    │       ├── controller_mppi.yaml        MPPI + คำอธิบาย critic
    │       ├── mppi_narrow.yaml            ปรับ ObstaclesCritic ให้ผ่านทาง 77 cm (ใช้ในผลทั้งหมดของ MPPI)
    │       └── global_reactive.yaml        global planner ไม่เห็นสิ่งกีดขวาง (reactive ล้วน)
    ├── launch/                             mapping.launch.py, navigation.launch.py
    └── rviz/                               mapping.rviz, navigation.rviz
```

แก้ `.py` / `.yaml` / launch แล้วไม่ต้อง build ใหม่ (`--symlink-install`) ต้อง `./build.sh` เฉพาะตอนเพิ่ม node หรือไฟล์ใหม่

---

## ติดตั้ง

ต้องมี ROS 2 Humble + `nav2_bringup`, `nav2_mppi_controller`, `slam_toolbox`, TurtleBot3 packages
และใช้ venv ของ Week 10 (`~/Perception_Week10/.venv`, numpy < 2)

```bash
cd ~/Perception_Final
./build.sh
source env.sh          # ทุก terminal ฝั่งคอม
```

ฝั่งหุ่น: `export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=burger` แล้ว `ros2 launch turtlebot3_bringup robot.launch.py`
(**ไม่ต้องเปิดกล้อง** — กล้องทำให้ WiFi congestionจนคำสั่งช้า 2–3 s)

---

## วิธีรัน

### 0. เช็กหุ่นก่อนทุกครั้ง
```bash
python3 ~/Perception_Final/tools/check_robot.py
# /odom ~20 Hz, /scan ~5 Hz, delay < 0.5 s  → ROBOT OK
```

### 1. สร้าง map (ข้อ 1.1)
```bash
ros2 launch perception_final mapping.launch.py          # scan_fix + slam_toolbox + RViz
ros2 run turtlebot3_teleop teleop_keyboard              # ขับช้าๆ ไป-กลับ 1 รอบ
~/Perception_Final/tools/record_bag.sh mapping --no-image
ros2 run nav2_map_server map_saver_cli -f ~/Perception_Final/maps/l_field
# map_saver ไม่สร้างไฟล์: python3 tools/map_from_bag.py bags/<bag> maps/l_field
```

### 2. Nav2 (ลองด้วยมือ)
```bash
ros2 launch perception_final navigation.launch.py controller:=dwb
ros2 launch perception_final navigation.launch.py controller:=mppi \
  extra_params:=~/Perception_Final/ws/src/perception_final/config/nav2/mppi_narrow.yaml
```
ใน RViz: **2D Pose Estimate** ที่จุดเริ่ม → **Nav2 Goal**
ตัวเลือก: `map:=`, `global_obstacles:=false` (reactive ล้วน), `use_pid:=false`, `extra_params:=<yaml>`, `rviz:=false`

### 3. การทดลองทั้งหมด (ข้อ 1.3–1.5) — แนะนำ
```bash
~/Perception_Final/tools/run_all.sh                        # step 1-6 + rosbag ทุก step
N_STATIC=10 N_CROSS=5 CUE=1.3 ~/Perception_Final/tools/run_all.sh
SESSION=final_20261202_0900 ~/Perception_Final/tools/run_all.sh 4   # ทำต่อจาก step 4
```
| step | controller | กรณี |
|---|---|---|
| 1 / 2 | DWB / MPPI | สิ่งกีดขวางนิ่ง (กล่องต้องวางที่เดียวกันทั้งสอง step) |
| 3 / 4 | DWB | คนตัดหน้า ขวา→ซ้าย / ซ้าย→ขวา |
| 5 / 6 | MPPI | คนตัดหน้า ขวา→ซ้าย / ซ้าย→ขวา |

แต่ละ step สคริปต์บอกว่าต้องจัดสนามยังไง เช็กหุ่น เปิด Nav2 + RViz + rosbag แล้วรัน runner
(กด Enter ทีละรอบ) จบแล้วปิดให้เอง ซ้าย/ขวา = มองจากหุ่นที่วิ่งในขาที่สองไปทางจุดหมาย

**คนเดินตัดหน้า:** ยืนรอนอกช่องคนเดิน พอขึ้น **GO** ให้เดินข้ามเป็นเส้นตรง ความเร็วคงที่ ไม่หยุด ไม่หลบหุ่น

### 4. runner ทีละกรณี
```bash
ros2 run perception_final experiment_runner --ros-args \
  --params-file ~/Perception_Final/ws/src/perception_final/config/experiment.yaml \
  -p case:=static -p n_runs:=10 -p return_to_start:=false -p controller_label:=dwb
```
`case` = static | cross_rl | cross_lr | free, ตัวเลือกอื่น: `cue_along`, `results_dir`, `timeout`
runner ไม่เริ่มรอบถ้า `/odom` ช้า > 0.5 s, เช็กว่า AMCL รับ initial pose แล้ว, ไม่บันทึกรอบที่ goal ถูก reject,
พิมพ์ `x` ตอนถาม note เพื่อทิ้งรอบนั้น

### 5. วิเคราะห์ + รายงาน
```bash
python3 -s tools/analyze.py          # report/figures/*.png + summary.csv  (-s: ข้าม numpy 2 ใน ~/.local)
python3 -s tools/command_figs.py     # commands.png (histogram ความเร็ว + คำสั่ง ω)
python3 -s tools/concept_figs.py     # system.png, dwa_vs_mppi.png
cd report && npm install docx && node build_report.js     # สร้าง .docx ใหม่
soffice --headless --convert-to pdf "FRA503(AMR)_ Assignment 10_68401.docx"   # PDF
```

---

## Parameter หลัก (เหมือนกันทั้งสอง controller)

| ค่า | ไฟล์ | หมายเหตุ |
|---|---|---|
| v / ω สูงสุด 0.15 m/s / 1.0 rad/s | `controller_dwb.yaml`, `controller_mppi.yaml` | เท่ากันเพื่อความยุติธรรม |
| controller 20 Hz | `nav2_common.yaml` | MPPI `model_dt` = 0.05 |
| inflation 0.20 m / cost scaling 10 | `nav2_common.yaml` (+ MPPI ObstaclesCritic) | เดิม 0.35 → MPPI ไม่ผ่านกล่อง |
| xy goal tolerance 0.15 m, yaw 0.5 rad | `nav2_common.yaml` | เดิม 0.10 → DWB stall หน้า goal |
| AMCL update 0.05 m / 0.05 rad | `nav2_common.yaml` | จาก Week 8 |
| DWB `min_speed_xy` 0.03, `min_speed_theta` 0.2 | `controller_dwb.yaml` | กันความเร็วต่ำกว่า deadband มอเตอร์ |
| MPPI margin 0.03, repulsion 0.5, critical 10 | `mppi_narrow.yaml` | ให้ผ่านทาง 77 cm |
| LiDAR yaw +1.8° | `localization.yaml` | วัดใน Week 8 |
| PID heading [2.0, 0.5, 0], rate [0.5, 1.0, 0], max_correction 0.3 | `control.yaml` | |
| GO cue 1.0 m (ผลที่มี) → แนะนำ 1.3 m | `experiment.yaml` / `CUE=` | |

---

## ข้อมูล

| ที่เก็บ | ใช้ในรายงาน | เนื้อหา |
|---|---|---|
| `results/not_used/dwb_static_B/` | ❌ | DWB นิ่ง 5 รอบ param ใหม่ แต่ขวดใสในขาที่สอง หุ่นวิ่งไม่ตรง (`NOTES.md`) |
| `results/dwb_static/` | — | ว่าง สำหรับ DWB นิ่งรอบใหม่ (`run_all.sh` step 1) |
| `results/mppi_static/` | ✅ | MPPI นิ่ง 10 รอบ (รอบ 10 ที่มีของเพิ่มอยู่ใน `excluded/` แต่นับรวมในรายงาน) |
| `results/dwb_cross_rl/`, `mppi_cross_rl/` | ✅ | คนตัดหน้า ขวา→ซ้าย 5 รอบต่อ controller |
| `results/final_20261208_1550/dwb_cross_lr/`, `final_20261208_1540/mppi_cross_lr/` | ➕ เพิ่มเติมหลังส่ง | คนตัดหน้า ซ้าย→ขวา 5 รอบต่อ controller (8 ธ.ค., GO 1.3 m) |
| `results/old_infl035/dwb_static/` | ✅ (DWB นิ่ง) | DWB นิ่ง 10 รอบที่ inflation 0.35, tol 0.10 (ก่อนเปลี่ยน param) |
| `results/mppi_static_bag/` | — | ว่าง (มีแค่ bag) |
| `results/final_20261202_*` | — | session จาก `run_all.sh` วันที่ 2 ธ.ค. ที่หยุดกลางทางเพราะ WiFi (มีผล 0–2 รอบ, `_1110` = รอบเสียจาก /odom ช้า) |
| `bags/` | — | rosbag ทุกชุด (ไม่ขึ้น git) เช่น `20261201_170940_dwb_cross_rl`, `..._mppi_static_bag` |

**ไฟล์ในแต่ละโฟลเดอร์ผล:** `summary.csv` (1 แถวต่อรอบ), `run_XX.csv` (20 Hz), `NOTES.md` (ถ้ามี)

| คอลัมน์ `summary.csv` | ความหมาย |
|---|---|
| `status`, `t_total` | ผลจาก Nav2, เวลาตั้งแต่ Nav2 รับ goal ถึงจบ |
| `t_straight` | เวลาในช่วงเส้นตรงขาที่สอง |
| `path_len`, `max_abs_lat` | ระยะทางที่วิ่ง, เบี่ยงจากแนวตรงมากสุดในขาที่สอง |
| `min_front`, `min_all` | ระยะ LiDAR ใกล้สุด ด้านหน้า ±30° / รอบตัว |
| `n_stops`, `recoveries`, `final_err` | หยุด > 0.5 s ในขาที่สอง, recovery ของ Nav2, ห่าง goal ตอนจบ |

`run_XX.csv`: `t, x, y, yaw, along, lateral, v_cmd, w_cmd, v_odom, w_odom, min_front, min_all, recoveries, cue`

---

## Topics หลัก

| Topic | จาก | ใช้ทำอะไร |
|---|---|---|
| `/scan_fixed` | scan_fix_node | LiDAR ที่แก้มุมแล้ว → slam, AMCL, costmap |
| `/ekf/odom` | ekf_node | yaw / yaw rate ให้ PID |
| `/cmd_vel_nav` → `/cmd_vel_auto` | controller → velocity_smoother | คำสั่งจาก Nav2 |
| `/cmd_vel_manual` | teleop | ชนะ Nav2 เสมอ |
| `/cmd_vel` | drive_controller | ไปที่หุ่น |
| `/drive_controller/debug` | drive_controller | mode, v/w, yaw, error |
| `/trajectories` / `/marker` | MPPI / DWB | เส้นที่สุ่ม (ดูใน RViz) |
| `/experiment/cue` | experiment_runner | จังหวะ GO ให้คนเดิน |

---

## ข้อควรรู้

- **WiFi เป็นตัวแปรใหญ่ที่สุด** (ใช้ hotspot มือถือ): ปิดกล้อง, วางมือถือใกล้สนาม, เช็ก `check_robot.py` ก่อนเริ่ม
  การค้นหาหุ่นผ่าน hotspot อาจใช้เวลา 3–15 s
- IP หุ่นเปลี่ยนตาม WiFi — ใช้ `ros2 topic list` / `check_robot.py` แทนการจำ IP
- ในเครือข่ายเดียวกันอาจมี ROS ของคนอื่น (เจอ domain 77) — เวลาทดสอบใน sim ใช้ `ROS_LOCALHOST_ONLY=1`
- ห้ามใช้วัตถุใส (ขวด) เป็นสิ่งกีดขวาง — LiDAR มองไม่เห็น
- TurtleBot3 ทำตามคำสั่งสุดท้ายค้างไว้: node ที่ขับหุ่นส่งศูนย์ก่อนปิดเสมอ
