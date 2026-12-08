# results/ — ข้อมูลผลการทดลอง

แต่ละโฟลเดอร์ session มี `SESSION.md` (วันเวลา, git commit, ค่าที่ใช้), โฟลเดอร์ย่อยต่อกรณี
(`summary.csv` = ผลรายรอบ, `per_run/` = กราฟรายรอบ), และ `logs/` (log ของ launch ทุกตัว)
rosbag ของแต่ละ session อยู่ที่ `../bags/<ชื่อ session>/` (อยู่ในเครื่องนี้เท่านั้น ไม่ขึ้น git เพราะใหญ่ 666 MB)

## งาน Final: Camera-LiDAR fusion (8 ธ.ค. 2569, MPPI) — ใช้ในรายงาน

| โฟลเดอร์ | กรณี | รอบ | ใช้ที่ |
|---|---|---|---|
| `fusion_20261208_1442/mppi_lidar_static_bottle` | ขวดใส, LiDAR | 5 | รายงาน 4.1–4.3 |
| `fusion_20261208_1442/mppi_fusion_static_bottle` | ขวดใส, Fusion | 5 | รายงาน 4.1–4.3 |
| `fusion_20261208_1442/mppi_lidar_cross_rl` | คนเดินขวา→ซ้าย, LiDAR | 5 | รายงาน 4.1–4.3 |
| `fusion_20261208_1442/mppi_fusion_cross_rl` | คนเดินขวา→ซ้าย, Fusion | 5 | รายงาน 4.1–4.3 |
| `fusion_20261208_1603/mppi_lidar_cross_lr` | คนเดินซ้าย→ขวา, LiDAR | 5 | รายงาน 4.1–4.3 |
| `fusion_20261208_1612/mppi_fusion_cross_lr` | คนเดินซ้าย→ขวา, Fusion (YOLO CPU) | 5 | รายงาน 4.1–4.3 |
| `fusion_20261208_1643/mppi_fusion_static_bottle` | ขวดใส, Fusion หลังปรับ (GPU + calibrate) | 1 | รายงาน 4.4 |
| `final_20261208_1550/dwb_cross_lr` | Assignment 10: DWB คนเดินซ้าย→ขวา | 5 | รายงาน 4.6 |
| `final_20261208_1540/mppi_cross_lr` | Assignment 10: MPPI คนเดินซ้าย→ขวา | 5 | รายงาน 4.6 |

สรุปสถิติของชุดนี้: `../report/fusion_stats.csv` (สร้างด้วย `../tools/report_stats.py`)

## Assignment 10: DWB vs MPPI (1–2 ธ.ค. 2569)
รายละเอียดอยู่ใน `../docs/ASSIGNMENT10.md` (ตาราง "ไฟล์ผล")

| โฟลเดอร์ | เนื้อหา |
|---|---|
| `mppi_static/`, `old_infl035/dwb_static/` | ขวดนิ่ง 10 รอบ (MPPI / DWB) |
| `dwb_cross_rl/`, `mppi_cross_rl/` | คนตัดหน้าขวา→ซ้าย |
| `mppi_free/`, `mppi_static_bag/` | ทางโล่ง / ชุดที่บันทึก bag |
| `final_20261202_*` | session จาก `run_all.sh` วันที่ 2 ธ.ค. |
| `not_used/` | ชุดที่ไม่ได้ใช้ (เหตุผลใน ASSIGNMENT10.md) |

## trials/ — session ทดลองที่หยุดกลางทาง (ไม่ใช้ในรายงาน, เก็บไว้เป็นหลักฐาน)

| โฟลเดอร์ | สิ่งที่เกิด |
|---|---|
| `trials/cross_20261202_1419`, `_1439`, `_1441`, `trials/final_20261202_1507` | เริ่ม session คนตัดหน้า 2 ธ.ค. แล้วหยุด (ปรับ use_pid/rviz แล้วเริ่มใหม่) |
| `trials/fusion_20261208_1138` – `_1404` (10 session) | เช้า 8 ธ.ค. ระหว่างแก้ปัญหาเวลาไม่ตรง, relay, torque, multicast, กล้อง (PROBLEMS.md ข้อ 17–23); มี LiDAR ขวดใส 0–3 รอบ ไม่ครบชุด |
