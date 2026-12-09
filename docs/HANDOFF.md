# สถานะงาน (ส่งต่อไปทำอีกเครื่อง) — 8 ธ.ค. 2569 ค่ำ

## ส่งแล้ว
- tag `v2.14-submit` = เวอร์ชันส่งงานฉบับสมบูรณ์ (รายงาน `report/fusion_report.pdf`, อธิบายโค้ด `report/code_explained.pdf`)
- repo public; branch `master` = หน้า public, branch `calib-wip` = ทำต่อ (ตอนนี้ทั้งสองชี้ commit เดียวกัน)
- กำหนดส่ง: 9 ธ.ค. 2569 ก่อนเที่ยงคืน

## ค้าง (เรียงตามความสำคัญ)
1. **Calibration กล้องตำแหน่งใหม่ช่วงขอบภาพ** (`config/fusion.yaml`)
   - ตอนนี้: `cam_x 0.068, cam_y 0.04, cam_z 0.12` (ค่าวัดของตำแหน่งเก่า — ต้องวัดใหม่), `cam_roll -0.125`
     (ภาพเอียง ~7° วัดจากขอบผนัง), `cam_pitch 0.036`, `cam_yaw -0.026`
   - กลางภาพถูก: ขวดใส 1.20 m กลางทาง → 1.20–1.26 m, มุม 0°
   - ขอบภาพยังคลาด: ขวดทึบเยื้องซ้าย กล้องได้ (1.78, +0.32), LiDAR ในกรอบ (1.00, +0.29) — ไม่แน่ใจว่า LiDAR จับขวดหรือผนังซ้าย
     → ต้องวัดตำแหน่งขวดด้วยตลับเมตร (ระยะหน้าจาก LiDAR, เยื้องจากแนวกลาง, ห่างผนังซ้าย)
   - focal length มาจาก `hfov` ที่เดา (f = 266 px) ยังไม่ได้ calibrate; ทางเลือก: ArUco (Week 11, `~/Perception_Week11`)
2. **รอบปรับปรุง 5 รอบ:** ขวดใส 1.2 m กลางทาง `STEPS="1 2" tools/run_fusion.sh` แล้ว `python3 tools/report_stats.py`
   (เพิ่ม session ใหม่ใน `CASES` ของ report_stats.py) → อัปเดตรายงาน → tag ใหม่
3. ตัวกรองพื้นหลัง (`background_gap`) สำหรับขวดใสใกล้ผนัง (PROBLEMS.md ข้อ 28)
4. ตรวจ "ขวด" ผีที่ขอบขวาของภาพ (PROBLEMS.md ข้อ 26) — หลังย้ายกล้องยังไม่เห็นอีก

## ข้อควรรู้ก่อนรันหุ่น (ดู README "วิธีรัน" + docs/PROBLEMS.md ข้อ 17–33)
- ตั้งเวลา Pi จากคอมทุกครั้งหลังเปิด (ไม่มี RTC, router ไม่มีเน็ต)
- `LDS_MODEL=LDS-01`; ถ้า torque OFF: `ros2 service call /motor_power std_srvs/srv/SetBool "{data: true}"`
- `ROBOT_IP` (ล่าสุด 192.168.0.100) → `env.sh` สร้าง DDS unicast (multicast PC→หุ่นหาย)
- YOLO ใช้ GPU (`device: '0'`); ภาพจาก robot camera ผ่าน `image_rotate_node`
- เครื่องใหม่: แก้ path ใน `env.sh` (venv `~/Perception_Week10/.venv`) และ `config/fusion.yaml` (`model:` yolov8n.pt)

## ความปลอดภัย
- เปลี่ยนรหัสผ่านหุ่น (`passwd` บน Pi) — คำเดิมเคยอยู่ในประวัติ git
