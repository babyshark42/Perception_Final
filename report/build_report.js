const fs = require('fs');
const path = require('path');
const {
  Document, Packer, Paragraph, TextRun, ImageRun, Table, TableRow, TableCell,
  AlignmentType, HeadingLevel, WidthType, ShadingType, BorderStyle, LevelFormat,
  PageNumber, Footer,
} = require('docx');

const P = '/home/art/Perception_Final';
const OUT = `${P}/report/FRA503(AMR)_ Assignment 10_68401.docx`;
const FONT = 'TH Sarabun New';
const W = 9026; // content width DXA (A4, 1" margins)

const t = (text, o = {}) => new TextRun({ text, font: FONT, ...o });
const para = (runs, o = {}) => new Paragraph({
  children: (typeof runs === 'string' ? [t(runs)] : runs),
  spacing: { after: 100, line: 300 }, ...o,
});
const h1 = (s) => new Paragraph({ heading: HeadingLevel.HEADING_1, children: [t(s)] });
const h2 = (s) => new Paragraph({ heading: HeadingLevel.HEADING_2, children: [t(s)] });
const bullet = (runs, level = 0) => new Paragraph({
  numbering: { reference: 'bul', level },
  children: (typeof runs === 'string' ? [t(runs)] : runs),
  spacing: { after: 60, line: 290 },
});
const num = (runs) => new Paragraph({
  numbering: { reference: 'num', level: 0 },
  children: (typeof runs === 'string' ? [t(runs)] : runs),
  spacing: { after: 60, line: 290 },
});
const b = (s) => t(s, { bold: true });

function img(file, wpx, hpx, maxW = 600) {
  const w = Math.min(maxW, wpx);
  const h = Math.round(hpx * w / wpx);
  const type = file.toLowerCase().endsWith('.png') ? 'png' : 'jpg';
  return new Paragraph({
    alignment: AlignmentType.CENTER, spacing: { before: 80, after: 40 },
    children: [new ImageRun({ type, data: fs.readFileSync(file), transformation: { width: w, height: h } })],
  });
}
const caption = (s) => new Paragraph({
  alignment: AlignmentType.CENTER, spacing: { after: 160 },
  children: [t(s, { italics: true, size: 28 })],
});

const border = { style: BorderStyle.SINGLE, size: 4, color: '999999' };
const borders = { top: border, bottom: border, left: border, right: border };
function table(rows, widths, headerRows = 1, opt = {}) {
  const size = opt.size || 28, left = opt.left !== undefined ? opt.left : true;
  const total = widths.reduce((a, c) => a + c, 0);
  return new Table({
    width: { size: total, type: WidthType.DXA },
    columnWidths: widths,
    rows: rows.map((r, i) => new TableRow({
      tableHeader: i < headerRows,
      children: r.map((c, j) => new TableCell({
        borders,
        width: { size: widths[j], type: WidthType.DXA },
        shading: i < headerRows ? { fill: 'DCE6F1', type: ShadingType.CLEAR } : undefined,
        margins: { top: 40, bottom: 40, left: 90, right: 90 },
        children: [new Paragraph({
          alignment: (j === 0 || (left && i >= headerRows)) ? AlignmentType.LEFT : AlignmentType.CENTER,
          children: [t(String(c), { bold: i < headerRows, size })],
        })],
      })),
    })),
  });
}
const gap = () => new Paragraph({ children: [t('')], spacing: { after: 60 } });

// ── content ────────────────────────────────────────────────────────────────
const C = [];
C.push(new Paragraph({ heading: HeadingLevel.TITLE, alignment: AlignmentType.CENTER,
  children: [t('FRA503 (AMR) Assignment 10')] }));
C.push(new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 60 },
  children: [t('การหลบสิ่งกีดขวางแบบ Reactive ด้วย DWA (DWB) และ MPPI บน TurtleBot3 จริง', { size: 36, bold: true })] }));
C.push(new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 240 },
  children: [t('รหัสนักศึกษา 68401   ROS 2 Humble, Nav2 1.1.20   โค้ดและข้อมูล: github.com/babyshark42/Perception_Final', { size: 28 })] }));

// 1
C.push(h1('1. วัตถุประสงค์และสภาพแวดล้อม'));
C.push(para('ทดสอบการหลบสิ่งกีดขวางของหุ่น TurtleBot3 Burger จริงด้วย Nav2 โดยเปรียบเทียบ local controller 2 แบบ คือ DWB (Dynamic Window Approach ของ Nav2) และ MPPI (Model Predictive Path Integral) ในสนามกำแพงรูปตัว L และวัดผลเฉพาะช่วงการวิ่งเส้นตรง'));
C.push(bullet([b('สนาม: '), t('ทางเดินกว้าง 77 cm ขาแรก 315 cm ขาที่สอง 360 cm มีช่องคนเดินกว้าง 77 cm เปิดทั้งสองฝั่งก่อนถึงจุดหมาย (รูปที่ 1)')]));
C.push(bullet([b('หุ่น: '), t('TurtleBot3 Burger + LDS LiDAR (ไม่ใช้กล้องระหว่างทดลอง เพื่อลดภาระ WiFi) สื่อสารกับคอมผ่าน hotspot มือถือ')]));
C.push(bullet([b('เส้นทาง: '), t('จุดเริ่ม (0, 0, 0°) ที่ปลายขาแรก → เลี้ยวโค้ง → ช่วงเส้นตรงขาที่สอง → จุดหมาย (2.679, −2.755, −90°) ในพิกัดแผนที่')]));
C.push(img(`${P}/maps_pics/Grey Modern Minimalist Business case Study Presentation (1).jpg`, 1920, 1080, 430));
C.push(img(`${P}/maps_pics/S__37486598.jpg`, 1477, 1108, 330));
C.push(caption('รูปที่ 1  แบบสนาม (บน) และสนามจริง (ล่าง)'));
C.push(para('รูปที่ 1 ด้านบนเป็นแบบของสนาม หุ่นเริ่มจากช่องสีเขียว วิ่งขึ้นไปตามขาแนวตั้ง เลี้ยวขวาเข้าขาแนวนอน ผ่านช่องคนเดินซึ่งเปิดไว้ทั้งสองฝั่ง แล้วไปหยุดที่ช่องสีแดง การวัดผลใช้เฉพาะขาแนวนอนซึ่งเป็นช่วงเส้นตรง แผ่นกั้นสูงกว่าระดับ LiDAR ของหุ่น (ประมาณ 18 cm) LiDAR จึงเห็นเป็นกำแพงทึบ'));


// 2
C.push(h1('2. โครงสร้างระบบ'));
C.push(para('ระบบเขียนเป็น ROS 2 package เดียว (perception_final) แยกเป็น module ตามหัวข้อที่เรียน แต่ละ module มีไฟล์ parameter ของตัวเองใน config/'));
C.push(table([
  ['Module', 'Node / ส่วนประกอบ', 'หน้าที่'],
  ['Localization', 'scan_fix_node', 'ชดเชย LiDAR ติดเอียง +1.8° (วัดใน Week 8) /scan → /scan_fixed'],
  ['Localization', 'ekf_node', 'EKF รวม wheel odometry + gyro (Week 9) → /ekf/odom'],
  ['Control', 'drive_controller', 'PID วงใน ทำให้อัตราหมุนจริงตรงกับคำสั่งของ Nav2 (Week 9) จำกัดแรงแก้ ±0.3 rad/s'],
  ['Navigation', 'AMCL + NavFn + DWB/MPPI', 'Nav2: ระบุตำแหน่งบนแผนที่ วางเส้นทาง และหลบสิ่งกีดขวาง'],
  ['Experiment', 'experiment_runner, run_all.sh', 'ส่ง goal เดิมทุกรอบ จับเวลา บันทึก CSV 20 Hz + rosbag'],
], [1700, 2600, 4726]));
C.push(img(`${P}/report/figures/system.png`, 1650, 750));
C.push(caption('รูปที่ 2  การไหลของข้อมูลในระบบ'));
C.push(para('ในรูปที่ 2 ข้อมูล LiDAR จะถูกแก้มุม 1.8° ก่อนส่งให้ AMCL และ costmap จากนั้น global planner วางเส้นทางจากจุดเริ่มถึงจุดหมาย และ local controller (DWB หรือ MPPI) คำนวณคำสั่งความเร็วทุก 0.05 s คำสั่งจะผ่าน velocity smoother และ PID ก่อนส่งไปที่หุ่น ในการทดลองเปลี่ยนเฉพาะ local controller ส่วนอื่นของระบบใช้ค่าเดียวกันทั้งหมด'));


// 3 map
C.push(h1('3. ข้อ 1.1 การสร้างแผนที่'));
C.push(para('ใช้ slam_toolbox (online async) กับ /scan_fixed ความละเอียด 2.5 cm ขับ teleop ช้าๆ (0.05–0.08 m/s, เลี้ยว ≤ 0.3 rad/s) จากจุดเริ่มไปจุดหมายและกลับ 1 รอบเพื่อให้เกิด loop closure ปิดกล้องระหว่างเก็บ'));
C.push(table([
  ['รายการ', 'สนามจริง', 'แผนที่'],
  ['ความกว้างทางเดิน', '77 cm', '75–80 cm'],
  ['ความยาวขาแรก / ขาที่สอง', '315 / 360 cm', '≈ 322 / 362 cm (รวมความหนาแผ่นกั้น)'],
  ['ความตรงของกำแพง', '—', 'ขาแรก ±2.5 cm, ขาที่สองเอียง ≈ 1° (แผ่นกั้นจริงวางไม่ฉากพอดี)'],
], [3000, 2400, 3626]));
C.push(img(`${P}/maps/l_field_preview.png`, 888, 612, 420));
C.push(caption('รูปที่ 3  แผนที่ l_field (ตาราง 0.5 m, จุดเขียว = จุดเริ่ม) ตรงช่องคนเดิน LiDAR มองทะลุออกไปเห็นของในห้อง'));
C.push(para('ในแผนที่ (รูปที่ 3) สีขาวคือพื้นที่ว่าง สีดำคือกำแพง และสีเทาคือบริเวณที่ไม่มีข้อมูล ขาแรกเริ่มจากจุดสีเขียวไปทางขวา แล้วเลี้ยวลงเป็นขาที่สอง ส่วนที่ยื่นออกไปทั้งสองข้างกลางขาที่สองคือช่องคนเดิน เส้นทแยงสีขาวด้านซ้ายเกิดจากแสง LiDAR ที่ลอดผ่านรอยต่อของแผ่นกั้น ไม่มีผลต่อการนำทาง'));

C.push(para([t('ในการเก็บแผนที่ครั้งแรกได้เปิดกล้องและอัดภาพไปด้วย เกิด network congestion บน WiFi ทำให้ latency ของคำสั่งเพิ่มเป็น 2–3 s PID แบบ heading hold เกิด overshoot จนหุ่น oscillate ±150° และแผนที่เบี้ยว แก้โดยปิดกล้อง ปิด PID ตอนเก็บแผนที่ และเพิ่มการจำกัดแรงแก้ของ PID หลังแก้ ความหน่วงเหลือ 0.18 s')]));

// 4 theory
C.push(h1('4. ข้อ 1.2 เปรียบเทียบ DWA (DWB) กับ MPPI'));
C.push(para('ทั้งสองเป็น local controller ที่รับเส้นทางจาก global planner แล้วเลือกคำสั่ง (v, ω) ทุกรอบควบคุม (ตั้งไว้ 20 Hz เท่ากัน) ใช้ costmap เดียวกัน และไม่ได้ทำนายการเคลื่อนที่ของสิ่งกีดขวาง ทั้งคู่จึงเป็น reactive avoidance'));
C.push(table([
  ['', 'DWA / DWB', 'MPPI'],
  ['การสุ่ม', 'สุ่มคู่ (v, ω) 20×40 = 800 คู่ ภายใน dynamic window (ความเร็วที่เร่งถึงได้ในรอบนี้)', 'สุ่มลำดับคำสั่ง 2000 ชุด แต่ละชุด 56 ขั้น × 0.05 s'],
  ['การจำลอง', 'คำสั่งคงที่ตลอด 1.7 s → เส้นโค้งวงกลม', 'คำสั่งเปลี่ยนได้ทุกขั้น → เส้นทางหลายรูปแบบ 2.8 s'],
  ['การเลือก', 'เลือกเส้นที่คะแนนดีที่สุด 1 เส้น เส้นที่ชนถูกตัดทิ้ง', 'เฉลี่ยทุกเส้นถ่วงด้วย exp(−cost/T) และเริ่มรอบถัดไปจากคำตอบเดิม'],
  ['การมองสิ่งกีดขวาง', 'BaseObstacle มีน้ำหนักน้อย (0.02) เทียบกับการตาม path (24–32) → ยอมวิ่งด้วย clearance ต่ำ', 'ObstaclesCritic ลงโทษเส้นที่เข้าใกล้กว่า margin หนัก → รักษาระยะห่าง'],
  ['ภาระคำนวณ', 'ต่ำ', 'สูง (ยังทันบนคอม)'],
  ['เหมาะกับ', 'หุ่นที่ CPU น้อย พื้นที่โล่ง สิ่งกีดขวางนิ่ง ทางแคบที่ยอมรับ clearance ต่ำได้', 'ต้องการการเคลื่อนที่นุ่มนวล ระยะปลอดภัย หรือการหลบที่ซับซ้อน มี CPU พอ แต่ต้องจูนให้เข้ากับขนาดพื้นที่'],
], [1700, 3663, 3663]));
C.push(img(`${P}/report/figures/dwa_vs_mppi.png`, 1650, 650));
C.push(caption('รูปที่ 4  แนวคิดของ DWA กับ MPPI ในทาง 77 cm ที่มีกล่อง (ภาพจำลองประกอบคำอธิบาย)'));
C.push(para('รูปที่ 4 เป็นภาพจำลองเพื่ออธิบายหลักการ ด้านซ้าย DWA จำลองเส้นโค้งจากความเร็วคงที่เป็นระยะเวลาสั้น (1.7 s หรือประมาณ 0.26 m) ในขณะที่ยังห่างกล่องจึงยังไม่เห็นสิ่งกีดขวาง และจะเลี้ยวหลบเมื่อเข้าใกล้แล้ว การหลบจึงเกิดช้าและเปลี่ยนทิศค่อนข้างกะทันหัน ด้านขวา MPPI สุ่มลำดับคำสั่งหลายแบบและมองไปข้างหน้าไกลกว่า (2.8 s) เส้นที่เข้าใกล้กล่องหรือกำแพงมี cost สูง (สีจาง) ผลเฉลี่ยถ่วงน้ำหนัก (เส้นสีเข้ม) จึงเริ่มเบี่ยงตั้งแต่ระยะไกลและได้เส้นทางที่โค้งต่อเนื่อง แต่ถ้าทุกเส้นมี cost สูงใกล้เคียงกัน ผลเฉลี่ยจะทำให้หุ่นไม่เคลื่อนที่ ดังที่เกิดในรูปที่ 5'));

C.push(para([t('ผลการทดลองจริงสอดคล้องกับหลักการนี้ (รูปที่ 5) ที่ inflation 0.35 m กล่องในทางกว้าง 77 cm เหลือช่องให้ศูนย์กลางหุ่นผ่านประมาณ 12 cm ต่อข้าง DWB ผ่านได้ทุกรอบโดยมี clearance จากกล่องเพียง 12–26 cm (เฉลี่ย 16 cm, ชุด DWB A 10 รอบ) แต่ MPPI หยุดนิ่งหน้ากล่อง เพราะทุกเส้นที่ผ่านช่องแคบถูก ObstaclesCritic ลงโทษ ค่าเฉลี่ยถ่วงน้ำหนักจึงออกมาเป็น "อยู่กับที่" (ผลใน simulation ตรงกับหุ่นจริง) จึงลด inflation เหลือ 0.20 m ทั้งระบบ และลด collision_margin_distance ของ MPPI จาก 0.10 เป็น 0.03 m')]));
C.push(img(`${P}/report/figures/costmap_mppi_stuck.png`, 480, 480, 260));
C.push(caption('รูปที่ 5  local costmap จริงตอน MPPI ติดหน้ากล่อง (inflation 0.35 m)'));
C.push(para('ในรูปที่ 5 วงกลมสีเขียวคือตำแหน่งหุ่น สีดำคือกำแพงและกล่องที่ผ่านการ inflate ด้วย robot radius แล้ว และสีแดงคือบริเวณที่มี cost สูงรอบสิ่งกีดขวาง เมื่อกล่องอยู่กลางทาง ช่องว่างด้านบนและด้านล่างเหลือแคบและอยู่ในบริเวณสีแดงทั้งหมด DWB ซึ่งให้น้ำหนักกับ cost ส่วนนี้น้อยยังเลือกวิ่งผ่านได้ แต่ MPPI ไม่เลือกเส้นทางเหล่านี้'));


// 5 method
C.push(h1('5. วิธีการทดลอง'));
C.push(para('ใช้ experiment_runner ส่ง goal เดียวกันทุกรอบ ตั้ง initial pose ที่จุดเริ่ม (หุ่นวางบนเทป) จับเวลาตั้งแต่ Nav2 รับ goal จนได้ผล และบันทึกตำแหน่ง (AMCL) คำสั่ง ความเร็ว และระยะ LiDAR ที่ 20 Hz พารามิเตอร์ที่เหมือนกันทั้งสอง controller:'));
C.push(table([
  ['พารามิเตอร์', 'ค่า', 'หมายเหตุ'],
  ['ความเร็วสูงสุด v / ω', '0.15 m/s / 1.0 rad/s', 'เท่ากันทั้งสอง controller'],
  ['controller frequency', '20 Hz', 'MPPI model_dt = 0.05 s'],
  ['inflation radius / cost scaling', '0.20 m / 10', 'local + global costmap'],
  ['xy goal tolerance', '0.15 m', 'เดิม 0.10 m: DWB stall หน้า goal'],
  ['global costmap obstacle layer', 'เปิด', 'planner วางเส้นอ้อมด้วย (ข้อ 9)'],
  ['DWB', 'min_speed_xy 0.03, min_speed_theta 0.2', 'กันความเร็วต่ำกว่า deadband มอเตอร์'],
  ['MPPI ObstaclesCritic', 'margin 0.03, repulsion 0.5, critical 10', 'ให้ผ่านทาง 77 cm ได้'],
], [3000, 3000, 3026]));
C.push(gap());
C.push(para('ข้อมูลกรณีสิ่งกีดขวางนิ่งมี 3 ชุด ชุด DWB A (10 รอบ) ทดลองก่อนปรับพารามิเตอร์ โดยใช้ inflation 0.35 m, cost scaling 5, xy goal tolerance 0.10 m และยังไม่ได้กำหนด min_speed ของ DWB กล่องวางในขาแรกที่ x ประมาณ 0.9 m ชุด DWB B (5 รอบ) ใช้พารามิเตอร์ตามตารางข้างต้น แต่กล่องวางในขาที่สองใกล้ช่องคนเดิน ชุด MPPI (10 รอบ) ใช้พารามิเตอร์ตามตาราง กล่องวางในขาแรกที่ x ประมาณ 1.2 m ใกล้เคียงกับชุด DWB A ในรอบที่ 10 ของ MPPI มีการวางวัตถุเพิ่มในสนาม ข้อมูลทุกชุดนำมาแสดงทั้งหมด'));
C.push(para('การประมวลผลข้อมูล ค่าทั้งหมดในหัวข้อ 6–7 คำนวณจากไฟล์ที่บันทึกระหว่างการทดลองด้วยสคริปต์ tools/analyze.py และ tools/command_figs.py ใน repository โดยใช้ทุกรอบ รวมถึงรอบที่ไม่ถึงจุดหมาย มีการปรับข้อมูลเพียงกรณีเดียว คือ MPPI คนตัดหน้า รอบที่ 5 ช่วงแรก 0.5 s ตำแหน่งจาก AMCL ยังเป็นตำแหน่งจุดหมายของรอบก่อนแล้วจึงกระโดดมาที่จุดเริ่ม 5.5 m จึงตัดตัวอย่างก่อนการกระโดดออกเมื่อคำนวณระยะทาง เส้นทาง และเวลาหยุดนิ่ง ค่าที่ไม่ตัดคือระยะทาง 8.68 m (หลังตัด 4.77 m) ค่าความเร็วและคำสั่งไม่ได้รับผลจากการตัดนี้'));
C.push(para('ตัวชี้วัด: เวลารวม (t_total), เวลาในช่วงเส้นตรงขาที่สอง (t_straight), ระยะทางที่วิ่ง, ระยะ LiDAR ด้านหน้า (±30°) ที่ใกล้สุดขณะเคลื่อนที่ (min_front), จำนวนครั้งที่หยุด (> 0.5 s) และจำนวน recovery ของ Nav2 ในกรณีคนตัดหน้า โปรแกรมขึ้นคำว่า GO พร้อมเสียงเมื่อหุ่นวิ่งเข้าช่วงเส้นตรงได้ 1.0 m คนจึงเริ่มเดินข้ามช่องคนเดินในแนวตั้งฉาก ความเร็วคงที่ ไม่หยุด'));

// 6 results
C.push(img(`${P}/รูป+วิดีโอการทดลอง/S__37486616.jpg`, 1477, 1108, 360));
C.push(img(`${P}/รูป+วิดีโอการทดลอง/S__37486617.jpg`, 1108, 1477, 270));
C.push(caption('รูปที่ 6  สนามระหว่างการทดลอง (บน: มองจากปลายขาที่สอง, ล่าง: ช่วงเส้นตรงขาที่สอง)'));
C.push(para('รูปที่ 6 ด้านบนแสดงหุ่นที่จุดเริ่ม (มุมขวาด้านไกล) สิ่งกีดขวางในขาแรก และขวดใสในขาที่สอง ด้านล่างเป็นช่วงเส้นตรงที่ใช้วัดผล เทปสีดำบนพื้นใช้เป็นแนวอ้างอิงและตำแหน่งวางสิ่งกีดขวาง ส่วนช่องที่เปิดทั้งสองฝั่งคือช่องที่คนเดินตัดผ่านในแนวตั้งฉาก ขวดใสไม่เหมาะเป็นสิ่งกีดขวางเพราะแสงเลเซอร์ทะลุผ่าน (ดูหัวข้อ 9) วิดีโอการทดลองอยู่ใน repository ในโฟลเดอร์ รูป+วิดีโอการทดลอง'));
C.push(new Paragraph({ heading: HeadingLevel.HEADING_1, pageBreakBefore: true, children: [t('6. ผลการทดลอง (ข้อ 1.3, 1.4, 1.5)')] }));
C.push(table([
  ['กรณี', 'รอบ', 'สำเร็จ', 't_total [s]', 't_straight [s]', 'ระยะทาง [m]', 'min_front [m]', 'หยุดนิ่ง [s]', 'recov.'],
  ['DWB นิ่ง ชุด A', '10', '9/10', '60.9 ± 29.1', '31.4 ± 28.0', '5.26 ± 0.16', '0.16 ± 0.04', '5.2', '1.5'],
  ['DWB นิ่ง ชุด B', '5', '5/5', '38.9 ± 1.2', '19.1 ± 1.2', '4.80 ± 0.04', '0.22 ± 0.07', '1.6', '0.4'],
  ['MPPI นิ่ง', '10', '10/10', '39.5 ± 3.9', '15.9 ± 0.4', '4.97 ± 0.19', '0.30 ± 0.02', '2.5', '1.0'],
  ['DWB ตัดหน้า ขวา→ซ้าย', '5', '5/5', '36.7 ± 1.2', '17.1 ± 1.3', '4.79 ± 0.09', '0.34 ± 0.12', '0.0', '0.4'],
  ['MPPI ตัดหน้า ขวา→ซ้าย', '5', '5/5', '34.9 ± 1.7', '16.4 ± 0.6', '4.80 ± 0.03', '0.39 ± 0.01', '0.3', '0.6'],
], [2050, 500, 650, 1050, 1050, 1050, 1050, 800, 826], 1, { size: 24, left: false }));
C.push(caption('ตารางผล (ค่าเฉลี่ย ± SD ต่อรอบ) หยุดนิ่ง = เวลาที่ความเร็ว < 0.03 m/s ตลอดเส้นทาง (ไม่นับช่วงออกตัวและจอด) ชุด DWB A รวมรอบที่ 2 (110 s) และ 9 (หมดเวลา 121 s) ซึ่งหุ่นstall อยู่หน้า goal ถ้าไม่นับสองรอบนี้ t_total = 47.3 ± 4.8 s และ t_straight = 18.1 ± 0.7 s ไฟล์ข้อมูล: results/*/summary.csv, run_XX.csv'));
C.push(img(`${P}/report/figures/paths_static.png`, 2475, 690));
C.push(caption('รูปที่ 7  เส้นทางทุกรอบ กรณีสิ่งกีดขวางนิ่ง'));
C.push(para('รูปที่ 7 แสดงเส้นทางของหุ่นจาก AMCL หนึ่งเส้นต่อหนึ่งรอบ จุดสีน้ำเงินคือจุดเริ่มและดาวสีแดงคือจุดหมาย ในชุด DWB A กล่องอยู่ในขาแรก หุ่นหลบได้ทั้งทางซ้ายและทางขวาของกล่อง และหลายรอบoscillate ก่อนจะเลือกฝั่ง ในชุด DWB B กล่องอยู่ในขาที่สองใกล้ช่องคนเดิน เส้นทางช่วงนั้นoscillate และแต่ละรอบไม่ซ้ำกัน ในชุด MPPI กล่องอยู่ในขาแรก หุ่นหลบเป็นรูปตัว S ไปทางเดียวกันทุกรอบและเส้นทางเกือบทับกัน ยกเว้นรอบที่ 10 ที่มีวัตถุวางเพิ่ม หุ่นจึงอ้อมไปอีกเส้นทางหนึ่ง'));

C.push(img(`${P}/report/figures/paths_cross.png`, 1650, 690));
C.push(caption('รูปที่ 8  เส้นทางทุกรอบ กรณีคนเดินตัดหน้าจากขวาไปซ้าย'));
C.push(para('ในรูปที่ 8 สามเหลี่ยมสีดำคือตำแหน่งที่ขึ้นสัญญาณให้คนเริ่มเดิน เส้นทางของทั้งสอง controller ค่อนข้างตรงเพราะในเกือบทุกรอบคนเดินผ่านไปก่อนหุ่นจะมาถึง DWB มีการoscillate เล็กน้อยบริเวณช่องคนเดิน และมี 1 รอบที่เบี่ยงไปทางซ้ายก่อนถึงจุดหมาย ส่วน MPPI วิ่งค่อนไปด้านในเช่นเดียวกับกรณีสิ่งกีดขวางนิ่ง'));

C.push(img(`${P}/report/figures/speed.png`, 2100, 900));
C.push(caption('รูปที่ 9  ความเร็วเดินหน้า (เฉลี่ยเคลื่อนที่ 0.5 s) เทียบกับระยะทางที่วิ่ง'));
C.push(para('ในรูปที่ 9 แกนนอนคือระยะทางที่หุ่นวิ่งไปแล้วนับจากจุดเริ่ม (โค้งอยู่ที่ประมาณ 2.4 m) และแถบสีเหลืองคือช่วงช่องคนเดินโดยประมาณ ความเร็วปกติอยู่ที่ประมาณ 0.14 m/s ช่วงที่กราฟลดลงถึง 0 คือหุ่นหยุด ชุด DWB A หยุดหลายครั้งบริเวณกล่องที่ระยะ 0.7–1.3 m และบางรอบหยุดนาน ชุด DWB B หยุดในช่วงแถบเหลืองซึ่งเป็นตำแหน่งกล่อง และเร่งความเร็วกลับไม่สม่ำเสมอ MPPI หยุดที่ระยะประมาณ 1 m ซึ่งเป็นตำแหน่งกล่อง หลังจากนั้นวิ่งด้วยความเร็วคงที่ ในกรณีคนเดินตัดหน้า ความเร็วลดลงเพียงเล็กน้อยในช่วงแถบเหลือง'));

C.push(img(`${P}/report/figures/times.png`, 1800, 630));
C.push(caption('รูปที่ 10  เวลารวมและเวลาในช่วงเส้นตรงของแต่ละรอบ'));
C.push(para('ในรูปที่ 10 แต่ละจุดคือหนึ่งรอบและขีดสีดำคือค่าเฉลี่ย ชุด DWB A มีสองรอบที่ใช้เวลามากกว่า 100 s เพราะหุ่นstall อยู่หน้า goal (หัวข้อ 9) ค่าเฉลี่ยของชุดนี้จึงสูง รอบที่เหลืออยู่ในช่วง 42–56 s เวลารวมของชุดอื่นอยู่ในช่วง 34–46 s ส่วนเวลาในช่วงเส้นตรง MPPI มีค่าต่ำกว่าและกระจายน้อยกว่า DWB ในทุกกรณี'));


// 7 discussion
C.push(h1('7. อภิปรายพฤติกรรม'));
C.push(h2('7.1 สิ่งกีดขวางนิ่ง'));
C.push(para('การเปรียบเทียบหลักใช้ชุด DWB A กับ MPPI เพราะกล่องอยู่ในขาแรกตำแหน่งใกล้เคียงกัน แม้พารามิเตอร์ costmap จะต่างกัน ส่วนชุด DWB B ใช้พารามิเตอร์เดียวกับ MPPI แต่กล่องอยู่คนละตำแหน่ง'));
C.push(para([t('ด้านเส้นทางการหลบ MPPI หลบเป็นตัว S ไปทางเดียวกันทุกรอบ ขณะที่ DWB ทั้งสองชุดoscillate ซ้ายขวาก่อนผ่านสิ่งกีดขวาง และชุด A เลือกหลบทั้งทางซ้ายและทางขวาสลับกันในแต่ละรอบ (รูปที่ 7)')]));
C.push(para([t('ด้านความเร็ว ทุกชุดชะลอจนเกือบหยุดเมื่ออยู่หน้ากล่อง เวลาหยุดนิ่งเฉลี่ยต่อรอบคือ DWB A 5.2 s, DWB B 1.6 s และ MPPI 2.5 s หลังผ่านกล่องแล้ว MPPI กลับมาวิ่งความเร็วคงที่ ส่วน DWB ชะลอเป็นช่วงๆ ตลอดบริเวณใกล้สิ่งกีดขวาง (รูปที่ 9)')]));
C.push(para([t('ด้านระยะปลอดภัย MPPI รักษาระยะห่างจากสิ่งกีดขวางได้มากที่สุดและสม่ำเสมอที่สุด (0.30 ± 0.02 m) DWB A เข้าใกล้ที่สุด (0.16 ± 0.04 m) และ DWB B อยู่ระหว่างกลาง (0.22 ± 0.07 m)')]));
C.push(para([t('ด้านเวลา DWB A ใช้เวลาเฉลี่ย 47.3 ± 4.8 s เมื่อไม่นับสองรอบที่stall หน้า goal ส่วน DWB B และ MPPI ใช้เวลาใกล้กัน (38.9 และ 39.5 s) ความต่างระหว่าง DWB A กับชุดอื่นส่วนหนึ่งมาจาก inflation ที่ใหญ่กว่า ทำให้ช่องผ่านกล่องแคบลงและหุ่นหยุดนานขึ้น ในช่วงเส้นตรง MPPI ใช้เวลาน้อยที่สุดและสม่ำเสมอที่สุด (15.9 ± 0.4 s)')]));
C.push(para([t('ชุด DWB A มีปัญหาหุ่นstall หน้า goal 2 รอบ เพราะ DWB เลือกความเร็ว 0.008 m/s ซึ่งต่ำกว่าที่มอเตอร์จะเคลื่อนที่ได้ และรอบที่ 9 ใช้ขวดใสเป็นสิ่งกีดขวางซึ่ง LiDAR มองเห็นไม่ชัด หลังพบปัญหาจึงปรับ goal tolerance และ min_speed ก่อนเก็บชุด B')]));
C.push(h2('7.2 คนเดินตัดหน้า (ขวา→ซ้าย)'));
C.push(para([t('ทั้งสอง controller ถึงจุดหมายครบ MPPI ใช้เวลาน้อยกว่าเล็กน้อย (34.9 เทียบกับ 36.7 s) DWB รอบ 2 ชะลอเหลือต่ำกว่า 0.05 m/s นาน 1.7 s และเข้าใกล้คนถึง 0.15 m ส่วน MPPI ชะลอเพียงเล็กน้อยในช่วงช่องคนเดิน')]));
C.push(para([t('ช่วงเวลาตั้งแต่ขึ้นสัญญาณให้คนเดินจนหุ่นถึงกลางช่องคนเดินคือ 4.5–6.4 s (9 รอบ ไม่นับ MPPI รอบที่ 5 ซึ่งสัญญาณขึ้นตั้งแต่เริ่มวิ่ง เพราะตำแหน่งเริ่มยังไม่อัปเดต) แต่คนข้ามช่องใช้ประมาณ 2 s คนจึงข้ามพ้นก่อนหุ่นมาถึงในเกือบทุกรอบ (min_front ในช่วงนั้น 0.38–0.54 m) ความต่างของ controller ในกรณีนี้จึงเห็นได้น้อย')]));
C.push(para([t('ในทางกว้าง 77 cm ไม่มีที่ให้อ้อมคน พฤติกรรมที่คาดได้ของทั้งสองตัวคือชะลอหรือหยุดรอ ซึ่งต่างจากการหลบสิ่งกีดขวางนิ่งที่ยังมีช่องข้าง')]));
C.push(h2('7.3 ข้อสังเกตอื่น'));
C.push(para([t('ในขาที่สอง MPPI วิ่งเยื้องไปด้านในโค้ง 13–16 cm ใน 9 จาก 10 รอบ (รอบที่ 10 ซึ่งมีวัตถุวางเพิ่ม 7 cm) น่าจะเพราะหลังลด inflation เหลือ 0.20 m กลางทางไม่มี cost global path จึงชิดด้านใน และ MPPI ตามเส้นนั้นได้แนบกว่า')]));
C.push(para([t('หุ่นไม่ได้วิ่งเบี้ยว โดยทิศที่วิ่งจริงต่างจากทิศที่ AMCL ประมาณ (median) อยู่ระหว่าง −0.3° ถึง −0.8° ในทุกชุดข้อมูล แสดงว่าการชดเชย LiDAR 1.8° และ PID ใช้ได้')]));

// 8 limitations
C.push(h2('7.4 ความเร็วและความนุ่มนวลของคำสั่งเทียบกับทฤษฎี'));
C.push(para('ค่าในตารางคำนวณจากคำสั่ง /cmd_vel ที่บันทึกทุก 0.05 s ทุกรอบ (หลังผ่าน velocity smoother และ PID) ความเร็วที่กำหนดไว้คือ v ไม่เกิน 0.15 m/s และ ω ไม่เกิน 1.0 rad/s'));
C.push(table([
  ['ชุด', 'v สูงสุด [m/s]', 'v median [m/s]', 'v ต่ำสุด > 0 [m/s]', 'จำนวนค่า v ที่ต่างกัน', '|ω| สูงสุด [rad/s]', 'อัตราเปลี่ยน ω p95 [rad/s²]', 'อัตราเปลี่ยน v p95 [m/s²]', 'ω กลับทิศ [ครั้ง/s]'],
  ['DWB นิ่ง A', '0.150', '0.134', '0.0026', '57', '1.30', '3.82', '0.63', '0.35'],
  ['DWB นิ่ง B', '0.150', '0.142', '0.0079', '41', '1.30', '3.53', '0.48', '0.26'],
  ['MPPI นิ่ง', '0.158', '0.150', '0.0011', '939', '0.92', '1.82', '0.16', '0.04'],
  ['DWB ตัดหน้า', '0.156', '0.149', '0.0016', '196', '1.14', '2.61', '0.47', '0.14'],
  ['MPPI ตัดหน้า', '0.156', '0.150', '0.0021', '312', '0.88', '1.41', '0.06', '0.01'],
], [1500, 900, 900, 1000, 1050, 950, 1000, 900, 826], 1, { size: 22, left: false }));
C.push(caption('ตาราง ความเร็วและความนุ่มนวลของคำสั่ง (ω กลับทิศ = นับเมื่อ ω เปลี่ยนเครื่องหมายโดยมีขนาดมากกว่า 0.05 rad/s ทั้งสองฝั่ง)'));
C.push(img(`${P}/report/figures/commands.png`, 1950, 630));
C.push(caption('รูปที่ 11  ซ้าย: การกระจายของความเร็ว v ที่สั่งทุกรอบ (เส้นประคือตาราง sample ของ DWB) ขวา: คำสั่ง ω ระหว่างหนึ่งรอบของแต่ละ controller'));
C.push(para('ผลสอดคล้องกับหลักการในหัวข้อ 4 ดังนี้ ประการแรก DWB เลือกคำสั่งจากตาราง (v, ω) ที่แบ่งไว้คงที่ จาก rosbag ที่บันทึกคำสั่งของ DWB ก่อนผ่าน velocity smoother (/cmd_vel_nav) ค่า v ทุกค่าเป็นจำนวนเต็มเท่าของ 0.0079 m/s (0.15/19) มีไม่เกิน 19 ค่า และ ω มีไม่เกิน 41 ค่า ตรงกับ vx_samples = 20 และ vtheta_samples = 40 ในรูปที่ 11 ด้านซ้ายจึงเห็นความเร็วของ DWB รวมตัวเป็นแท่งตามเส้นประ ส่วน MPPI ซึ่งเฉลี่ยถ่วงน้ำหนักจากหลายเส้นทางได้ความเร็วกระจายต่อเนื่อง มีค่าที่ต่างกัน 939 ค่า'));
C.push(para('ประการที่สอง MPPI ให้คำสั่งที่นุ่มนวลกว่า อัตราการเปลี่ยน ω ที่ percentile 95 ของ MPPI อยู่ที่ 1.4–1.8 rad/s² ขณะที่ DWB อยู่ที่ 2.6–3.8 rad/s² และอัตราการเปลี่ยน v ของ MPPI ต่ำกว่าประมาณ 3–8 เท่า ประการที่สาม DWB มี oscillation มากกว่า ω ของ DWB กลับทิศ 0.14–0.35 ครั้งต่อวินาที เทียบกับ MPPI 0.01–0.04 ครั้งต่อวินาที เห็นได้ในรูปที่ 11 ด้านขวา คำสั่งของ DWB เปลี่ยนขึ้นลงถี่ตลอดการวิ่ง ส่วนของ MPPI เป็นช่วงโค้งกว้างตอนหลบกล่อง (ประมาณวินาทีที่ 4–17) แล้วจึงนิ่ง ประการที่สี่ MPPI ใช้ความเร็วเต็มที่ได้มากกว่า (median 0.150 m/s เทียบกับ 0.134–0.149 m/s ของ DWB)'));
C.push(para('ข้อสังเกตเพิ่มเติม ความเร็วสูงสุดของ MPPI (0.158 m/s) เกินค่าที่กำหนดเล็กน้อย เพราะข้อจำกัดความเร็วใน MPPI ใช้ ConstraintCritic ลงโทษเส้นทางที่เกินแทนการตัดค่าโดยตรง ค่า ω ของ DWB ที่สูงถึง 1.30 rad/s เป็นค่าหลังผ่าน PID ซึ่งบวกเพิ่มได้ไม่เกิน 0.3 rad/s ส่วนค่าที่ DWB สั่งเองไม่เกิน 1.0 rad/s ความเร็วต่ำสุดของ DWB ชุด B คือ 0.0079 m/s ซึ่งเป็นขั้นที่เล็กที่สุดของตาราง และเป็นสาเหตุที่หุ่น stall หน้า goal ในชุด A นอกจากนี้ความเร็วที่วัดจาก odometry (percentile 99 อยู่ที่ 0.21–0.23 m/s) สูงกว่าค่าที่สั่ง เพราะ noise ของ encoder จึงใช้ค่าคำสั่งในการวิเคราะห์ ข้อจำกัดของการวิเคราะห์ส่วนนี้คือคำสั่งดิบของ MPPI ก่อนผ่าน velocity smoother ยังไม่ได้บันทึกใน rosbag'));
C.push(h1('8. ข้อจำกัดของผล'));
C.push(bullet('กรณีสิ่งกีดขวางนิ่ง DWB ชุด A และ MPPI ทดลองครบ 10 รอบ แต่พารามิเตอร์ costmap และ goal tolerance ต่างกัน ชุด DWB B ใช้พารามิเตอร์เดียวกับ MPPI แต่มี 5 รอบและกล่องอยู่คนละตำแหน่ง'));
C.push(bullet('MPPI รอบที่ 10 มีวัตถุวางเพิ่มในสนาม ซึ่งรวมอยู่ในค่าเฉลี่ย'));
C.push(bullet('กรณีคนเดินตัดหน้าทดลอง 5 รอบต่อ controller น้อยกว่าที่โจทย์กำหนด (10)'));
C.push(bullet('ยังไม่ได้ทดสอบคนเดินจากซ้ายไปขวา'));
C.push(bullet('จังหวะสัญญาณให้คนเดินเร็วเกินไปสำหรับกรณีคนตัดหน้า (ควรใช้ cue_along ประมาณ 1.3 m)'));
C.push(bullet('WiFi ผ่าน hotspot มือถือ: บางช่วงข้อมูล /odom มาช้า 1.4–2.7 s หรือ disconnect รอบที่เกิดปัญหาถูกตัดออก และ runner ปรับให้ไม่เริ่มรอบเมื่อข้อมูลช้า'));


// 9 problems
C.push(h1('9. ปัญหาที่พบและการแก้ไข'));
C.push(table([
  ['ปัญหา', 'สาเหตุ', 'การแก้ไข'],
  ['หุ่นหมุนเองตอนเก็บแผนที่', 'ภาพจากกล้องทำให้เกิด WiFi congestion, latency 2–3 s, PID overshoot', 'ปิดกล้อง, ปิด PID ตอนเก็บแผนที่, จำกัดแรงแก้ PID'],
  ['DWB stall ห่าง goal ~11 cm', 'DWB สั่ง 0.008 m/s ต่ำกว่า deadband มอเตอร์', 'goal tolerance 0.15, min_speed_xy 0.03'],
  ['ขวดใสเป็นสิ่งกีดขวางไม่ได้', 'เลเซอร์ทะลุวัตถุใส หุ่นดันขวด', 'ใช้วัตถุทึบแสง'],
  ['MPPI ไม่ผ่านกล่องในทาง 77 cm', 'ObstaclesCritic margin 0.10 m ใหญ่กว่าช่องที่เหลือ', 'inflation 0.20, MPPI margin 0.03'],
  ['LiDAR หยุดหมุน / หุ่น disconnect', 'แบตอ่อน, bringup hang', 'รีสตาร์ท bringup, เปลี่ยนแบต'],
  ['Nav2 บอกถึง goal ทั้งที่ไม่ขยับ', '/odom มาช้า 2 s ผ่าน hotspot', 'ตัดรอบทิ้ง, runner เช็กความช้าก่อนเริ่ม'],
], [2700, 3200, 3126]));
C.push(gap());
C.push(para('รายละเอียดและหลักฐานของแต่ละปัญหา (ไฟล์ bag/CSV ที่เกี่ยวข้อง) อยู่ใน docs/PROBLEMS.md'));

// 10 conclusion
C.push(h1('10. สรุป'));
C.push(para('ในกรณีสิ่งกีดขวางนิ่ง MPPI ถึงจุดหมายครบ 10/10 รอบ DWB ชุด A ถึง 9/10 รอบ และชุด B ถึงครบ 5/5 รอบ ด้านพฤติกรรม DWB เข้าใกล้สิ่งกีดขวางมากกว่า oscillate และชะลอเป็นช่วงๆ และเส้นทางแต่ละรอบไม่ซ้ำกัน ส่วน MPPI ให้เส้นทางหลบที่นุ่มนวล ทำซ้ำได้ และรักษาระยะห่างได้มากกว่า เวลาในช่วงเส้นตรงจึงสั้นและสม่ำเสมอกว่า แต่บางรอบหยุดอยู่หน้าช่องแคบนาน และต้องปรับ ObstaclesCritic ให้เหมาะกับขนาดพื้นที่ ไม่เช่นนั้นจะไม่เคลื่อนที่ผ่านช่องแคบเลย ในกรณีคนเดินตัดหน้า ทั้งสองตัวทำงานแบบ reactive คือชะลอหรือหยุดรอ เพราะไม่ได้ทำนายการเคลื่อนที่ของคน และจากผลที่ได้ MPPI ใช้เวลาน้อยกว่าเล็กน้อย'));

const doc = new Document({
  styles: {
    default: { document: { run: { font: FONT, size: 32 } } },
    paragraphStyles: [
      { id: 'Title', name: 'Title', basedOn: 'Normal', next: 'Normal', quickFormat: true,
        run: { font: FONT, size: 48, bold: true }, paragraph: { spacing: { before: 0, after: 80 }, keepNext: true } },
      { id: 'Heading1', name: 'Heading 1', basedOn: 'Normal', next: 'Normal', quickFormat: true,
        run: { font: FONT, size: 38, bold: true, color: '1F3864' }, paragraph: { spacing: { before: 280, after: 100 }, keepNext: true, outlineLevel: 0 } },
      { id: 'Heading2', name: 'Heading 2', basedOn: 'Normal', next: 'Normal', quickFormat: true,
        run: { font: FONT, size: 34, bold: true }, paragraph: { spacing: { before: 180, after: 80 }, keepNext: true, outlineLevel: 1 } },
    ],
  },
  numbering: { config: [
    { reference: 'bul', levels: [
      { level: 0, format: LevelFormat.BULLET, text: '•', alignment: AlignmentType.LEFT, style: { paragraph: { indent: { left: 540, hanging: 270 } } } },
      { level: 1, format: LevelFormat.BULLET, text: '–', alignment: AlignmentType.LEFT, style: { paragraph: { indent: { left: 1080, hanging: 270 } } } },
    ] },
    { reference: 'num', levels: [
      { level: 0, format: LevelFormat.DECIMAL, text: '%1.', alignment: AlignmentType.LEFT, style: { paragraph: { indent: { left: 540, hanging: 270 } } } },
    ] },
  ] },
  sections: [{
    properties: { page: { size: { width: 11906, height: 16838 }, margin: { top: 1440, bottom: 1440, left: 1440, right: 1440 } } },
    footers: { default: new Footer({ children: [new Paragraph({ alignment: AlignmentType.CENTER,
      children: [t('FRA503(AMR) Assignment 10   หน้า ', { size: 24 }), new TextRun({ children: [PageNumber.CURRENT], font: FONT, size: 24 })] })] }) },
    children: C,
  }],
});

Packer.toBuffer(doc).then((buf) => { fs.writeFileSync(OUT, buf); console.log('wrote', OUT); });
