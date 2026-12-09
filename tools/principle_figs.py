#!/usr/bin/env python3
"""principle_figs.py — figures that explain HOW each part works (for the report + cheat sheet).

  python3 tools/principle_figs.py   -> report/figures/principle_*.png

All numbers come from the real configuration (config/fusion.yaml, localization.yaml,
control.yaml, nav2/fusion_layer.yaml); nothing is measured data except where stated.
Text in the figures is English (report convention).
"""
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import FancyBboxPatch, Polygon, Rectangle, Circle  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'report', 'figures')
BLUE, ORANGE, GREEN, GREY, RED = '#1f6fd1', '#e8730c', '#16805a', '#777777', '#c62828'
H_CAM = 0.12          # cam_z [m]
F_PX = 266.0          # focal length [px] from hfov 48.5 deg on the 240 px wide rotated image
plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False})


def save(fig, name):
    p = os.path.join(OUT, name)
    fig.savefig(p, dpi=170, bbox_inches='tight')
    plt.close(fig)
    print('wrote', os.path.relpath(p))


def box(ax, x, y, w, h, text, fc='#eef3fb', ec='#333', fs=9.5, bold=False):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.02', fc=fc, ec=ec, lw=1.2))
    ax.text(x + w / 2, y + h / 2, text, ha='center', va='center', fontsize=fs,
            fontweight='bold' if bold else 'normal')


def arrow(ax, x1, y1, x2, y2, text='', color='#333', dy=0.13, fs=8.5):
    ax.annotate('', xy=(x2, y2), xytext=(x1, y1),
                arrowprops=dict(arrowstyle='->', lw=1.4, color=color))
    if text:
        ax.text((x1 + x2) / 2, (y1 + y2) / 2 + dy, text, ha='center', fontsize=fs, color=color)


# ── 1. ground-plane ranging ────────────────────────────────────────────────────
def ground_plane():
    fig, (a, b, c) = plt.subplots(1, 3, figsize=(15, 4.3), gridspec_kw=dict(width_ratios=[1.5, 0.8, 1.1]))
    d = 1.20
    # (a) side view
    a.plot([-0.1, 1.6], [0, 0], color='#555', lw=2)
    a.add_patch(Rectangle((-0.06, 0), 0.12, 0.10, fc='#ccc', ec='#555'))
    a.plot(0, H_CAM, 'o', color='k', ms=9)
    a.text(-0.02, H_CAM + 0.025, 'camera', ha='center', fontsize=9)
    a.plot([0, 1.55], [H_CAM, H_CAM], '--', color=GREY, lw=1)
    a.text(1.5, H_CAM + 0.008, 'optical axis\n(image centre)', fontsize=8, color=GREY, ha='right', va='bottom')
    a.plot([0, d], [H_CAM, 0], color=ORANGE, lw=2)
    a.add_patch(Rectangle((d - 0.035, 0), 0.07, 0.22, fc='#d8ecff', ec=BLUE, alpha=0.8))
    a.text(d, 0.235, 'clear bottle', ha='center', fontsize=9, color=BLUE)
    a.annotate('', xy=(0.0, -0.025), xytext=(d, -0.025), arrowprops=dict(arrowstyle='<->', color='k'))
    a.text(d / 2, -0.05, f'd = {d:.2f} m  (unknown)', ha='center', va='top', fontsize=10)
    a.annotate('', xy=(-0.09, 0), xytext=(-0.09, H_CAM), arrowprops=dict(arrowstyle='<->', color='k'))
    a.text(-0.1, H_CAM / 2, f'h = {H_CAM:.2f} m\n(measured)', ha='right', va='center', fontsize=9)
    th = math.degrees(math.atan(H_CAM / d))
    a.text(0.30, 0.108, f'θ = {th:.1f}°', color=ORANGE, fontsize=9.5, va='center')
    a.text(0.40, 0.022, 'ray through the bottom edge\nof the YOLO box', color=ORANGE, fontsize=8.5)
    a.set_xlim(-0.35, 1.65); a.set_ylim(-0.11, 0.30); a.axis('off')
    a.set_title('(a) Side view (height stretched): object stands on the floor', fontsize=11)
    # (b) image
    dv = F_PX * H_CAM / d
    b.add_patch(Rectangle((0, 0), 240, 320, fc='#f6f6f6', ec='k'))
    b.plot([0, 240], [160, 160], '--', color=GREY, lw=1)
    b.text(236, 156, 'centre row  cy', ha='right', fontsize=8, color=GREY)
    yb = 160 + dv
    b.add_patch(Rectangle((105, yb - 55), 30, 55, fc='none', ec='#d4a000', lw=2))
    b.text(120, yb - 60, 'YOLO box', ha='center', fontsize=8.5, color='#a07800')
    b.plot(120, yb, 'o', color=ORANGE)
    b.annotate('', xy=(200, 160), xytext=(200, yb), arrowprops=dict(arrowstyle='<->', color=ORANGE))
    b.text(205, (160 + yb) / 2, f'Δv = {dv:.0f} px', color=ORANGE, va='center', fontsize=9)
    b.set_xlim(-5, 250); b.set_ylim(325, -5); b.set_aspect('equal'); b.axis('off')
    b.set_title('(b) Camera image (240×320)', fontsize=11)
    # (c) formula + sensitivity
    px = np.linspace(-15, 15, 61)
    for dd, col in ((0.6, GREEN), (1.2, BLUE), (2.0, RED)):
        dv0 = F_PX * H_CAM / dd
        est = F_PX * H_CAM / np.clip(dv0 + px, 1, None)
        c.plot(px, (est - dd) * 100, color=col, lw=2, label=f'object at {dd:.1f} m (Δv = {dv0:.0f} px)')
    c.axhline(0, color='k', lw=0.8)
    c.set_xlabel('error of the box bottom edge [px]  (+ = lower in the image)')
    c.set_ylabel('range error [cm]')
    c.set_ylim(-100, 150)
    c.legend(fontsize=8.5, loc='upper right')
    c.set_title('(c) d = h·f / Δv  —  sensitive to pixels', fontsize=11)
    c.text(-14.5, -92, f'h = {H_CAM} m, f ≈ {F_PX:.0f} px\nfar objects: few px → large error',
           fontsize=8.5, color='#333')
    fig.tight_layout()
    save(fig, 'principle_ground_plane.png')


# ── 2. fusion of one detection (top view) ──────────────────────────────────────
def fusion_steps():
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.6))
    hf = math.radians(48.5 / 2)

    def scene(ax, title):
        ax.add_patch(Polygon([[0, 0], [2.6 * math.cos(hf), 2.6 * math.sin(hf)],
                              [2.6 * math.cos(hf), -2.6 * math.sin(hf)]], fc='#fff6c8', ec='none'))
        ax.plot([-0.1, 2.6], [0.4, 0.4], color='#555', lw=3)
        ax.plot([-0.1, 2.6], [-0.4, -0.4], color='#555', lw=3)
        ax.plot([2.55, 2.55], [-0.4, 0.4], color='#555', lw=3)
        ax.add_patch(Circle((0, 0), 0.1, fc='#bbb', ec='k'))
        ax.annotate('', xy=(0.25, 0), xytext=(0.0, 0), arrowprops=dict(arrowstyle='->', lw=1.5))
        ax.set_xlim(-0.2, 2.7); ax.set_ylim(-0.75, 0.75); ax.set_aspect('equal')
        ax.set_xticks([0, 1, 2]); ax.set_yticks([]); ax.set_xlabel('x [m] (robot forward)')
        ax.set_title(title, fontsize=10.5)

    bx = 1.2
    # (a) clear bottle: lidar passes through to the end wall
    a = axs[0]
    scene(a, '(a) Clear bottle: LiDAR shoots THROUGH it')
    a.add_patch(Circle((bx, 0), 0.04, fc='#d8ecff', ec=BLUE, lw=1.5))
    for ang in np.radians(np.linspace(-6, 6, 9)):
        a.plot([0, 2.55], [0, 2.55 * math.tan(ang)], color=RED, lw=0.6, alpha=0.6)
        a.plot(2.55, 2.55 * math.tan(ang), '.', color=RED)
    a.text(2.5, 0.48, 'LiDAR hits = end wall\n(≈ 2.5 m, not 1.2 m)', ha='right', fontsize=8.5, color=RED)
    a.text(bx, -0.18, 'bottle 1.2 m', ha='center', fontsize=8.5, color=BLUE)
    a.text(0.1, 0.6, 'yellow = camera view 48.5°', fontsize=8, color='#a07800')
    # (b) decision
    b = axs[1]
    scene(b, '(b) fusion_node: reject background, use camera range')
    b.add_patch(Circle((bx, 0), 0.04, fc='#d8ecff', ec=BLUE, lw=1.5))
    gp = bx - 0.04
    b.axvspan(0, gp + max(0.30, 0.30 * gp), color='#dff3e8', alpha=0.7)
    b.text(0.75, -0.62, 'keep LiDAR points < gp_d + max(0.30, 0.30·gp_d)', fontsize=8, color=GREEN, ha='center')
    for ang in np.radians(np.linspace(-6, 6, 9)):
        b.plot(2.55, 2.55 * math.tan(ang), 'x', color=GREY)
    b.text(2.5, 0.48, 'wall points rejected\n(< 3 points left)', ha='right', fontsize=8.5, color=GREY)
    b.plot([0, gp], [0, 0], color=ORANGE, lw=2)
    b.plot(gp, 0, 'o', color=ORANGE)
    b.text(gp, 0.12, 'ground-plane\nrange gp_d', ha='center', fontsize=8.5, color=ORANGE)
    # (c) virtual scan + costmap
    c = axs[2]
    scene(c, '(c) Virtual LaserScan /fusion/scan → fusion_layer')
    r = 0.04
    c.add_patch(Circle((bx, 0), r, fc=ORANGE, ec=ORANGE, alpha=0.7))
    half = math.asin(r / bx)
    for ang in np.linspace(-hf, hf, 41):
        if abs(ang) <= half + 0.004:
            c.plot([0, bx - r], [0, (bx - r) * math.tan(ang)], color=ORANGE, lw=1)
        else:
            c.plot([0, 2.3 * math.cos(ang)], [0, 2.3 * math.sin(ang)], color='#9ec5f0', lw=0.5, ls=':')
    c.text(1.25, 0.15, 'range = d − r\n(object blocks ±asin(r/d))', fontsize=8.5, color=ORANGE)
    c.text(2.2, -0.68, 'other angles = +inf → clear old marks', fontsize=8, color=BLUE, ha='right')
    c.text(0.05, 0.55, 'radius: bottle 0.04 m, person 0.20+0.25 m', fontsize=8)
    fig.tight_layout()
    save(fig, 'principle_fusion.png')


# ── 3. EKF ─────────────────────────────────────────────────────────────────────
def ekf():
    fig, (a, b) = plt.subplots(1, 2, figsize=(14, 4.4), gridspec_kw=dict(width_ratios=[1.25, 1]))
    a.set_xlim(0, 10); a.set_ylim(0, 5.3); a.axis('off')
    box(a, 0.2, 3.3, 2.6, 1.2, 'State\n[x, y, θ, v, ω]\n+ uncertainty P', '#eef3fb', bold=True)
    box(a, 3.7, 3.3, 2.7, 1.2, '1) PREDICT (50 Hz)\nunicycle model\nx+=v·cosθ·dt, θ+=ω·dt\nP grows (Q)', '#fff4e0')
    box(a, 7.2, 3.3, 2.6, 1.2, '2) UPDATE\nK = P / (P + R)\nstate += K·(z − ẑ)\nP shrinks', '#e6f4ea')
    arrow(a, 2.8, 3.9, 3.7, 3.9)
    arrow(a, 6.4, 3.9, 7.2, 3.9)
    a.annotate('', xy=(5.05, 4.5), xytext=(8.5, 4.5), arrowprops=dict(arrowstyle='->', lw=1.3,
               connectionstyle='arc3,rad=0.45', color='#333'))
    a.text(6.8, 4.98, 'repeat every 20 ms', ha='center', fontsize=9)
    box(a, 0.2, 0.4, 2.9, 1.1, 'wheel encoders /odom_pc\nv (σ 0.02 m/s)\nω (σ 0.10 rad/s: slips)', '#f2f2f2', fs=9)
    box(a, 3.6, 0.4, 2.9, 1.1, 'gyro /imu\nω (σ 0.02 rad/s)\n→ trusted more', '#f2f2f2', fs=9)
    box(a, 7.0, 0.4, 2.8, 1.1, 'output /ekf/odom\nused by the PID\n(measured ω)', '#e8f0fe', fs=9)
    arrow(a, 1.65, 1.5, 7.6, 3.3, color=GREY)
    arrow(a, 5.05, 1.5, 8.0, 3.3, color=GREY)
    arrow(a, 8.6, 3.3, 8.4, 1.5, color=BLUE)
    a.set_title('(a) Extended Kalman Filter loop (ekf_node, config/localization.yaml)', fontsize=11)
    # (b) weighting two measurements of omega
    w = np.linspace(-0.4, 0.4, 600)
    def g(m, s):
        return np.exp(-0.5 * ((w - m) / s) ** 2) / (s * math.sqrt(2 * math.pi))
    mw, sw = 0.12, 0.10
    mg, sg = 0.20, 0.02
    sf = 1 / math.sqrt(1 / sw ** 2 + 1 / sg ** 2)
    mf = sf ** 2 * (mw / sw ** 2 + mg / sg ** 2)
    b.plot(w, g(mw, sw), color=GREY, lw=2, label=f'wheels ω = {mw:.2f}, σ {sw}')
    b.plot(w, g(mg, sg), color=GREEN, lw=2, label=f'gyro ω = {mg:.2f}, σ {sg}')
    b.plot(w, g(mf, sf), color=BLUE, lw=2.5, ls='--', label=f'fused ω = {mf:.3f}, σ {sf:.3f}')
    b.set_xlabel('yaw rate ω [rad/s]'); b.set_yticks([])
    b.legend(fontsize=8.5, loc='upper left')
    b.set_title('(b) Example: fusion weights each sensor by 1/σ²\n(fused value lands near the gyro)', fontsize=11)
    fig.tight_layout()
    save(fig, 'principle_ekf.png')


# ── 4. PID (RATE mode) ─────────────────────────────────────────────────────────
def pid():
    fig, (a, b) = plt.subplots(1, 2, figsize=(14, 4.2), gridspec_kw=dict(width_ratios=[1.3, 1]))
    a.set_xlim(0, 11); a.set_ylim(-0.6, 4.6); a.axis('off')
    box(a, 0.1, 2.5, 1.8, 1.0, 'Nav2 (MPPI)\n/cmd_vel_auto\nω_ref', '#eef3fb', fs=9)
    a.add_patch(Circle((2.9, 3.0), 0.25, fc='white', ec='k'))
    a.text(2.9, 3.0, 'Σ', ha='center', va='center', fontsize=12)
    a.text(2.55, 3.35, '+', fontsize=11); a.text(2.95, 2.45, '−', fontsize=12)
    box(a, 3.7, 2.5, 2.0, 1.0, 'PID\nkp 0.5, ki 1.0, kd 0\nclamp ±0.3 rad/s', '#fff4e0', fs=9)
    a.add_patch(Circle((6.6, 3.0), 0.25, fc='white', ec='k'))
    a.text(6.6, 3.0, 'Σ', ha='center', va='center', fontsize=12)
    box(a, 7.4, 2.5, 1.6, 1.0, 'robot\n/cmd_vel', '#e6f4ea', fs=9)
    box(a, 7.4, 0.5, 1.6, 1.0, 'EKF\n/ekf/odom', '#e8f0fe', fs=9)
    arrow(a, 1.9, 3.0, 2.65, 3.0)
    arrow(a, 3.15, 3.0, 3.7, 3.0, 'error')
    arrow(a, 5.7, 3.0, 6.35, 3.0, 'Δω')
    arrow(a, 6.85, 3.0, 7.4, 3.0)
    a.plot([1.0, 1.0, 6.6], [3.5, 4.2, 4.2], color='#333', lw=1.3)
    arrow(a, 6.6, 4.2, 6.6, 3.25, '')
    a.text(3.8, 4.28, 'feed-forward ω_ref (Nav2 still decides the path)', fontsize=8.5)
    a.plot([9.0, 9.6, 9.6], [3.0, 3.0, 1.0], color='#333', lw=1.3)
    arrow(a, 9.6, 1.0, 9.0, 1.0)
    a.plot([7.4, 2.9], [1.0, 1.0], color='#333', lw=1.3)
    arrow(a, 2.9, 1.0, 2.9, 2.75, '')
    a.text(4.4, 0.65, 'measured ω (gyro + wheels)', fontsize=8.5)
    a.text(0.1, -0.35, 'ω_out = ω_ref + PID(ω_ref − ω_measured);   EKF older than 0.3 s → PASS (no correction)',
           fontsize=9, color='#333')
    a.set_title('(a) drive_controller RATE mode (config/control.yaml)', fontsize=11)
    # (b) illustration: robot that self-turns, with/without correction (simulation, not measured)
    dt, T = 0.05, 20.0
    t = np.arange(0, T, dt)
    v = 0.15
    bias = math.radians(1.5) * v     # assumed constant wheel bias (illustration only)
    def run(kp, ki):
        th, ie, out = 0.0, 0.0, []
        for _ in t:
            w_meas = 0.0 if not out else out[-1][1]
            e = 0.0 - w_meas
            ie += e * dt
            corr = max(-0.3, min(0.3, kp * e + ki * ie)) if (kp or ki) else 0.0
            w_true = corr + bias
            th += w_true * dt
            out.append((th, w_true))
        return np.degrees([o[0] for o in out])
    b.plot(t * v, run(0, 0), color=RED, lw=2, label='no PID: heading drifts')
    b.plot(t * v, run(0.5, 1.0), color=GREEN, lw=2, label='PID RATE mode: ω follows ω_ref = 0')
    b.set_xlabel('distance driven [m]'); b.set_ylabel('heading error [deg]')
    b.legend(fontsize=8.5)
    b.set_title('(b) Illustration (simulation, not measured data):\nconstant wheel bias, Nav2 asks ω = 0', fontsize=11)
    fig.tight_layout()
    save(fig, 'principle_pid.png')


# ── 5. AMCL ────────────────────────────────────────────────────────────────────
def amcl():
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.0))
    rng = np.random.default_rng(1)
    true = np.array([1.0, 0.0])
    walls = [((-0.2, 0.4), (2.4, 0.4)), ((-0.2, -0.4), (2.4, -0.4)), ((2.4, -0.4), (2.4, 0.4))]
    def field(ax, title):
        for (x1, y1), (x2, y2) in walls:
            ax.plot([x1, x2], [y1, y2], color='#555', lw=3)
        ax.set_xlim(-0.3, 2.6); ax.set_ylim(-0.6, 0.6); ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([])
        ax.set_title(title, fontsize=10.5)
    p = np.column_stack([rng.uniform(0, 2.2, 400), rng.uniform(-0.35, 0.35, 400)])
    field(axs[0], '1) particles = guesses of the pose\n(+ moved with odometry + noise)')
    axs[0].scatter(p[:, 0], p[:, 1], s=4, color=GREY)
    axs[0].plot(*true, '*', color=RED, ms=14, label='true pose'); axs[0].legend(fontsize=8, loc='lower right')
    wgt = np.exp(-((p[:, 0] - true[0]) ** 2 / 0.05 + (p[:, 1] - true[1]) ** 2 / 0.01))
    field(axs[1], '2) weight = how well the LiDAR scan\nfits the map from that guess')
    axs[1].scatter(p[:, 0], p[:, 1], s=2 + 60 * wgt / wgt.max(), color=BLUE, alpha=0.6)
    axs[1].plot(*true, '*', color=RED, ms=14)
    idx = rng.choice(len(p), 400, p=wgt / wgt.sum())
    q = p[idx] + rng.normal(0, 0.03, (400, 2))
    field(axs[2], '3) resample: keep good guesses\n→ cloud collapses on the true pose → TF map→odom')
    axs[2].scatter(q[:, 0], q[:, 1], s=4, color=GREEN)
    axs[2].plot(*true, '*', color=RED, ms=14)
    fig.suptitle('AMCL (particle filter, 500–2000 particles, likelihood-field laser model)', fontsize=11, y=0.98)
    fig.tight_layout()
    save(fig, 'principle_amcl.png')


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    ground_plane()
    fusion_steps()
    ekf()
    pid()
    amcl()
