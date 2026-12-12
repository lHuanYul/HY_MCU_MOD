"""
繪製 HY_MOD motor 的 U/V/W 線圈軸、Hall a/b/c、FOC SVPWM 扇區對照圖
用法: python draw_map.py [輸出資料夾]   (預設為本腳本所在資料夾)
輸出: foc_hall_sector_plane.png (αβ 平面)、foc_hall_sector_wave.png (沿 d 軸展開)
換馬達時修改 COMP (hall_angle_comp, 度)；ROTOR_D 為示意的轉子 d 軸位置
"""
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patheffects as pe

TXT_FX = [pe.withStroke(linewidth=3.5, foreground="white")]  # 文字白邊, 避免被箭頭蓋住
from matplotlib.patches import Wedge, FancyArrowPatch, Rectangle

plt.rcParams["font.sans-serif"] = ["Microsoft JhengHei", "Segoe UI Symbol", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

OUT_DIR = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__))
COMP = 270.0     # motor_agv hall_angle_comp
ROTOR_D = 15.0   # 示意: 轉子 d 軸電角 (q 軸 = d + 90°)
C_D, C_Q = "#000000", "#e67e22"

C_U, C_V, C_W = "#d62728", "#2ca02c", "#1f77b4"
C_HALL = {"a": "#ff9f1c", "b": "#8e44ad", "c": "#17a589"}
SECT_COL = ["#fde2e2", "#fff3cd", "#e2f7e2", "#dff3f7", "#e3e6fb", "#f6e1f5"]

# angle_hall_to_pu: hall(ABC) -> pos
POS_CODE = ["100", "110", "010", "011", "001", "101"]
SV_VEC = ["V1(100)", "V2(110)", "V3(010)", "V4(011)", "V5(001)", "V6(101)"]
STEP = [("U", "W"), ("V", "W"), ("V", "U"), ("W", "U"), ("W", "V"), ("U", "V")]  # (High, Low)


def pol(r, deg):
    t = np.deg2rad(deg)
    return r * np.cos(t), r * np.sin(t)


fig = plt.figure(figsize=(11, 11))
ax = fig.add_axes([0.01, 0.01, 0.98, 0.98])
ax.set_aspect("equal")
ax.axis("off")
ax.set_xlim(-2.85, 2.85)
ax.set_ylim(-2.85, 2.85)

# ---- SVPWM 扇區 (電壓向量角 magn_rad) ----
for k in range(6):
    ax.add_patch(Wedge((0, 0), 1.0, 60 * k, 60 * k + 60, fc=SECT_COL[k], ec="#999", lw=1))
    x, y = pol(0.62, 60 * k + 30)
    ax.text(x, y, f"Sector {k+1}", ha="center", va="center", fontsize=12, weight="bold",
            zorder=10, path_effects=TXT_FX)
    x, y = pol(0.40, 60 * k + 30)
    ax.text(x, y, f"{60*k}°~{60*k+60}°", ha="center", va="center", fontsize=8.5, color="#555",
            zorder=10, path_effects=TXT_FX)
# 基本向量 (六角形頂點) 與標籤位置
SV_LBL_POS = [
    (1.17, -0.08),      # V1: 紅箭頭 (U 軸) 正下方
    pol(1.17, 60),      # V2: 箭頭延伸處
    pol(1.12, 128),     # V3: 綠箭頭 (V 軸) 左側
    pol(1.20, 180),     # V4: 箭頭延伸處
    pol(1.13, 232),     # V5
    pol(1.17, 300),     # V6: 箭頭延伸處
]
for k in range(6):
    x, y = pol(1.0, 60 * k)
    ax.add_patch(FancyArrowPatch((0, 0), (x, y), arrowstyle="-|>", mutation_scale=14,
                                 color="#444", lw=1.3))
    lx, ly = SV_LBL_POS[k]
    ax.text(lx, ly, SV_VEC[k], ha="center", va="center", fontsize=9.5, color="#333",
            bbox=dict(fc="white", ec="none", alpha=0.8, pad=0.5))

# ---- U V W 線圈軸 ----
for name, ang, col in (("U", 0, C_U), ("V", 120, C_V), ("W", 240, C_W)):
    x0, y0 = pol(1.25, ang)
    x1, y1 = pol(2.42, ang)
    ax.add_patch(FancyArrowPatch((0, 0), (x1, y1), arrowstyle="-|>", mutation_scale=22,
                                 color=col, lw=3.0, zorder=2, alpha=0.9))
    # 線圈 (沿軸的繞組符號)
    t = np.linspace(0, 1, 400)
    r = 1.95 + 0.38 * t
    off = 0.07 * np.sin(2 * np.pi * 4 * t)
    th = np.deg2rad(ang)
    xs = r * np.cos(th) - off * np.sin(th)
    ys = r * np.sin(th) + off * np.cos(th)
    ax.plot(xs, ys, color=col, lw=2.2, zorder=6)
    # 負軸虛線
    xn, yn = pol(1.0, ang + 180)
    ax.plot([0, xn], [0, yn], color=col, lw=1.2, ls=":", zorder=4)
    lx, ly = pol(2.62, ang)
    ax.text(lx, ly, f"{name} 相", ha="center", va="center", fontsize=16, weight="bold", color=col)

# ---- Hall 磁區 (以轉子 d 軸角表示, motor_agv comp=270°) ----
R0, R1 = 1.40, 1.62
for k in range(6):
    a0 = COMP + 60 * k
    ax.add_patch(Wedge((0, 0), R1, a0, a0 + 60, width=R1 - R0,
                       fc=SECT_COL[k], ec="#555", lw=1.2, zorder=3))
    x, y = pol((R0 + R1) / 2, a0 + 30)
    ax.text(x, y, f"pos{k}\n{POS_CODE[k]}", ha="center", va="center", fontsize=9.5, path_effects=TXT_FX,
            weight="bold", zorder=10)

# Hall a b c 有效軸 (該 Hall=1 的 180° 區間中心)
for h, ang in (("a", COMP + 30), ("b", COMP + 150), ("c", COMP + 270)):
    ang %= 360
    col = C_HALL[h]
    x1, y1 = pol(2.35, ang)
    ax.add_patch(FancyArrowPatch(pol(1.88, ang), (x1, y1), arrowstyle="-|>", mutation_scale=16,
                                 color=col, lw=2.2, zorder=5))
    lx, ly = pol(2.55, ang)
    ax.text(lx, ly, f"Hall {h}", ha="center", va="center", fontsize=13, weight="bold", color=col)
    # 該 Hall = 1 的弧
    ax.add_patch(Wedge((0, 0), 1.72 + 0.06 * "abc".index(h), ang - 90, ang + 90,
                       width=0.035, fc=col, ec="none", alpha=0.9, zorder=4))

# 角度刻度
for d in range(0, 360, 30):
    x0, y0 = pol(1.0, d)
    lx, ly = pol(0.93 if d % 60 else 0.9, d)

# 正轉方向
arc_t = np.deg2rad(np.linspace(28, 50, 50))
ax.plot(2.55 * np.cos(arc_t), 2.55 * np.sin(arc_t), color="k", lw=1.8)
ax.add_patch(FancyArrowPatch(pol(2.55, 49), pol(2.55, 55), arrowstyle="-|>", mutation_scale=18, color="k"))
x, y = 2.25, 2.48
ax.text(x, y, "正轉 (CCW)\npos↑ / U→V→W", ha="center", va="center", fontsize=11)

ax.text(0, 2.85, "αβ 電角平面  (α = U 軸, Clarke ideal)", ha="center", va="top",
        fontsize=15, weight="bold")
ax.text(-2.85, -2.85,
        "內圈：SVPWM Sector 1~6（電壓向量角 magn_rad, svgendq.c sector_map）\n"
        "中環：Hall 磁區 pos0~5 / 碼 ABC（以轉子 d 軸角表示, motor_agv comp = 270°）\n"
        "      同色 = 正轉時對應：pos k <-> Sector k+1\n"
        "外弧：Hall a/b/c = 1 的 180° 範圍；箭頭為其中心",
        ha="left", va="bottom", fontsize=10.5, color="#333")

# ---- 轉子 d / q 軸 ----
for name, ang, col, ls in (("d", ROTOR_D, C_D, "-"), ("q", ROTOR_D + 90, C_Q, "-")):
    ax.add_patch(FancyArrowPatch((0, 0), pol(2.05, ang), arrowstyle="simple,head_width=0.9,head_length=1.0",
                                 mutation_scale=20, fc=col, ec="white", lw=0.8, zorder=8))
    lx, ly = pol(2.30, ang)
    ax.text(lx, ly, f"轉子 {name} 軸\n{ang:.0f}°", ha="center", va="center", fontsize=11.5,
            weight="bold", color=col, zorder=9,
            bbox=dict(fc="white", ec=col, lw=1.0, alpha=0.9, pad=2))
# d 到 q 的 90° 弧
arc_t = np.deg2rad(np.linspace(ROTOR_D, ROTOR_D + 90, 60))
ax.plot(0.25 * np.cos(arc_t), 0.25 * np.sin(arc_t), color=C_Q, lw=1.5, zorder=8)
x, y = pol(0.33, ROTOR_D + 45)
ax.text(x, y, "90°", ha="center", va="center", fontsize=9, color=C_Q, zorder=9, weight="bold")

fig.savefig(os.path.join(OUT_DIR, "foc_hall_sector_plane.png"), dpi=130)
print("saved plane")

# ================= 沿 d 軸角展開 =================
fig = plt.figure(figsize=(12, 10))
gx = fig.add_axes([0.17, 0.33, 0.80, 0.62])
gx.set_xlim(0, 360)
rows = ["Hall A", "Hall B", "Hall C", "pos (rotor.curr)", "rotor_exp_rad\n(正轉進入點)",
        "120° 方波\n(High / Low)", "FOC Vs = d+90°\n→ Sector"]
n = len(rows)
gx.set_ylim(-0.5, n - 0.5)
gx.set_yticks(range(n))
gx.set_yticklabels(rows[::-1], fontsize=11)
gx.tick_params(axis="y", pad=8)
gx.set_xticks(range(0, 361, 30))
gx.set_xlabel("轉子 d 軸電角 θ (°)    [motor_agv, hall_angle_comp = 270°]", fontsize=11)
gx.grid(axis="x", color="#ddd", lw=0.8)
gx.set_axisbelow(True)
for s in ("top", "right"):
    gx.spines[s].set_visible(False)


def yrow(i):
    return n - 1 - i


def seg(k):
    """pos k 在 d 軸上的區間 (可能跨 0/360), 回傳 [(a,b),...]"""
    a = (COMP + 60 * k) % 360
    b = a + 60
    if b <= 360:
        return [(a, b)]
    return [(a, 360), (0, b - 360)]


for k in range(6):
    for a, b in seg(k):
        # Hall A/B/C
        for i, h in enumerate("ABC"):
            if POS_CODE[k][i] == "1":
                col = C_HALL["abc"[i]]
                gx.add_patch(Rectangle((a, yrow(i) - 0.30), b - a, 0.6, fc=col, ec="none", alpha=0.85))
        # pos
        gx.add_patch(Rectangle((a, yrow(3) - 0.38), b - a, 0.76, fc=SECT_COL[k], ec="#666", lw=0.8))
        # step
        gx.add_patch(Rectangle((a, yrow(5) - 0.38), b - a, 0.76, fc=SECT_COL[k], ec="#666", lw=0.8))
        # FOC sector  (Vs = d + 90 => pos k 對應 Sector k+1)
        gx.add_patch(Rectangle((a, yrow(6) - 0.38), b - a, 0.76, fc=SECT_COL[k], ec="#666", lw=0.8))
    a0 = (COMP + 60 * k) % 360
    hi, lo = STEP[k]
    for a, b in seg(k):
        c = (a + b) / 2
        gx.text(c, yrow(3), f"{k}\n({POS_CODE[k]})", ha="center", va="center", fontsize=9.5, weight="bold")
        gx.text(c, yrow(5), f"{hi}+ {lo}-", ha="center", va="center", fontsize=10.5, weight="bold")
        gx.text(c, yrow(6), f"S{k+1}", ha="center", va="center", fontsize=11, weight="bold")
    # rotor_exp_rad 進入點 (正轉: 下邊界)
    gx.plot([a0, a0], [yrow(4) - 0.3, yrow(4) + 0.3], color="k", lw=1.5)
    gx.text(a0 + 2, yrow(4) + 0.05, f"{k}·60+270\n={a0:.0f}°", ha="left", va="center", fontsize=8)

for i in range(3):
    gx.axhline(yrow(i) - 0.30, color="#bbb", lw=0.6)

gx.set_title("沿轉子 d 軸電角展開 (正轉 θ 遞增)", fontsize=14, weight="bold")

# ---- 下方說明 ----
tx = fig.add_axes([0.03, 0.0, 0.95, 0.24])
tx.axis("off")
note = (
    "程式對照\n"
    "• Clarke (clarke.c CLARKE_run_ideal)：α = U, β = (U+2V)/√3 → U 0°、V 120°、W 240°\n"
    "• Hall 讀值 (rotor.c)：hall = A·4 + B·2 + C → angle_hall_to_pu[] = {OF,4,2,3,0,5,1,OF}\n"
    "• FOC 角 (ctrl_foc.c vec_ctrl_park)：exp_rad = pos·60° + rad_acc + comp (+60° 若反轉)\n"
    "     → pos k 佔 d 軸 [k·60+270°, k·60+330°)；Hall 邊界 k (pos k<->k+1) 在 k·60+330°\n"
    "• SVPWM (svgendq.c)：Sector n = 電壓角 [(n-1)·60°, n·60°)，V1(100) 在 U 軸\n"
    "• 理想 Id=0 時 Vs ~ d+90°，故正轉時 pos k <-> Sector k+1；120° 方波 Step k 的定子磁場在\n"
    "  30°+k·60°（= Sector k+1 中心），兩種控制的換相邊界一致\n"
    "• motor_42BLF01 comp = 300°（未量測）→ αβ 平面圖中環與本圖整體 +30°"
)
tx.text(0.0, 1.0, note, ha="left", va="top", fontsize=10.5, linespacing=1.5)

# 示意轉子 d 軸位置
gx.axvline(ROTOR_D, color="#b0b0b0", lw=1.3, ls="--", zorder=2.5)
gx.text(ROTOR_D, -0.075, f"d = {ROTOR_D:.0f}°", color="#555", fontsize=10, weight="bold",
        ha="center", va="top", transform=gx.get_xaxis_transform(), clip_on=False)

fig.savefig(os.path.join(OUT_DIR, "foc_hall_sector_wave.png"), dpi=130)
print("saved wave")
