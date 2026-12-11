"""Generate MIT guide figures (publication quality); requires matplotlib and numpy.

Run: python generate_figures.py
Output: PNG for Markdown and SVG for scalable reuse, next to this script.

Style rules:
- Muted journal palette; light fills with same-family strokes for grouping zones.
- No element interference: wires route through blank areas with elbow polylines,
  signal labels sit in wire gaps with white background, blocks in one row share
  equal width/height, arrows occupy fixed gaps.
- Chinese text: Microsoft YaHei; symbols: mathtext italic (dejavu).
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch, Rectangle
import numpy as np

HERE = Path(__file__).resolve().parent
for candidate in (Path("C:/Windows/Fonts/msyh.ttc"), Path("C:/Windows/Fonts/simhei.ttf")):
    if candidate.exists():
        font_manager.fontManager.addfont(str(candidate))
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=candidate).get_name()
        break
else:
    plt.rcParams["font.family"] = ["Noto Sans CJK SC", "DejaVu Sans"]

plt.rcParams.update({
    "font.size": 10.5,
    "axes.unicode_minus": False,
    "svg.fonttype": "path",
    "figure.facecolor": "#ffffff",
    "axes.facecolor": "#ffffff",
    "text.color": "#22303E",
    "axes.labelcolor": "#22303E",
    "xtick.color": "#5A6B7A",
    "ytick.color": "#5A6B7A",
    "axes.edgecolor": "#6B7885",
    "axes.linewidth": 0.9,
})

INK = "#35424F"
C_BLUE, F_BLUE = "#3D6CB5", "#E9F0FA"
C_TEAL, F_TEAL = "#2E8C82", "#E4F1EF"
C_ORANGE, F_ORANGE = "#C07A28", "#FAF0E0"
C_SLATE, F_SLATE = "#5B6B7C", "#EDF0F4"
C_RED, F_RED = "#B5493A", "#F9E9E6"
C_PURPLE, F_PURPLE = "#7465A6", "#EFEBF7"

WHITE_BBOX = dict(boxstyle="round,pad=0.18", facecolor="#ffffff", edgecolor="none", alpha=0.95)


def new_canvas(w_units, h_units, fig_w):
    fig, ax = plt.subplots(figsize=(fig_w, fig_w * h_units / w_units))
    ax.set(xlim=(0, w_units), ylim=(0, h_units))
    ax.axis("off")
    fig.subplots_adjust(left=0.005, right=0.995, top=0.995, bottom=0.005)
    return fig, ax


def zone(ax, x0, y0, x1, y1, color, fill, label=None, label_xy=None, ha="left"):
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor=fill,
                           edgecolor=color, linewidth=1.1, linestyle=(0, (5, 3)), zorder=0))
    if label:
        ax.text(label_xy[0], label_xy[1], label, fontsize=11, weight="bold",
                color=color, ha=ha, va="top", zorder=1)


def block(ax, x, y, w, h, title, sub=None, color=C_BLUE, fill=F_BLUE,
          tsize=12.5, ssize=10, rounding=0.1):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={rounding}",
                                facecolor=fill, edgecolor=color, linewidth=1.4, zorder=3))
    if sub is None:
        ax.text(x + w / 2, y + h / 2, title, fontsize=tsize, weight="bold",
                ha="center", va="center", color=color, zorder=4)
    else:
        ax.text(x + w / 2, y + h - 0.33, title, fontsize=tsize, weight="bold",
                ha="center", va="center", color=color, zorder=4)
        ax.text(x + w / 2, y + (h - 0.5) / 2, sub, fontsize=ssize,
                ha="center", va="center", color="#3A4A5C", linespacing=1.55, zorder=4)


def wire(ax, pts, color=INK, dashed=False, lw=1.5):
    ls = (0, (4, 2)) if dashed else "-"
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        if i == len(pts) - 2:
            ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=13,
                                         linewidth=lw, color=color, linestyle=ls,
                                         shrinkA=0, shrinkB=0, zorder=2))
        else:
            ax.plot([a[0], b[0]], [a[1], b[1]], color=color, linewidth=lw,
                    linestyle=ls, solid_capstyle="round", zorder=2)


def tee(ax, x, y, color=INK, r=0.055):
    ax.add_patch(Circle((x, y), r, facecolor=color, edgecolor="none", zorder=5))


def lab(ax, x, y, text, color=INK, size=10.5, ha="center", va="center", halo=True, **kw):
    ax.text(x, y, text, fontsize=size, color=color, ha=ha, va=va, zorder=6,
            bbox=WHITE_BBOX if halo else None, **kw)


def sumj(ax, x, y, r, color):
    ax.add_patch(Circle((x, y), r, facecolor="#ffffff", edgecolor=color, linewidth=1.5, zorder=4))


def sign(ax, x, y, s, color=INK, size=13):
    ax.text(x, y, "$+$" if s == "+" else "$-$", fontsize=size,
            ha="center", va="center", color=color, zorder=6)


def save(fig, name):
    fig.savefig(HERE / f"{name}.png", dpi=170)
    fig.savefig(HERE / f"{name}.svg")
    plt.close(fig)


def control_chain():
    fig, ax = new_canvas(17, 9, 13.6)
    zone(ax, 0.3, 3.6, 6.9, 8.8, C_BLUE, F_BLUE, "① 误差计算 · 并联增益", (0.48, 8.68))
    zone(ax, 7.2, 3.6, 10.9, 8.8, C_ORANGE, F_ORANGE, "② 力矩合成 · 限幅", (10.72, 8.68), ha="right")
    zone(ax, 11.2, 3.6, 16.75, 8.8, C_SLATE, F_SLATE, "③ 力矩执行 · 机械运动", (11.38, 8.68))

    # Reference inputs
    lab(ax, 0.45, 7.32, "目标位置 $p_d$", C_BLUE, 11, ha="left", halo=False)
    wire(ax, [(0.45, 7.0), (2.2, 7.0)], C_BLUE)
    lab(ax, 0.45, 4.92, "目标速度 $v_d$", C_TEAL, 11, ha="left", halo=False)
    wire(ax, [(0.45, 4.6), (2.2, 4.6)], C_TEAL)

    # Error block and parallel gains
    block(ax, 2.2, 4.2, 1.7, 3.2, "误差比较", "$e_p=p_d-p$\n$e_v=v_d-v$", C_BLUE, F_BLUE, tsize=12)
    sign(ax, 2.34, 7.16, "+", C_BLUE, 11)
    sign(ax, 2.34, 4.74, "+", C_BLUE, 11)
    sign(ax, 3.16, 4.36, "$-$", C_TEAL, 12)
    block(ax, 4.6, 6.6, 1.9, 0.8, "$K_p$ 位置刚度", "Nm/rad", C_BLUE, F_BLUE)
    block(ax, 4.6, 4.2, 1.9, 0.8, "$K_d$ 速度阻尼", "Nm·s/rad", C_TEAL, F_TEAL)
    wire(ax, [(3.9, 7.0), (4.6, 7.0)], C_BLUE)
    lab(ax, 4.25, 7.22, "$e_p$", C_BLUE, 10)
    wire(ax, [(3.9, 4.6), (4.6, 4.6)], C_TEAL)
    lab(ax, 4.25, 4.82, "$e_v$", C_TEAL, 10)

    # Torque summation
    sumj(ax, 8.14, 5.8, 0.34, INK)
    sign(ax, 7.52, 6.02, "+", INK, 12)
    sign(ax, 8.34, 6.3, "+", INK, 12)
    sign(ax, 8.34, 5.18, "+", INK, 12)
    block(ax, 7.24, 7.55, 1.8, 0.7, "前馈力矩 $\\tau_{ff}$", None, C_ORANGE, F_ORANGE, tsize=11)
    wire(ax, [(8.14, 7.55), (8.14, 6.14)], C_ORANGE)
    wire(ax, [(6.5, 7.0), (7.3, 7.0), (7.3, 5.8), (7.8, 5.8)], C_BLUE)
    lab(ax, 6.9, 7.22, "$\\tau_p$", C_BLUE, 10)
    wire(ax, [(6.5, 4.6), (8.14, 4.6), (8.14, 5.46)], C_TEAL)
    lab(ax, 7.28, 4.82, "$\\tau_d$", C_TEAL, 10)
    wire(ax, [(8.48, 5.8), (9.2, 5.8)], INK)
    lab(ax, 8.84, 6.02, "$\\tau_{\\mathrm{raw}}$", INK, 9.5)
    block(ax, 9.2, 5.4, 1.4, 0.8, "力矩限幅", "$|\\tau|\\leq\\tau_{\\max}$", C_ORANGE, F_ORANGE, tsize=11.5)

    # Execution chain
    wire(ax, [(10.6, 5.8), (11.35, 5.8)], INK)
    lab(ax, 10.97, 6.02, "$\\tau_{\\mathrm{ref}}$", INK, 9.5)
    block(ax, 11.35, 5.4, 1.7, 0.8, "力矩 → 电流", "$\\div\\,(G\\cdot\\eta\\cdot K_t)$", C_SLATE, F_SLATE, tsize=11.5)
    wire(ax, [(13.05, 5.8), (13.4, 5.8)], INK)
    lab(ax, 13.22, 6.06, "$I_{q,\\mathrm{need}}$", INK, 9)
    block(ax, 13.4, 5.4, 1.35, 0.8, "电流限幅", "$\\pm\\,I_{\\mathrm{lim}}$", C_SLATE, F_SLATE, tsize=11.5)
    wire(ax, [(14.75, 5.8), (14.95, 5.8)], INK)
    lab(ax, 14.85, 6.28, "$I_{q,\\mathrm{ref}}$", INK, 9)
    block(ax, 14.95, 5.2, 1.65, 1.2, "电流内环 · 电机", "减速器与负载", C_SLATE, F_SLATE, tsize=11)
    tee(ax, 16.6, 5.8, INK)
    ax.plot([16.6, 16.78], [5.8, 5.8], color=INK, linewidth=1.5, zorder=2)
    lab(ax, 16.5, 6.65, "$p$、$v$", INK, 10, halo=False)
    wire(ax, [(15.75, 4.55), (15.75, 5.19)], C_RED)
    lab(ax, 15.75, 4.3, "负载 / 重力扰动 $\\tau_L$", C_RED, 9.5)

    # Motion feedback (single bus back to the error block, no crossings)
    wire(ax, [(16.6, 5.8), (16.6, 1.5), (3.05, 1.5), (3.05, 4.19)], C_TEAL, dashed=True)
    lab(ax, 9.6, 1.68, "输出轴实际位置 $p$ 与速度 $v$（负反馈）", C_TEAL, 10)

    ax.text(0.45, 0.92, "要点：$K_p$、$K_d$ 两条支路的输出都是力矩——先相加、再统一限幅；$v_d$ 不是限速，限流也不等于限速。",
            fontsize=10.5, color=INK)
    ax.text(0.45, 0.4, "单位：$p$ [rad]、$v$ [rad/s]、$\\tau$ [Nm] 均为输出轴；$I_q$ 为电机侧 [A]；$G$ 为真实减速比，$\\eta$ 为效率。",
            fontsize=10, color="#5A6B7A")
    save(fig, "01_control_chain")


def current_loop():
    fig, ax = new_canvas(17, 8.5, 13.6)
    zone(ax, 0.3, 3.55, 5.9, 7.6, C_BLUE, F_BLUE, "① 电流误差 · PI 调节", (0.48, 7.42))
    zone(ax, 6.2, 4.35, 12.1, 7.6, C_PURPLE, F_PURPLE, "② 坐标变换 · 调制", (6.38, 7.42))
    zone(ax, 12.4, 4.35, 16.85, 7.6, C_ORANGE, F_ORANGE, "③ 功率级 · 电机", (12.58, 7.42))
    zone(ax, 1.5, 1.0, 16.85, 3.6, C_TEAL, F_TEAL, "④ 电流反馈 · 角度测量", (1.68, 1.24), ha="left")

    # q axis reference and junction
    lab(ax, 0.45, 6.92, "$q$ 轴目标 $I_q^{*}$（来自 MIT 力矩换算）", C_BLUE, 10, ha="left", halo=False)
    wire(ax, [(0.5, 6.6), (1.56, 6.6)], C_BLUE)
    sumj(ax, 1.9, 6.6, 0.34, C_BLUE)
    sign(ax, 1.52, 6.84, "+", C_BLUE, 12)
    sign(ax, 2.08, 6.1, "$-$", C_BLUE, 12)

    # d axis: local reference label drops into the top port (avoids wire crossing)
    lab(ax, 3.2, 5.18, "$I_d^{*}=0$（常规不弱磁）", C_TEAL, 10, halo=False)
    wire(ax, [(3.2, 4.98), (3.2, 4.34)], C_TEAL)
    sumj(ax, 3.2, 4.0, 0.34, C_TEAL)
    sign(ax, 3.38, 4.28, "+", C_TEAL, 12)
    sign(ax, 3.38, 3.62, "$-$", C_TEAL, 12)

    # PI regulators (same row, equal size)
    wire(ax, [(2.24, 6.6), (3.8, 6.6)], C_BLUE)
    block(ax, 3.8, 6.2, 1.8, 0.8, "$q$ 轴 PI", "电流调节", C_BLUE, F_BLUE)
    wire(ax, [(3.54, 4.0), (3.8, 4.0)], C_TEAL)
    block(ax, 3.8, 3.6, 1.8, 0.8, "$d$ 轴 PI", "电流调节", C_TEAL, F_TEAL)

    # Inverse Park
    wire(ax, [(5.6, 6.6), (6.35, 6.6), (6.35, 5.85), (6.9, 5.85)], C_BLUE)
    lab(ax, 5.95, 6.82, "$V_q$", C_BLUE, 10)
    wire(ax, [(5.6, 4.0), (6.1, 4.0), (6.1, 5.15), (6.9, 5.15)], C_TEAL)
    lab(ax, 5.82, 4.22, "$V_d$", C_TEAL, 10)
    block(ax, 6.9, 4.85, 2.2, 1.3, "逆 Park 变换", "$dq\\rightarrow\\alpha\\beta$", C_PURPLE, F_PURPLE)

    # SVPWM / inverter / motor
    wire(ax, [(9.1, 5.5), (10.0, 5.5)], INK)
    lab(ax, 9.55, 5.72, "$U_{\\alpha}^{*},U_{\\beta}^{*}$", INK, 9)
    block(ax, 10.0, 4.85, 1.8, 1.3, "SVPWM", "三相占空比", C_PURPLE, F_PURPLE)
    wire(ax, [(11.8, 5.5), (12.7, 5.5)], INK)
    lab(ax, 12.25, 5.72, "占空比", INK, 9.5)
    block(ax, 12.7, 4.85, 1.6, 1.3, "逆变功率级", "母线供电", C_ORANGE, F_ORANGE)
    lab(ax, 13.5, 7.06, "直流母线 $V_{bus}$", C_ORANGE, 10, halo=False)
    wire(ax, [(13.5, 6.88), (13.5, 6.16)], C_ORANGE)
    wire(ax, [(14.3, 5.5), (15.2, 5.5)], INK)
    lab(ax, 14.75, 5.76, "三相电压", INK, 9.5)
    block(ax, 15.2, 4.85, 1.5, 1.3, "电机", "三相绕组", C_ORANGE, F_ORANGE)
    tee(ax, 14.75, 5.5, INK)

    # Current feedback path
    wire(ax, [(14.75, 5.5), (14.75, 2.3), (11.6, 2.3)], C_TEAL)
    lab(ax, 14.58, 3.78, "采样三相电流", C_TEAL, 9.5, ha="right", halo=False)
    block(ax, 8.6, 1.9, 3.0, 0.8, "电流采样与坐标变换", "Clarke · Park", C_TEAL, F_TEAL, tsize=11.5)
    ax.plot([8.6, 1.9], [2.3, 2.3], color=C_TEAL, lw=1.5, ls=(0, (4, 2)), zorder=2)
    lab(ax, 5.9, 2.52, "实测 $I_d$、$I_q$（负反馈）", C_TEAL, 9.5)
    tee(ax, 3.2, 2.3, C_TEAL)
    wire(ax, [(3.2, 2.3), (3.2, 3.65)], C_TEAL, dashed=True)
    wire(ax, [(1.9, 2.3), (1.9, 6.25)], C_TEAL, dashed=True)
    lab(ax, 1.72, 5.35, "$I_q$", C_TEAL, 10, ha="right")
    lab(ax, 3.38, 2.95, "$I_d$", C_TEAL, 10, ha="left")

    # Rotor angle measurement and theta_e distribution
    block(ax, 12.3, 1.9, 2.0, 0.8, "转子角度测量", "编码器 $\\theta_e$", C_SLATE, F_SLATE, tsize=11.5)
    wire(ax, [(15.95, 4.84), (15.95, 1.3), (13.3, 1.3), (13.3, 1.89)], C_SLATE)
    ax.text(16.08, 3.2, "转子位置", fontsize=9.5, color=C_SLATE, rotation=90,
            ha="center", va="center", zorder=6)
    wire(ax, [(13.3, 2.7), (13.3, 3.35), (7.6, 3.35), (7.6, 4.84)], C_SLATE, dashed=True)
    tee(ax, 10.1, 3.35, C_SLATE)
    wire(ax, [(10.1, 3.35), (10.1, 2.71)], C_SLATE, dashed=True)
    lab(ax, 11.75, 3.53, "$\\theta_e$", C_SLATE, 10)
    lab(ax, 7.42, 4.5, "$\\theta_e$", C_SLATE, 10, ha="right")

    ax.text(0.45, 0.42, "电机轴力矩 $\\approx K_t\\cdot I_q$；输出轴力矩 $\\approx K_t\\cdot I_q\\cdot G\\cdot\\eta$。"
            "电流内环决定力矩能否被执行，MIT 外环决定需要多少力矩。", fontsize=10.5, color=INK)
    save(fig, "05_current_loop")


def parameter_effects():
    fig, axes = plt.subplots(1, 3, figsize=(12.8, 3.9))
    fig.subplots_adjust(left=0.055, right=0.995, bottom=0.17, top=0.87, wspace=0.3)
    e = np.linspace(-0.1, 0.1, 301)
    v = np.linspace(-2, 2, 301)
    for kp, color in ((5, C_BLUE), (10, C_TEAL), (20, C_ORANGE)):
        axes[0].plot(e, kp * e, label=f"$K_p={kp}$", color=color, lw=2.0)
    axes[0].set(title="(a) 刚度  $\\tau_p=K_p\\,e_p$", xlabel="位置误差 $e_p$ / rad",
                ylabel="$\\tau$ / Nm", ylim=(-2.3, 2.3))
    for kd, color in ((0.1, C_BLUE), (0.3, C_TEAL), (0.5, C_ORANGE)):
        axes[1].plot(v, -kd * v, label=f"$K_d={kd}$", color=color, lw=2.0)
    axes[1].set(title="(b) 阻尼  $\\tau_d=-K_d\\,v$（$v_d=0$）",
                xlabel="实际速度 $v$ / (rad·s$^{-1}$)", ylim=(-1.15, 1.15))
    for ff, color in ((-0.5, C_BLUE), (0, C_TEAL), (0.5, C_ORANGE)):
        axes[2].plot(e, 10 * e + ff, label=f"$\\tau_{{ff}}={ff:+g}$ Nm", color=color, lw=2.0)
    axes[2].set(title="(c) 前馈平移（$K_p=10$）", xlabel="位置误差 $e_p$ / rad", ylim=(-1.7, 1.7))
    for ax in axes:
        ax.axhline(0, color="#A5B0BC", lw=0.9, zorder=1)
        ax.axvline(0, color="#A5B0BC", lw=0.9, zorder=1)
        ax.grid(True, linestyle=":", linewidth=0.7, color="#C3CBD5")
        ax.legend(fontsize=9.5, loc="upper left", frameon=False, handlelength=1.6,
                  borderaxespad=0.2, labelspacing=0.35)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(length=3)
    save(fig, "02_parameter_effects")


def damping_response():
    fig, ax = plt.subplots(figsize=(10.6, 4.5))
    fig.subplots_adjust(left=0.075, right=0.845, bottom=0.13, top=0.95)
    t = np.linspace(0, 12, 1400)  # normalized time omega_n * t

    def step_response(zeta):
        if zeta < 1:
            wd = np.sqrt(1 - zeta ** 2)
            return 1 - np.exp(-zeta * t) * (np.cos(wd * t) + zeta / wd * np.sin(wd * t))
        if zeta == 1:
            return 1 - (1 + t) * np.exp(-t)
        a = zeta - np.sqrt(zeta ** 2 - 1)
        b = zeta + np.sqrt(zeta ** 2 - 1)
        return 1 - (b * np.exp(-a * t) - a * np.exp(-b * t)) / (b - a)

    cases = ((0.2, "#C0503C", "欠阻尼"), (0.4, C_ORANGE, "欠阻尼"), (0.7, C_PURPLE, "欠阻尼"),
             (1.0, C_TEAL, "临界阻尼"), (2.0, C_BLUE, "过阻尼"))
    for zeta, color, tag in cases:
        ax.plot(t, step_response(zeta), color=color, lw=2.0,
                label=f"$\\zeta={zeta}$（{tag}）")
    ax.axhspan(0.98, 1.02, color=C_TEAL, alpha=0.10, zorder=0)
    ax.axhline(1, color="#8A96A3", lw=1.1, linestyle="--", label="目标位置")
    ax.text(0.25, 1.045, "±2% 误差带", fontsize=8.5, color="#5E7A76")
    ax.annotate("超调 ≈ 53%", xy=(3.32, 1.525), xytext=(4.9, 1.5), fontsize=10,
                color="#C0503C",
                arrowprops=dict(arrowstyle="->", color="#C0503C", lw=1.1))
    ax.set(xlim=(0, 12), ylim=(0, 1.75),
           xlabel="归一化时间 $\\omega_n\\,t$", ylabel="归一化位置 $p\\,/\\,p_d$")
    ax.grid(True, linestyle=":", linewidth=0.7, color="#C3CBD5")
    ax.spines[["top", "right"]].set_visible(False)
    ax.tick_params(length=3)
    ax.legend(loc="center left", bbox_to_anchor=(1.01, 0.5), frameon=False, fontsize=10,
              handlelength=1.8, labelspacing=0.5)
    save(fig, "03_damping_response")


def tuning_workflow():
    fig, ax = new_canvas(15, 8.4, 12)
    w, h = 6.3, 1.55
    left, right = 0.7, 8.0
    rows = (6.15, 3.85, 1.55)
    steps = [
        (left, rows[0], C_BLUE, F_BLUE, "1", "核对基础与限流",
         "坐标 / 方向 / G / Kt / 电流环正常\n设非零 162 并读回 · 机构有支撑"),
        (right, rows[0], C_BLUE, F_BLUE, "2", "从当前位置进入 MIT",
         "使能确认 READY → 重读 $p_0$\npos=$p_0$ · vel=0 · tff=0 · 小增益"),
        (right, rows[1], C_TEAL, F_TEAL, "3", "小步测试与调参",
         "小步长验方向与饱和\n先 $K_p$ 后 $K_d$，每次只改一个量"),
        (left, rows[1], C_TEAL, F_TEAL, "4", "加入前馈与轨迹",
         "稳定后渐增 $\\tau_{ff}$\n运动用一致的 $p_d(t)$、$v_d(t)$"),
        (left, rows[2], C_ORANGE, F_ORANGE, "5", "扩大范围并记录",
         "渐增行程 / 速度 / 负载\n复核误差、$I_q$、温升与力矩预算"),
        (right, rows[2], C_ORANGE, F_ORANGE, "6", "验证退出",
         "先减速到保持点\nSTOP → READY · 退出后不保持位置"),
    ]
    for x, y, color, fill, num, title, sub in steps:
        block(ax, x, y, w, h, title, sub, color, fill, tsize=13, ssize=10.5, rounding=0.14)
        ax.add_patch(Circle((x, y + h / 2), 0.3, facecolor=color, edgecolor="#ffffff",
                            linewidth=1.6, zorder=5))
        ax.text(x, y + h / 2, num, fontsize=13, weight="bold", color="#ffffff",
                ha="center", va="center", zorder=6)
    arrow_pairs = [
        [(left + w, rows[0] + h / 2), (right, rows[0] + h / 2)],
        [(right + w / 2, rows[0]), (right + w / 2, rows[1] + h)],
        [(right, rows[1] + h / 2), (left + w, rows[1] + h / 2)],
        [(left + w / 2, rows[1]), (left + w / 2, rows[2] + h)],
        [(left + w, rows[2] + h / 2), (right, rows[2] + h / 2)],
    ]
    for pair in arrow_pairs:
        wire(ax, pair, INK, lw=1.6)
    ax.add_patch(FancyBboxPatch((0.7, 0.18), 13.6, 0.92, boxstyle="round,pad=0,rounding_size=0.12",
                                facecolor=F_RED, edgecolor=C_RED, linewidth=1.2, zorder=3))
    ax.text(7.5, 0.82, "异常即停：失控 / 持续振荡 / 电流异常 → 立即退出并排查，不要继续加大增益",
            fontsize=10.5, weight="bold", color=C_RED, ha="center", va="center", zorder=4)
    ax.text(7.5, 0.42, "CAN 超时不会自动停机，停止发包 ≠ 停机；限流 ≠ 限速或行程保障",
            fontsize=10, color=C_RED, ha="center", va="center", zorder=4)
    save(fig, "04_tuning_workflow")


if __name__ == "__main__":
    control_chain()
    current_loop()
    parameter_effects()
    damping_response()
    tuning_workflow()
    print(f"Generated 5 PNG and 5 SVG figures in {HERE}")
