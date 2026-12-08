import pickle, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter
from matplotlib.patches import Rectangle, Circle
import model as M
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 13})
z = np.load("_ab.npz"); La, Ta, Lb = z["la"], z["ta"], z["lb"]; ev = pickle.load(open("_aev.pkl", "rb"))
ta, tb = La[:, 0] * 1000, Lb[:, 0] * 1000
T0, T1 = -20, 262
frames = np.arange(T0, T1 + 1)
frames = np.concatenate([frames, np.full(45, T1)])
GREEN, ORANGE, RED, BLUE = "#1a9850", "#e66101", "#d7191c", "#2c7bb6"
EV = [("det_tac_fast10", "fingertip tactile alarm", GREEN), ("t_gross", "whole pad sliding", "0.35"),
      ("det_wrist", "wrist F/T alarm", ORANGE), ("t_loss", "handle out of fingers", RED)]

fig = plt.figure(figsize=(16, 9), dpi=120, facecolor="white")
gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.25], height_ratios=[1, 1], left=0.04, right=0.97, top=0.86, bottom=0.13, hspace=0.35, wspace=0.18)
axS, axP = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[1, 0])
axW, axT = fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1], )
fig.text(0.04, 0.945, "When does a robot notice its fingers slipping?", fontsize=24, weight="bold")
fig.text(0.04, 0.905, "MuJoCo, heavy soft-close drawer, 15 N grip, 0.2 m/s pull, 33x slow motion", fontsize=14, color="0.3")
clock = fig.text(0.97, 0.935, "", fontsize=26, ha="right", weight="bold", family="DejaVu Sans Mono")

# side view (hand frame, mm)
axS.set_xlim(-34, 22); axS.set_ylim(-15, 11); axS.set_aspect("equal"); axS.axis("off")
axS.set_title("side view, following the hand (mm)", fontsize=13, color="0.3")
hz = M.HANDLE_HZ * 1000
handle = Rectangle((-6, -hz), 12, 2 * hz, color="0.75", zorder=1); axS.add_patch(handle)
for s in (1, -1):
    axS.add_patch(Rectangle((-10, s * (hz + 1.5) + (0 if s > 0 else -3.5)), 20, 3.5, color="0.2", zorder=2))
xs = (np.arange(M.NX) - (M.NX - 1) / 2) * M.PITCH * 1000
dots = [[Circle((x, s * (hz + 0.6)), 0.75, zorder=3) for x in xs] for s in (1, -1)]
for row in dots:
    for c in row: axS.add_patch(c)
axS.annotate("", xy=(20, 0), xytext=(13, 0), arrowprops=dict(arrowstyle="-|>", lw=2.5, color="0.3"))
axS.text(16.5, 2.2, "pull", ha="center", color="0.3")
legS = axS.text(-6, -14, "taxels:  green stuck   red slipping   grey no contact", ha="center", fontsize=11, color="0.3")
# pad map
axP.set_title("upper fingertip, 10x5 taxels: friction used (1 = slipping)", fontsize=13, color="0.3")
img = axP.imshow(np.zeros((M.NY, M.NX)), vmin=0, vmax=1, cmap="RdYlGn_r", origin="lower")
axP.set_xticks([]); axP.set_yticks([])
fig.colorbar(img, ax=axP, shrink=0.8, pad=0.02)
slipmk = axP.scatter([], [], s=260, facecolors="none", edgecolors="k", lw=2)
# traces
axW.plot(tb, Lb[:, 2], color=BLUE, lw=2, alpha=0.35, label="50 N grip, holds")
lw, = axW.plot([], [], color=RED, lw=3, label="15 N grip, slips")
axW.set_xlim(T0, T1); axW.set_ylim(-2, 45); axW.set_ylabel("wrist force (N)")
axW.legend(loc="upper left", frameon=False, fontsize=12)
axW.set_title("wrist F/T sensor", loc="left", fontsize=14, weight="bold")
axT.plot(tb, Lb[:, 4] * 100, color=BLUE, lw=2, alpha=0.35)
lt, = axT.plot([], [], color=GREEN, lw=3)
axT.axhline(10, color=GREEN, ls=":", lw=1.5); axT.text(T1 - 2, 11, "alarm level", color=GREEN, ha="right", fontsize=11)
axT.set_xlim(T0, T1); axT.set_ylim(0, 105); axT.set_ylabel("% of grip load on\nlagging taxels"); axT.set_xlabel("ms since pull start")
axT.set_title("fingertip tactile sensor", loc="left", fontsize=14, weight="bold")
for a in (axW, axT):
    a.spines[["top", "right"]].set_visible(False)
cur = [a.axvline(T0, color="0.5", lw=1) for a in (axW, axT)]
marks = {}
for i, (k, lab, c) in enumerate(EV):
    x = ev[k] * 1000
    ls = [a.axvline(x, color=c, ls="--", lw=2, visible=False) for a in (axW, axT)]
    tx = axW.text(x + 2 if x < 150 else x - 2, 43 - 6 * i if x < 150 else 6, f"{lab}  {x:.0f} ms", color=c, fontsize=12, weight="bold", visible=False, va="top", ha="left" if x < 150 else "right")
    marks[k] = (x, ls + [tx])
lead = fig.text(0.5, 0.025, "", fontsize=17, weight="bold", ha="center")

def draw(t):
    i = int(np.argmin(abs(ta - t)))
    clock.set_text(f"t = {t:4.0f} ms")
    rel = La[i, 9] * 1000
    handle.set_x(-6 - rel)
    fn, util, sl = Ta[i, 0], Ta[i, 2], Ta[i, 3]
    for p, row in enumerate(dots):
        for j, c in enumerate(row):
            k = p * 50 + j * M.NY + M.NY // 2
            c.set_color("0.8" if fn[k] < 0.01 else (RED if sl[k] > 0.5 else GREEN))
    u = np.where(fn[:50] > 0.01, util[:50], np.nan).reshape(M.NX, M.NY).T
    img.set_data(u)
    s = sl[:50].reshape(M.NX, M.NY).T
    yy, xx = np.nonzero((s > 0.5) & (fn[:50].reshape(M.NX, M.NY).T > 0.01))
    slipmk.set_offsets(np.c_[xx, yy] if len(xx) else np.empty((0, 2)))
    m = ta <= t
    lw.set_data(ta[m], La[m, 2]); lt.set_data(ta[m], La[m, 4] * 100)
    for c in cur: c.set_xdata([t])
    for k, (x, arts) in marks.items():
        for a in arts: a.set_visible(t >= x)
    if t >= marks["t_loss"][0]:
        lead.set_text(f"tactile warned {marks['t_loss'][0]-marks['det_tac_fast10'][0]:.0f} ms before the handle left the fingers, wrist F/T {marks['t_loss'][0]-marks['det_wrist'][0]:.0f} ms")
    return []

ani = FuncAnimation(fig, draw, frames=frames, blit=False)
ani.save("social/slip_video.mp4", writer=FFMpegWriter(fps=30, bitrate=8000, codec="libx264", extra_args=["-pix_fmt", "yuv420p"]))
draw(T1); fig.savefig("social/slip_video_last.png")
draw(95); fig.savefig("social/slip_video_mid.png")
