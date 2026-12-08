"""4:5 social cut: Panda close-ups of 15 N (slips) vs 50 N (holds), one wrist-force trace, captions in 3 steps."""
import pickle, sys, numpy as np, matplotlib, mujoco
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter
import model as M
from arm_scene import Arm, taxel_geoms, HX, HZ
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 15})
z = np.load("_ab.npz"); La, Ta, Lb, Tb = z["la"], z["ta"], z["lb"], z["tb"]; ev = pickle.load(open("_aev.pkl", "rb"))
ta, tb = La[:, 0] * 1000, Lb[:, 0] * 1000
T_TAC, T_WR, T_LOSS = (ev[k] * 1000 for k in ("det_tac_fast10", "det_wrist", "t_loss"))
RED, BLUE, GREEN, ORANGE = "#d7191c", "#2c7bb6", "#1a9850", "#e66101"

CAP = ["Same pull, two grips.\nThe wrist force looks the same.",
       f"{T_TAC:.0f} ms: slip spreads across the 15 N pad.\nTactile sensing flags it.",
       f"{T_WR:.0f} ms: the wrist force finally drops.",
       f"{T_LOSS:.0f} ms: the handle is gone.",
       f"Warning before the handle left:\nfingertip {T_LOSS - T_TAC:.0f} ms, wrist {T_LOSS - T_WR:.0f} ms"]
seq = []
def run(a, b, cap): seq.extend((t, cap) for t in np.arange(a, b))
def hold(t, n, cap): seq.extend([(t, cap)] * n)
run(-20, T_TAC, 0); hold(T_TAC, 55, 1)
run(T_TAC, T_WR, 1); hold(T_WR, 45, 2)
run(T_WR, T_LOSS, 2); hold(T_LOSS, 45, 3)
run(T_LOSS, 230, 3); hold(230, 75, 4)

arm = Arm(); arm.ik(np.array([HX, 0, HZ]), 500)
W, H = 540, 600
ren = mujoco.Renderer(arm.m, H, W)
cam = mujoco.MjvCamera(); cam.lookat[:] = [HX - 0.015, 0, HZ]; cam.distance = 0.21; cam.azimuth = 70; cam.elevation = -12
opt = mujoco.MjvOption(); opt.geomgroup[1] = opt.geomgroup[5] = 0

fig = plt.figure(figsize=(9, 11.25), dpi=120, facecolor="white")
cap = fig.text(0.05, 0.955, "", fontsize=25, weight="bold", va="top", linespacing=1.3)
axA = fig.add_axes([0.0, 0.40, 0.5, 0.445]); axB = fig.add_axes([0.5, 0.40, 0.5, 0.445])
ims, badge, pads, frames_ = [], [], [], []
for a, lab, c, T in ((axA, "15 N grip", RED, Ta), (axB, "50 N grip", BLUE, Tb)):
    ims.append(a.imshow(np.zeros((H, W, 3), np.uint8))); a.axis("off")
    a.text(0.05, 0.96, lab, transform=a.transAxes, fontsize=22, weight="bold", color=c, va="top")
    badge.append(a.text(0.05, 0.88, "", transform=a.transAxes, fontsize=18, weight="bold", color=c, va="top"))
    pa = fig.add_axes([a.get_position().x0 + 0.27, 0.415, 0.2, 0.09])
    pads.append(pa.imshow(np.ones((M.NY, M.NX, 3)), interpolation="nearest")); pa.set_xticks([]); pa.set_yticks([])
    pa.set_title("fingertip pad (red = slipping)", fontsize=12, color="0.25", pad=4)
    frames_.append(pa)
axW = fig.add_axes([0.13, 0.10, 0.82, 0.26])
axW.plot([], [])
lb_, = axW.plot([], [], color=BLUE, lw=3.5, label="50 N grip")
la_, = axW.plot([], [], color=RED, lw=3.5, label="15 N grip")
axW.set_xlim(-20, 230); axW.set_ylim(-2, 48); axW.set_ylabel("wrist force (N)"); axW.set_xlabel("ms since pull start")
axW.spines[["top", "right"]].set_visible(False)
marks = []
for x, lab, c in ((T_TAC, "fingertip", GREEN), (T_WR, "wrist", ORANGE), (T_LOSS, "lost", RED)):
    marks.append((x, axW.axvline(x, color=c, ls="--", lw=2.5, visible=False),
                  axW.text(x + 2, 46, f"{lab}\n{x:.0f} ms", color=c, fontsize=13, weight="bold", va="top", visible=False)))
foot = fig.text(0.5, 0.02, "MuJoCo sim. The Panda replays the hand motion of a taxel-pad run.\nSensor noise, rates and pad values are assumptions.",
                fontsize=11.5, color="0.4", ha="center", va="bottom")

COL = {"none": (0.85, 0.85, 0.85), "stuck": (0.10, 0.60, 0.31), "slip": (0.84, 0.10, 0.11)}
def pad_img(T, i):
    fn, sl = T[i, 0, :50], T[i, 3, :50]
    img = np.empty((M.NY, M.NX, 3))
    for j in range(M.NX):
        for y in range(M.NY):
            k = j * M.NY + y
            img[y, j] = COL["none"] if fn[k] < 0.01 else (COL["slip"] if sl[k] > 0.5 else COL["stuck"])
    return img

def finger(rel):
    return 0.006 if rel < 0.0145 else max(0.0, 0.006 - (rel - 0.0145) * 0.5)

def render(L, T, i):
    arm.pose(L[i, 8], max(L[i, 7], 0.0), finger(L[i, 9]))
    ren.update_scene(arm.d, cam, opt); taxel_geoms(ren.scene, arm, 0, T[i, 0], T[i, 3])
    return ren.render()

def draw(k):
    t, c = seq[k]
    i = int(np.argmin(abs(ta - t))); j = int(np.argmin(abs(tb - t)))
    cap.set_text(CAP[c])
    ims[0].set_data(render(La, Ta, i)); ims[1].set_data(render(Lb, Tb, j))
    pads[0].set_data(pad_img(Ta, i)); pads[1].set_data(pad_img(Tb, j))
    hot = c == 1
    for s in frames_[0].spines.values(): s.set_edgecolor("0.6"); s.set_linewidth(1)
    badge[0].set_text("slipped off" if t >= T_LOSS else "")
    badge[1].set_text("holding" if t >= T_LOSS else "")
    la_.set_data(ta[ta <= t], La[ta <= t, 2]); lb_.set_data(tb[tb <= t], Lb[tb <= t, 2])
    for x, ln, tx in marks: ln.set_visible(t >= x); tx.set_visible(t >= x)
    if c == 0 and t > 30 and not axW.get_legend(): axW.legend(loc="upper left", frameon=False, fontsize=13)
    return []

if __name__ == "__main__":
    print(len(seq), "frames", len(seq) / 30, "s")
    if "preview" in sys.argv:
        for k in (60, 140, 330, len(seq) - 1):
            draw(k); fig.savefig(f"_v_{k}.png")
    else:
        FuncAnimation(fig, draw, frames=len(seq), blit=False).save(
            "social/slip_video_vertical.mp4", writer=FFMpegWriter(fps=30, bitrate=8000, codec="libx264", extra_args=["-pix_fmt", "yuv420p"]))
