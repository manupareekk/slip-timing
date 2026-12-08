"""Social video: Franka Panda replaying the featured runs side by side, 15 N grip (slips) vs 50 N grip (holds)."""
import pickle, sys, numpy as np, matplotlib, mujoco
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter
from arm_scene import Arm, taxel_geoms, HX, HZ
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 13})
z = np.load("_ab.npz"); La, Ta, Lb, Tb = z["la"], z["ta"], z["lb"], z["tb"]; ev = pickle.load(open("_aev.pkl", "rb"))
ta, tb = La[:, 0] * 1000, Lb[:, 0] * 1000
T0, T1 = -20, 262
frames = np.concatenate([np.arange(T0, T1 + 1), np.full(45, T1)])
GREEN, ORANGE, RED, BLUE = "#1a9850", "#e66101", "#d7191c", "#2c7bb6"
EV = [("det_tac_fast10", "tactile alarm", GREEN), ("det_wrist", "wrist F/T alarm", ORANGE), ("t_loss", "handle out", RED)]

arm = Arm(); arm.ik(np.array([HX, 0, HZ]), 500)
W, H = 960, 540
ren = mujoco.Renderer(arm.m, H, W)
cam = mujoco.MjvCamera(); cam.lookat[:] = [HX - 0.02, 0, HZ]; cam.distance = 0.25; cam.azimuth = 70; cam.elevation = -12
opt = mujoco.MjvOption(); opt.geomgroup[1] = opt.geomgroup[5] = 0

fig = plt.figure(figsize=(16, 9), dpi=120, facecolor="white")
gs = fig.add_gridspec(2, 2, height_ratios=[1.45, 1], left=0.05, right=0.97, top=0.865, bottom=0.115, hspace=0.18, wspace=0.12)
axA, axB = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])
axW, axT = fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[1, 1])
fig.text(0.03, 0.945, "Same arm, same pull. Which grip is slipping?", fontsize=24, weight="bold")
fig.text(0.03, 0.905, "Franka Panda, heavy soft-close drawer, 0.2 m/s pull, 33x slow motion, cabinet hidden", fontsize=14, color="0.3")
clock = fig.text(0.97, 0.935, "", fontsize=26, ha="right", weight="bold", family="DejaVu Sans Mono")
ims = []
for a, lab, c in ((axA, "15 N grip", RED), (axB, "50 N grip", BLUE)):
    ims.append(a.imshow(np.zeros((H, W, 3), np.uint8))); a.axis("off")
    a.text(0.02, 0.95, lab, transform=a.transAxes, fontsize=17, weight="bold", color=c, va="top", bbox=dict(fc="white", ec="none", alpha=0.85))
status = [axA.text(0.98, 0.95, "", transform=axA.transAxes, fontsize=15, weight="bold", color=RED, va="top", ha="right"),
          axB.text(0.98, 0.95, "", transform=axB.transAxes, fontsize=15, weight="bold", color=BLUE, va="top", ha="right")]
axB.text(0.98, 0.04, "taxels:  green stuck   red slipping   grey no contact", transform=axB.transAxes, ha="right",
         fontsize=12, color="0.15", bbox=dict(fc="white", ec="none", alpha=0.8))

axW.plot(tb, Lb[:, 2], color=BLUE, lw=2.5, label="50 N grip")
lw, = axW.plot([], [], color=RED, lw=3, label="15 N grip")
axW.set_xlim(T0, T1); axW.set_ylim(-2, 45); axW.set_ylabel("wrist force (N)")
axW.legend(loc="upper right", frameon=False, fontsize=12)
axW.set_title("wrist F/T sensor: both look the same until ~100 ms", loc="left", fontsize=14, weight="bold")
axT.plot(tb, Lb[:, 4] * 100, color=BLUE, lw=2.5)
lt, = axT.plot([], [], color=RED, lw=3)
axT.axhline(10, color=GREEN, ls=":", lw=1.5); axT.text(T1 - 2, 12, "alarm level", color=GREEN, ha="right", fontsize=11)
axT.set_xlim(T0, T1); axT.set_ylim(0, 105); axT.set_ylabel("% grip load on\nlagging taxels")
axT.set_title("fingertip tactile sensor: 15 N grip flagged at 90 ms", loc="left", fontsize=14, weight="bold")
for a in (axW, axT):
    a.spines[["top", "right"]].set_visible(False); a.set_xlabel("ms since pull start")
bw = [axW.plot([], [], color=BLUE, lw=0)[0]]
cur = [a.axvline(T0, color="0.5", lw=1) for a in (axW, axT)]
marks = {}
for i, (k, lab, c) in enumerate(EV):
    x = ev[k] * 1000
    arts = [a.axvline(x, color=c, ls="--", lw=2, visible=False) for a in (axW, axT)]
    arts.append(axT.text(x + 2, 98 - 13 * i if k != "t_loss" else 98, f"{lab} {x:.0f} ms", color=c, fontsize=12, weight="bold", visible=False, va="top"))
    marks[k] = (x, arts)
lead = fig.text(0.5, 0.035, "", fontsize=17, weight="bold", ha="center")
fig.text(0.5, 0.008, "MuJoCo sim. The Panda replays the hand and handle motion of the taxel-pad runs. "
         "Sensor noise, rates and pad values are assumptions.", fontsize=11, color="0.4", ha="center")

def finger(rel):
    return 0.006 if rel < 0.0145 else max(0.0, 0.006 - (rel - 0.0145) * 0.5)

def render(L, T, i):
    arm.pose(L[i, 8], max(L[i, 7], 0.0), finger(L[i, 9]))
    ren.update_scene(arm.d, cam, opt); taxel_geoms(ren.scene, arm, 0, T[i, 0], T[i, 3])
    return ren.render()

def draw(t):
    i = int(np.argmin(abs(ta - t))); j = int(np.argmin(abs(tb - t)))
    clock.set_text(f"t = {t:4.0f} ms")
    ims[0].set_data(render(La, Ta, i)); ims[1].set_data(render(Lb, Tb, j))
    rel = La[i, 9] * 1000
    status[0].set_text("handle left the fingers" if t >= marks["t_loss"][0] else (f"slipped {rel:.0f} mm" if rel >= 1 else ""))
    status[1].set_text(f"drawer open {max(Lb[j, 7], 0) * 1000:.0f} mm" if Lb[j, 7] > 0.001 else "")
    m = ta <= t; mb = tb <= t
    lw.set_data(ta[m], La[m, 2]); lt.set_data(ta[m], La[m, 4] * 100)
    for c in cur: c.set_xdata([t])
    for k, (x, arts) in marks.items():
        for a in arts: a.set_visible(t >= x)
    if t >= marks["t_loss"][0]:
        lead.set_text(f"15 N grip: tactile warned {marks['t_loss'][0]-marks['det_tac_fast10'][0]:.0f} ms before the handle left the fingers, "
                      f"wrist F/T {marks['t_loss'][0]-marks['det_wrist'][0]:.0f} ms")
    return []

if __name__ == "__main__":
    if "preview" in sys.argv:
        for t in (60, 130, 262):
            draw(t); fig.savefig(f"_prev_{t}.png")
    else:
        FuncAnimation(fig, draw, frames=frames, blit=False).save(
            "social/slip_video_panda.mp4", writer=FFMpegWriter(fps=30, bitrate=9000, codec="libx264", extra_args=["-pix_fmt", "yuv420p"]))
