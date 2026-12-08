"""4:5 social cut: one 15 N Panda pull, fingertip vs wrist signal on one timeline, captions in steps."""
import pickle, sys, numpy as np, matplotlib, mujoco
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter
import model as M
from arm_scene import Arm, taxel_geoms, HX, HZ
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 15})
z = np.load("_ab.npz"); L, T = z["la"], z["ta"]; ev = pickle.load(open("_aev.pkl", "rb"))
ts = L[:, 0] * 1000
T_TAC, T_WR, T_LOSS = (ev[k] * 1000 for k in ("det_tac_fast10", "det_wrist", "t_loss"))
RED, GREEN, ORANGE, INK = "#d7191c", "#1a9850", "#e66101", "#222222"

CAP = ["A Panda pulls a heavy drawer\nwith a 15 N grip.",
       f"{T_TAC:.0f} ms: the fingertip says it's slipping.\nThe wrist force still looks normal.",
       f"{T_WR:.0f} ms: the wrist force starts dropping.\nNow the wrist sees a problem.",
       f"{T_LOSS:.0f} ms: the handle is out of the fingers.",
       f"Warning before the handle left:\nfingertip {T_LOSS - T_TAC:.0f} ms, wrist {T_LOSS - T_WR:.0f} ms"]
seq = []
def run(a, b, cap): seq.extend((t, cap) for t in np.arange(a, b))
def hold(t, n, cap): seq.extend([(t, cap)] * n)
run(-20, T_TAC, 0); hold(T_TAC, 60, 1)
run(T_TAC, T_WR, 1); hold(T_WR, 50, 2)
run(T_WR, T_LOSS, 2); hold(T_LOSS, 45, 3)
run(T_LOSS, 230, 3); hold(230, 75, 4)

arm = Arm(); arm.ik(np.array([HX, 0, HZ]), 500)
W, H = 1080, 513
ren = mujoco.Renderer(arm.m, H, W)
cam = mujoco.MjvCamera(); cam.lookat[:] = [HX - 0.01, 0, HZ]; cam.distance = 0.19; cam.azimuth = 70; cam.elevation = -12
opt = mujoco.MjvOption(); opt.geomgroup[1] = opt.geomgroup[5] = 0

fig = plt.figure(figsize=(9, 11.25), dpi=120, facecolor="white")
cap = fig.text(0.05, 0.965, "", fontsize=25, weight="bold", va="top", linespacing=1.3)
axI = fig.add_axes([0.0, 0.47, 1.0, 0.38]); im = axI.imshow(np.zeros((H, W, 3), np.uint8)); axI.axis("off")
axI.text(0.03, 0.95, "15 N grip", transform=axI.transAxes, fontsize=22, weight="bold", color=RED, va="top")
badge = axI.text(0.03, 0.83, "", transform=axI.transAxes, fontsize=18, weight="bold", color=RED, va="top")
pa = fig.add_axes([0.74, 0.49, 0.22, 0.08]); pim = pa.imshow(np.ones((M.NY, M.NX, 3)), interpolation="nearest")
pa.set_xticks([]); pa.set_yticks([]); pa.set_title("fingertip pad: red = slipping", fontsize=12, color="0.25", pad=4)

axT = fig.add_axes([0.13, 0.29, 0.82, 0.13]); axW = fig.add_axes([0.13, 0.105, 0.82, 0.13], sharex=axT)
lt, = axT.plot([], [], color=GREEN, lw=3.5); lw_, = axW.plot([], [], color=ORANGE, lw=3.5)
axT.axhline(10, color="0.5", ls=":", lw=1.5); axT.text(228, 13, "alarm level", color="0.45", fontsize=11, ha="right")
axT.set_ylim(0, 100); axT.set_ylabel("% of grip\nslipping"); axW.set_ylim(-2, 33); axW.set_ylabel("pull force\n(N)")
axT.set_xlim(-20, 230); axW.set_xlabel("ms since pull start"); plt.setp(axT.get_xticklabels(), visible=False)
axT.set_title("Fingertip sensor", loc="left", fontsize=16, weight="bold", color=GREEN)
axW.set_title("Wrist force sensor", loc="left", fontsize=16, weight="bold", color=ORANGE)
for a in (axT, axW): a.spines[["top", "right"]].set_visible(False)
marks = []
for ax, x, lab, c in ((axT, T_TAC, "slipping", GREEN), (axW, T_WR, "problem", ORANGE)):
    marks.append((x, [ax.axvline(x, color=c, ls="--", lw=2.5, visible=False),
                      ax.text(x - 3, 0.93 if ax is axT else 0.5, f"{lab}\n{x:.0f} ms", transform=ax.get_xaxis_transform(), color=c, fontsize=13,
                              weight="bold", va="top", ha="right", visible=False)]))
loss = [a.axvline(T_LOSS, color=RED, lw=2.5, visible=False) for a in (axT, axW)]
loss.append(axT.text(T_LOSS + 3, 0.93, f"handle out\n{T_LOSS:.0f} ms", transform=axT.get_xaxis_transform(), color=RED,
                     fontsize=13, weight="bold", va="top", visible=False))
marks.append((T_LOSS, loss))
fig.text(0.5, 0.012, "MuJoCo sim. The Panda replays the hand motion of a taxel-pad run.\nSensor noise, rates and pad values are assumptions.",
         fontsize=11.5, color="0.4", ha="center", va="bottom")

COL_NONE, COL_STUCK, COL_SLIP = (0.85, 0.85, 0.85), (0.10, 0.60, 0.31), (0.84, 0.10, 0.11)
def pad_img(i):
    fn, sl = T[i, 0, :50], T[i, 3, :50]; img = np.empty((M.NY, M.NX, 3))
    for j in range(M.NX):
        for y in range(M.NY):
            k = j * M.NY + y
            img[y, j] = COL_NONE if fn[k] < 0.01 else (COL_SLIP if sl[k] > 0.5 else COL_STUCK)
    return img

def finger(rel):
    return 0.006 if rel < 0.0145 else max(0.0, 0.006 - (rel - 0.0145) * 0.5)

def draw(k):
    t, c = seq[k]; i = int(np.argmin(abs(ts - t)))
    cap.set_text(CAP[c])
    arm.pose(L[i, 8], max(L[i, 7], 0.0), finger(L[i, 9]))
    ren.update_scene(arm.d, cam, opt); taxel_geoms(ren.scene, arm, 0, T[i, 0], T[i, 3]); im.set_data(ren.render())
    pim.set_data(pad_img(i)); badge.set_text("slipped off the handle" if t >= T_LOSS else "")
    m = ts <= t; lt.set_data(ts[m], L[m, 4] * 100); lw_.set_data(ts[m], L[m, 2])
    for x, arts in marks:
        for a in arts: a.set_visible(t >= x)
    return []

if __name__ == "__main__":
    print(len(seq), "frames", len(seq) / 30, "s")
    if "preview" in sys.argv:
        for k in (60, 140, 230, len(seq) - 1):
            draw(k); fig.savefig(f"_v_{k}.png")
    else:
        FuncAnimation(fig, draw, frames=len(seq), blit=False).save(
            "social/slip_video_vertical.mp4", writer=FFMpegWriter(fps=30, bitrate=8000, codec="libx264", extra_args=["-pix_fmt", "yuv420p"]))
