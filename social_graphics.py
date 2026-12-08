import json, numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 14, "axes.spines.top": False, "axes.spines.right": False})
GREEN, LGREEN, PURPLE, ORANGE, BROWN, RED, BLUE = "#1a9850", "#91cf60", "#7b3294", "#e66101", "#8c510a", "#d7191c", "#2c7bb6"
R = pd.DataFrame(json.load(open("detect2.json"))); S = R[R.t_loss.notna()]; Z = R[R.t_first.isna()]
F = pd.DataFrame(json.load(open("reflex2.json"))); F["det"] = F.reflex.apply(lambda r: r["detector"])
SENS = [("det_tac_fast10", "tac_fast10", "Fingertip tactile, 1 kHz", GREEN),
        ("det_tac_cam", "tac_cam", "Camera tactile, 30 fps", LGREEN),
        ("det_wrist_ratio", "wrist_ratio", "Wrist force / grip force", PURPLE),
        ("det_wrist", "wrist", "Wrist F/T force drop", ORANGE),
        ("det_wrist_est", "wrist_est", "Joint-torque estimate", BROWN)]
FOOT = "MuJoCo sim, 700 pulls, 5 grippers x 7 tasks. Sensor noise, rates and gripper values are assumptions."

def head(fig, title, sub, foot=FOOT):
    fig.text(0.05, 0.93, title, fontsize=25, weight="bold")
    fig.text(0.05, 0.875, sub, fontsize=15, color="0.3")
    fig.text(0.05, 0.025, foot, fontsize=11, color="0.45")

# 1: wrist cannot tell
z = np.load("_ab.npz"); La, Lb = z["la"], z["lb"]
import pickle; ev = pickle.load(open("_aev.pkl", "rb"))
fig, ax = plt.subplots(figsize=(12, 7.5), dpi=150); fig.subplots_adjust(top=0.8, bottom=0.14, left=0.09, right=0.96)
head(fig, "The wrist can't tell a slipping grip from a firm one", "Wrist force on the same heavy-drawer pull. 15 N grip slips off, 50 N grip holds.",
     "MuJoCo sim, Franka-style jaw with 10x5 taxel pads, 0.2 m/s pull. Wrist noise 0.05 N (assumed).")
ax.plot(Lb[:, 0] * 1000, Lb[:, 2], color=BLUE, lw=3, label="50 N grip, holds")
ax.plot(La[:, 0] * 1000, La[:, 2], color=RED, lw=3, label="15 N grip, slips off")
for k, lab, c, y in [("t_first", "first fingertip edge slips", "0.4", 41), ("det_tac_fast10", "tactile alarm", GREEN, 33),
                     ("det_wrist", "wrist alarm", ORANGE, 37), ("t_loss", "handle out of fingers", RED, 29)]:
    x = ev[k] * 1000; ax.axvline(x, color=c, ls="--", lw=1.8); ax.text(x + 2, y, f"{lab}\n{x:.0f} ms", color=c, fontsize=12, weight="bold", va="top")
ax.axvspan(ev["t_first"] * 1000, 92, color="0.9", zorder=0)
ax.text((ev["t_first"] * 1000 + 92) / 2, 2, "within 1 N for\n40 ms of slip", ha="center", fontsize=12, color="0.3")
ax.set_xlim(0, 260); ax.set_ylim(0, 44); ax.set_xlabel("ms since pull start"); ax.set_ylabel("wrist pull force (N)")
ax.legend(loc="upper left", frameon=False, bbox_to_anchor=(0, 0.75))
fig.savefig("social/1_wrist_cannot_tell.png"); plt.close(fig)

# 2: race
fig, ax = plt.subplots(figsize=(12, 7.5), dpi=150); fig.subplots_adjust(top=0.8, bottom=0.19, left=0.3, right=0.9)
head(fig, "How much warning each sensor gives before a grip fails", f"{len(S)} simulated slips across 5 grippers and 7 tasks. Bar = median, line = 10th to 90th percentile.")
for i, (d, _, lab, c) in enumerate(SENS):
    w = ((S.t_loss - S[d]) * 1000).dropna(); y = len(SENS) - 1 - i
    ax.barh(y, w.median(), color=c, height=0.62)
    ax.plot([w.quantile(0.1), w.quantile(0.9)], [y, y], color="k", lw=1.5)
    fa = Z[d].notna().mean()
    ax.text(w.quantile(0.9) + 4, y, f"{w.median():.0f} ms   (false alarms {fa:.0%})", va="center", fontsize=13)
ax.set_yticks(range(len(SENS))); ax.set_yticklabels([s[2] for s in SENS][::-1], fontsize=14)
ax.set_xlabel("ms between alarm and object leaving the fingers"); ax.set_xlim(0, 330)
fig.text(0.05, 0.065, "False alarm = fired on a pull where no fingertip taxel slipped at all.", fontsize=12, color="0.3")
fig.savefig("social/2_warning_race.png"); plt.close(fig)

# 3: wet handle
W = S[S.task == "wet_handle"]; FW = F[F.task == "wet_handle"]
fig, ax = plt.subplots(figsize=(12, 7.5), dpi=150); fig.subplots_adjust(top=0.8, bottom=0.19, left=0.3, right=0.9)
head(fig, "Wet handle: the friction guess breaks", "Friction drops to 0.4x. Wrist force / grip only flags slip if you know the friction.")
for i, (d, rk, lab, c) in enumerate(SENS):
    y = len(SENS) - 1 - i; caught = W[d].notna().sum(); fr = FW[FW.det == rk]
    ax.barh(y, caught / len(W) * 100, color=c, height=0.62)
    ax.text(caught / len(W) * 100 + 2, y, f"caught {caught}/{len(W)},  grip reflex saved {int(fr.success.sum())}/{len(fr)}", va="center", fontsize=13)
ax.set_yticks(range(len(SENS))); ax.set_yticklabels([s[2] for s in SENS][::-1], fontsize=14)
ax.set_xlim(0, 160); ax.set_xticks([0, 25, 50, 75, 100]); ax.set_xlabel("% of wet-handle slips flagged before the handle was lost")
fig.text(0.05, 0.065, "Wrist force drop also fires on every pull that held, so it can't single out slip.", fontsize=12, color="0.3")
fig.savefig("social/3_wet_handle.png"); plt.close(fig)

# 4: heatmap extra warning tactile vs wrist F/T
S2 = S.assign(extra=(S.det_wrist - S.det_tac_fast10) * 1000)
P = S2.pivot_table(index="gripper", columns="task", values="extra", aggfunc="median")
N = S2.pivot_table(index="gripper", columns="task", values="extra", aggfunc="count")
H = R.assign(h=~R.slipped if "slipped" in R else R.t_loss.isna()).pivot_table(index="gripper", columns="task", values="h", aggfunc="mean")
gord = ["robotiq_2f85", "franka_hand", "digit_gel", "finray_tpu", "so_arm_jaw"]
gl = {"robotiq_2f85": "Robotiq 2F-85", "franka_hand": "Franka Hand", "digit_gel": "DIGIT-style gel tip", "finray_tpu": "Fin-ray TPU (UMI-like)", "so_arm_jaw": "SO-ARM jaw (AlohaMini)"}
tord = ["drawer_light", "drawer_softclose", "cabinet_magnet", "jug_lift", "tight_book", "unplug", "wet_handle"]
tl = ["light\ndrawer", "soft-close\ndrawer", "magnetic\ncabinet", "3 kg jug\nlift", "tight\nbook", "unplug\ncharger", "wet\nhandle"]
P, N = P.reindex(index=gord, columns=tord), N.reindex(index=gord, columns=tord)
fig, ax = plt.subplots(figsize=(13, 7.5), dpi=150); fig.subplots_adjust(top=0.8, bottom=0.16, left=0.21, right=0.99)
head(fig, "Tactile warns earlier on every gripper and task", "Extra ms of warning fingertip tactile gives over a wrist F/T force drop, median per cell.")
im = ax.imshow(P.values, cmap="Greens", vmin=0, vmax=110, aspect="auto")
for i in range(len(gord)):
    for j in range(len(tord)):
        v = P.values[i, j]
        ax.text(j, i, "no slips" if np.isnan(v) else f"+{v:.0f} ms\nn={int(N.values[i, j])}", ha="center", va="center", fontsize=12,
                color="white" if (not np.isnan(v) and v > 70) else "k")
ax.set_xticks(range(len(tord))); ax.set_xticklabels(tl, fontsize=12)
ax.set_yticks(range(len(gord))); ax.set_yticklabels([gl[g] for g in gord], fontsize=13)
ax.spines[:].set_visible(False); ax.tick_params(length=0)
fig.text(0.05, 0.065, "SO-ARM jaw needed more than its 25 N max in 87% of pulls: an early alarm can't help a gripper with no force left.", fontsize=12, color="0.3")
fig.savefig("social/4_gripper_task_heatmap.png"); plt.close(fig)
print(P.round(0).to_string())
