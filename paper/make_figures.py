"""Paper figures (PDF) from detect2.json, reflex2.json and the featured-run logs _ab.npz/_aev.pkl/_bev.pkl.
Run from the repo root: python paper/make_figures.py"""
import json, pickle, os, sys, numpy as np, pandas as pd, matplotlib
sys.path.insert(0, os.getcwd())
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams.update({"savefig.bbox": "tight", "savefig.pad_inches": 0.02, "font.family": "serif", "font.size": 8, "axes.spines.top": False, "axes.spines.right": False,
                     "pdf.fonttype": 42, "axes.titlesize": 8})
OUT = "paper/figures/"
G, LG, P, O, B, RED, BLUE = "#1a9850", "#91cf60", "#7b3294", "#e66101", "#8c510a", "#d7191c", "#2c7bb6"
R = pd.DataFrame(json.load(open("detect2.json"))); S = R[R.t_loss.notna()]
F = pd.DataFrame(json.load(open("reflex2.json"))); F["det"] = F.reflex.apply(lambda r: r["detector"])
SENS = [("det_tac_fast10", "tac_fast10", "Tactile 1 kHz", G), ("det_tac_cam", "tac_cam", "Tactile 30 fps", LG),
        ("det_wrist_ratio", "wrist_ratio", "Wrist/grip ratio", P), ("det_wrist", "wrist", "Wrist drop (0.05 N)", O),
        ("det_wrist_est", "wrist_est", "Wrist drop (1 N)", B)]
GR = {"franka_hand": "Franka Hand", "robotiq_2f85": "Robotiq 2F-85", "so_arm_jaw": "SO-ARM jaw",
      "finray_tpu": "Fin-ray TPU", "digit_gel": "DIGIT-like gel"}
TK = {"drawer_light": "light drawer", "drawer_softclose": "soft-close drawer", "cabinet_magnet": "magnetic cabinet",
      "jug_lift": "jug lift", "tight_book": "tight book", "unplug": "unplug", "wet_handle": "wet handle"}

# Fig 1: featured run
z = np.load("_ab.npz"); La, Lb, Ta = z["la"], z["lb"], z["ta"]
ev = pickle.load(open("_aev.pkl", "rb")); bev = pickle.load(open("_bev.pkl", "rb"))
fig, (a1, a2) = plt.subplots(2, 1, figsize=(3.4, 3.6), sharex=True, gridspec_kw=dict(height_ratios=[1.4, 1]))
a1.plot(Lb[:, 0] * 1e3, Lb[:, 2], color=BLUE, lw=1.2, label="50 N grip (held)")
a1.plot(La[:, 0] * 1e3, La[:, 2], color=RED, lw=1.2, label="15 N grip (slipped)")
for k, c in [("det_tac_fast10", G), ("det_wrist", O), ("t_loss", RED)]:
    for ax in (a1, a2):
        ax.axvline(ev[k] * 1e3, color=c, ls="--", lw=0.8)
a1.axvline(bev["det_wrist"] * 1e3, color=BLUE, ls=":", lw=0.8)
a1.text(ev["det_tac_fast10"] * 1e3 - 2, 2, "tactile\nalarm", color=G, ha="right", fontsize=6.5)
a1.text(ev["det_wrist"] * 1e3 + 2, 2, "wrist\nalarm", color=O, fontsize=6.5)
a1.text(ev["t_loss"] * 1e3 + 2, 2, "loss", color=RED, fontsize=6.5)
a1.text(bev["det_wrist"] * 1e3 + 2, 36, "wrist alarm\n(50 N, held)", color=BLUE, fontsize=6.5)
a1.set_ylabel("filtered wrist pull force (N)"); a1.legend(frameon=False, loc="upper left", fontsize=6.5)
a1.set_ylim(0, 1.05 * max(Lb[Lb[:, 0] < 0.26, 2].max(), 44))
a2.plot(La[:, 0] * 1e3, La[:, 5] * 100, color="k", lw=1.2, label="true slip share")
a2.plot(La[:, 0] * 1e3, La[:, 4] * 100, color=G, lw=1.0, label="tactile feature")
a2.axhline(10, color="0.5", lw=0.6); a2.set_ylim(0, 105)
a2.set_ylabel("% of normal load"); a2.set_xlabel("time since pull start (ms)"); a2.set_xlim(0, 260)
a2.legend(frameon=False, fontsize=6, loc="upper left")
fig.tight_layout(); fig.savefig(OUT + "fig_featured.pdf"); plt.close(fig)

# Fig 2: pad slip maps (pad 0, 10x5) at four times
import model as M
t_idx = lambda t: int(np.argmin(abs(La[:, 0] - t)))
times = [("first slip", ev["t_first"]), ("tactile alarm", ev["det_tac_fast10"]), ("wrist alarm", ev["det_wrist"])]
fig, axs = plt.subplots(1, 3, figsize=(3.4, 1.5))
for ax, (lab, t) in zip(axs, times):
    i = t_idx(t); fn, sl = Ta[i, 0, :M.NX * M.NY], Ta[i, 3, :M.NX * M.NY]
    img = np.where(fn.reshape(M.NX, M.NY) > 0.03, 0.5 + 0.5 * sl.reshape(M.NX, M.NY), 0).T
    ax.imshow(img, cmap=matplotlib.colors.ListedColormap(["white", "#cfe8f3", RED]), vmin=0, vmax=1, origin="lower")
    ax.set_xticks([]); ax.set_yticks([]); ax.set_title(f"{lab}\n{t * 1e3:.0f} ms", fontsize=7)
    for s in ax.spines.values(): s.set_visible(True)
fig.tight_layout(); fig.savefig(OUT + "fig_pad.pdf"); plt.close(fig)

# Fig 3: warning distributions
fig, ax = plt.subplots(figsize=(3.4, 2.0))
data = [((S.t_loss - S[d]) * 1e3).dropna() for d, *_ in SENS]
bp = ax.boxplot(data, vert=False, whis=(10, 90), showfliers=False, patch_artist=True, widths=0.55)
for patch, (*_, c) in zip(bp["boxes"], SENS): patch.set_facecolor(c); patch.set_alpha(0.8)
for m in bp["medians"]: m.set_color("k")
ax.set_yticks(range(1, len(SENS) + 1)); ax.set_yticklabels([s[2] for s in SENS]); ax.invert_yaxis()
ax.set_xlabel("warning before loss (ms)"); ax.axvline(0, color="0.5", lw=0.6)
fig.tight_layout(); fig.savefig(OUT + "fig_warning.pdf"); plt.close(fig)

# Fig 4: heatmap of extra tactile warning over wrist drop
H = S.assign(d=(S.det_wrist - S.det_tac_fast10) * 1e3).groupby(["gripper", "task"]).d.median().unstack()
H = H.loc[list(GR), list(TK)]
fig, ax = plt.subplots(figsize=(3.4, 2.1))
im = ax.imshow(H.values, cmap="Greens", vmin=0)
for i in range(H.shape[0]):
    for j in range(H.shape[1]):
        v = H.values[i, j]
        ax.text(j, i, "--" if np.isnan(v) else f"{v:.0f}", ha="center", va="center", fontsize=6.5,
                color="w" if v > np.nanmax(H.values) * 0.6 else "k")
ax.set_xticks(range(len(TK))); ax.set_xticklabels(TK.values(), rotation=40, ha="right")
ax.set_yticks(range(len(GR))); ax.set_yticklabels(GR.values())
cb = fig.colorbar(im, ax=ax, fraction=0.04); cb.set_label("ms", fontsize=7)
for s in ax.spines.values(): s.set_visible(False)
fig.tight_layout(); fig.savefig(OUT + "fig_heatmap.pdf"); plt.close(fig)

# Fig 5: reflex rescue by gripper
RS = [("oracle", "Oracle", "0.6")] + [(rk, lab, c) for _, rk, lab, c in SENS]
fig, ax = plt.subplots(figsize=(3.4, 1.9))
w = 0.13
for k, (rk, lab, c) in enumerate(RS):
    vals = [100 * F[(F.det == rk) & (F.gripper == g)].success.mean() for g in GR]
    ax.bar(np.arange(len(GR)) + (k - 2.5) * w, vals, w, color=c, label=lab)
nb = [int(((F.det == "oracle") & (F.gripper == g)).sum()) for g in GR]
ax.set_xticks(range(len(GR))); ax.set_xticklabels([f"{v.replace(' ', chr(10), 1)}\n(n={n})" for v, n in zip(GR.values(), nb)], fontsize=6)
ax.set_ylabel("rescued slips (%)")
ax.set_ylim(0, 105); ax.legend(frameon=False, fontsize=5.5, ncol=3, loc="lower left", bbox_to_anchor=(0, 1.0))
fig.set_size_inches(3.4, 2.3)
fig.tight_layout(); fig.savefig(OUT + "fig_reflex.pdf"); plt.close(fig)
print(H.round(0)); print({g: int(((F.det == 'oracle') & (F.gripper == g)).sum()) for g in GR})
