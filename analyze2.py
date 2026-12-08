import json, numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
D = {"det_tac_fast10": "tactile 1 kHz", "det_tac_cam": "camera tactile 30 fps",
     "det_wrist_ratio": "wrist/grip ratio", "det_wrist": "wrist F/T drop 0.05 N", "det_wrist_est": "wrist drop 1 N"}
R = pd.DataFrame(json.load(open("detect2.json")))
R["slipped"] = R.t_loss.notna()
S, H = R[R.slipped], R[~R.slipped]
Q = R[R.t_inc.isna()]  # true slip stayed under 10%
ms = lambda x: (x * 1000)
print(f"runs {len(R)}, slipped {len(S)}, held {len(H)}, held with <10% true slip {len(Q)}")
print(f"runs where needed grip exceeded gripper max: {R.clipped.mean():.0%}")

def table(S, H, Q):
    rows = []
    for d, n in D.items():
        w = ms(S.t_loss - S[d])
        rows.append(dict(detector=n, caught=f"{S[d].notna().mean():.0%}", ms_after_10pct=ms(S[d] - S.t_inc).median(),
                         warning_ms=w.median(), warning_p10=w.quantile(0.1), early_enough=f"{(w > 0).sum() / len(S):.0%}",
                         alarms_held=f"{Q[d].notna().mean():.0%}" if len(Q) else "-"))
    return pd.DataFrame(rows).round(0)
print("\nall gripper x task:\n" + table(S, H, Q).to_markdown(index=False))
print("\nwindow 10% slip -> lost (ms, median) by gripper x task:")
print(S.assign(w=ms(S.t_loss - S.t_inc)).pivot_table(index="gripper", columns="task", values="w", aggfunc="median").round(0).to_markdown())
print("\nheld rate by gripper x task:")
print(R.assign(h=~R.slipped).pivot_table(index="gripper", columns="task", values="h", aggfunc="mean").mul(100).round(0).to_markdown())
for key in ["task", "gripper"]:
    print(f"\nmedian warning before loss (ms) by {key}; alarm rate on held (<10% slip) in brackets:")
    rows = {}
    for k, g in R.groupby(key):
        s, q = g[g.slipped], g[g.t_inc.isna()]
        rows[k] = {n: f"{ms(s.t_loss - s[d]).median():.0f} ({q[d].notna().mean():.0%})" if len(q) else f"{ms(s.t_loss - s[d]).median():.0f} (-)"
                   for d, n in D.items()} | {"n slip/held": f"{len(s)}/{len(q)}", "10%->lost": f"{ms(s.t_loss - s.t_inc).median():.0f}"}
    print(pd.DataFrame(rows).T.to_markdown())
try:
    F = pd.DataFrame(json.load(open("reflex2.json")))
    F["det"] = F.reflex.apply(lambda r: r["detector"])
    order = ["oracle", "tac_fast", "tac_fast10", "tac_cam", "wrist_ratio", "wrist", "wrist_est"]
    for key in ["gripper", "task"]:
        P = F.pivot_table(index=key, columns="det", values="success", aggfunc="mean")[order]
        P["n"] = F[F.det == "oracle"].groupby(key).size()
        print(f"\nreflex rescue rate by {key} (5 ms latency, own rise time, boost to own max):")
        print(P.map(lambda x: f"{x:.0%}" if x <= 1 else int(x)).to_markdown())
    print("\noverall rescue:", F.groupby("det").success.mean()[order].map("{:.0%}".format).to_dict())
    R2 = F
except FileNotFoundError:
    R2 = None
# figure: warning before loss, tactile vs wrist drop, per task, coloured by gripper
fig, axs = plt.subplots(1, 2, figsize=(13, 4.6), sharey=True)
tasks = list(dict.fromkeys(R.task)); grs = list(dict.fromkeys(R.gripper))
for ax, d in zip(axs, ["det_tac_fast10", "det_wrist"]):
    for j, g in enumerate(grs):
        for i, t in enumerate(tasks):
            s = S[(S.task == t) & (S.gripper == g)]
            if len(s):
                w = ms(s.t_loss - s[d]).dropna()
                ax.scatter(np.full(len(w), i + (j - 2) * 0.13), w, s=12, color=f"C{j}", label=g if i == 0 else None)
    ax.axhline(0, color="k", lw=0.8)
    ax.set_xticks(range(len(tasks))); ax.set_xticklabels(tasks, rotation=25, fontsize=8)
    ax.set_title(f"warning before object lost: {D[d]}")
axs[0].set_ylabel("ms (negative = alarm after loss or never)"); axs[0].legend(fontsize=7)
fig.tight_layout(); fig.savefig("warning_by_task.png", dpi=130)
