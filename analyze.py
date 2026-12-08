import json, numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
NAMES = {"det_tac_fast": "fingertip tactile 1 kHz (5% load lagging)",
         "det_tac_fast10": "fingertip tactile 1 kHz (10% load lagging)",
         "det_tac_cam": "camera tactile 30 fps (GelSight-style)",
         "det_wrist_ratio": "wrist force / grip force vs assumed mu 0.8",
         "det_wrist": "wrist F/T drop, 0.05 N noise",
         "det_wrist_est": "wrist force drop, 1 N noise (joint-torque estimate)"}
R = pd.DataFrame(json.load(open("detect.json")))
R["slipped"] = R.t_loss.notna()
S, H = R[R.slipped], R[~R.slipped]
rows = []
for d, n in NAMES.items():
    rows.append(dict(detector=n, caught=f"{S[d].notna().mean():.0%}",
                     ms_after_10pct_slip=round(((S[d] - S.t_inc) * 1000).median()),
                     ms_vs_gross_slip=round(((S[d] - S.t_gross) * 1000).median()),
                     warning_before_handle_lost_median=round(((S.t_loss - S[d]) * 1000).median()),
                     warning_min=round(((S.t_loss - S[d]) * 1000).min()),
                     alarms_on_held_grasps=f"{H[d].notna().mean():.0%}",
                     alarms_when_true_slip_stayed_under_10pct=f"{R[R.t_inc.isna()][d].notna().mean():.0%}"))
T = pd.DataFrame(rows)
print(f"slip runs {len(S)}, held runs {len(H)}, runs with <10% true slip {R.t_inc.isna().sum()}")
print("phase medians ms: first-edge->10%% %.0f, 10%%->gross %.0f, gross->lost %.0f" % (
    ((S.t_inc - S.t_first) * 1000).median(), ((S.t_gross - S.t_inc) * 1000).median(), ((S.t_loss - S.t_gross) * 1000).median()))
print(T.to_markdown(index=False))
print("\nby pull speed (median ms of warning before handle lost):")
print(S.groupby("v").apply(lambda g: pd.Series({n: ((g.t_loss - g[d]) * 1000).median() for d, n in NAMES.items()} | {"10% slip -> lost": ((g.t_loss - g.t_inc) * 1000).median()}), include_groups=False).round().T.to_markdown())
print("\nwrist ratio by true mu (assumed 0.8): caught / alarms on held")
print(pd.DataFrame({"caught": S.groupby("mu").det_wrist_ratio.apply(lambda x: x.notna().mean()),
                    "held alarms": H.groupby("mu").det_wrist_ratio.apply(lambda x: x.notna().mean())}).to_markdown())
# reflex
try:
    F = pd.DataFrame(json.load(open("reflex.json")))
    F["det"] = F.reflex.apply(lambda r: r["detector"]); F["tau"] = F.reflex.apply(lambda r: int(r["tau"] * 1000))
    P = F.pivot_table(index="det", columns="tau", values="success", aggfunc="mean")
    P.columns = [f"grip rise {c} ms" for c in P.columns]
    order = ["oracle", "tac_fast", "tac_fast10", "tac_cam", "wrist_ratio", "wrist", "wrist_est"]
    P = P.loc[[o for o in order if o in P.index]]
    print(f"\nreflex rescue rate over {F.groupby('det').size().iloc[0]//3} slipping pulls (5 ms controller latency, boost to 70 N):")
    print((P * 100).round().astype(int).astype(str).add("%").to_markdown())
except FileNotFoundError:
    pass
# chart: timeline of median event times per detector
fig, ax = plt.subplots(figsize=(10, 4.2))
ev = [("first edge taxel slips", S.t_first), ("10% of grip load slipping", S.t_inc), ("gross slip", S.t_gross), ("handle out of jaws", S.t_loss)]
evd = [(NAMES[d], S[d]) for d in NAMES]
items = ev[:2] + evd[:3] + [ev[2], evd[3], evd[4], evd[5], ev[3]]
for i, (n, x) in enumerate(items[::-1]):
    x = (x - S.t_inc) * 1000
    is_ev = any(n == e[0] for e in ev)
    ax.barh(i, x.quantile(0.75) - x.quantile(0.25), left=x.quantile(0.25), color="0.75" if is_ev else ("C2" if "tactile" in n else "C1"), height=0.6)
    ax.plot(x.median(), i, "k|", ms=14, mew=2)
    ax.text(x.quantile(0.75) + 3, i, f"{n}  ({x.median():+.0f} ms)", va="center", fontsize=8.5)
ax.set_yticks([]); ax.axvline(0, color="k", lw=0.8)
ax.set_xlabel("ms relative to 10% of grip load slipping (median, bar = middle 50% of runs)")
ax.set_title(f"When each sensor notices slip, {len(S)} slipping heavy-drawer pulls")
ax.set_xlim(-60, 220)
fig.tight_layout(); fig.savefig("lead_times.png", dpi=130)
