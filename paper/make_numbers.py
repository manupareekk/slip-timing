"""Compute every number quoted in the paper from the result files and write numbers.tex (LaTeX macros) + numbers.json.
Run from the repo root: python paper/make_numbers.py"""
import json, pickle, sys, os
import numpy as np, pandas as pd
from scipy.stats import wilcoxon
sys.path.insert(0, os.getcwd())
from setups import GRIPPERS

OUT = "paper"
R = pd.DataFrame(json.load(open("detect2.json")))
F = pd.DataFrame(json.load(open("reflex2.json"))); F["det"] = F.reflex.apply(lambda r: r["detector"])
R["slipped"] = R.t_loss.notna()
S, H = R[R.slipped], R[~R.slipped]
Q = R[R.t_inc.isna()]          # true slip stayed under 10% of grip load
Z = R[R.t_first.isna()]        # no taxel slipped at all
DET = {"tac": "det_tac_fast10", "cam": "det_tac_cam", "ratio": "det_wrist_ratio", "wrist": "det_wrist", "jt": "det_wrist_est"}
RFX = {"oracle": "oracle", "tac": "tac_fast10", "cam": "tac_cam", "ratio": "wrist_ratio", "wrist": "wrist", "jt": "wrist_est"}
ms = lambda x: x * 1000.0
N = {}
N["nRuns"] = len(R); N["nSlip"] = len(S); N["nHeld"] = len(H); N["nHeldLow"] = len(Q); N["nNoSlip"] = len(Z)
N["pctCapped"] = 100 * R.clipped.mean()
N["pctCappedSOARM"] = 100 * R[R.gripper == "so_arm_jaw"].clipped.mean()
N["nSlipSOARM"] = int((S.gripper == "so_arm_jaw").sum())
N["nReflexBase"] = int((F.det == "oracle").sum()); N["nReflexRuns"] = len(F)
w10 = ms(S.t_loss - S.t_inc)
N["winMed"] = w10.median()
cell = S.assign(w=w10).groupby(["gripper", "task"]).w.median()
N["winCellMin"], N["winCellMax"] = cell.min(), cell.max()
N["winCellMinWhere"], N["winCellMaxWhere"] = "/".join(cell.idxmin()), "/".join(cell.idxmax())
N["firstToTenMed"] = ms(S.t_inc - S.t_first).median()
N["tenToGrossMed"] = ms(S.t_gross - S.t_inc).median()
N["grossToLossMed"] = ms(S.t_loss - S.t_gross).median()
rng = np.random.default_rng(0)
def boot_med(x, B=2000):
    x = np.asarray(x.dropna()); b = np.median(rng.choice(x, (B, len(x))), axis=1)
    return np.percentile(b, 2.5), np.percentile(b, 97.5)
for k, d in DET.items():
    w = ms(S.t_loss - S[d])
    N[f"{k}Caught"] = 100 * (S[d] < S.t_loss).mean()  # alarm strictly before loss
    N[f"{k}AfterTen"] = ms(S[d] - S.t_inc).median()
    N[f"{k}Warn"] = w.median(); N[f"{k}WarnPten"] = w.quantile(0.1); N[f"{k}WarnPninety"] = w.quantile(0.9)
    lo, hi = boot_med(w); N[f"{k}WarnLo"], N[f"{k}WarnHi"] = lo, hi
    N[f"{k}Early"] = 100 * (w > 0).sum() / len(S)
    N[f"{k}FANoSlip"] = 100 * Z[d].notna().mean()
    N[f"{k}FALow"] = 100 * Q[d].notna().mean()
    N[f"{k}FAHeld"] = 100 * H[d].notna().mean()
# paired tactile vs wrist drop on runs where both fired
P = S[[DET["tac"], DET["wrist"], DET["ratio"]]].dropna(subset=[DET["tac"], DET["wrist"]])
diff = ms(P[DET["wrist"]] - P[DET["tac"]])
N["pairN"] = len(P); N["pairDiffMed"] = diff.median(); N["pairTacFirst"] = 100 * (diff > 0).mean()
N["pairP"] = wilcoxon(diff).pvalue
# per task / per gripper medians
for key in ["task", "gripper"]:
    for name, g in S.groupby(key):
        for k in ["tac", "wrist", "ratio"]:
            N[f"{key}:{name}:{k}"] = ms(g.t_loss - g[DET[k]]).median()
N["tasksTacBeatsWrist"] = int(sum(N[f"task:{t}:tac"] > N[f"task:{t}:wrist"] for t in S.task.unique()))
N["nTasks"] = S.task.nunique()
# wet handle
W = S[S.task == "wet_handle"]; FW = F[F.task == "wet_handle"]
N["wetN"] = len(W)
for k, d in DET.items():
    N[f"wet{k}Caught"] = int((W[d] < W.t_loss).sum())
    fr = FW[FW.det == RFX[k]]; N[f"wet{k}Saved"] = int(fr.success.sum()); N["wetReflexN"] = len(fr)
# reflex
for k, r in RFX.items():
    N[f"rfx{k}"] = 100 * F[F.det == r].success.mean()
    N[f"rfxFinray{k}"] = 100 * F[(F.det == r) & (F.gripper == "finray_tpu")].success.mean()
N["nReflexSOARM"] = int(((F.det == "oracle") & (F.gripper == "so_arm_jaw")).sum())
N["rfxFinrayN"] = int(((F.det == "oracle") & (F.gripper == "finray_tpu")).sum())
# featured run (v1 pad model, heavy soft-close drawer, 15 N vs 50 N)
ev = pickle.load(open("_aev.pkl", "rb"))
for k in ["t_first", "t_inc", "t_gross", "t_loss", "det_tac_fast10", "det_tac_fast", "det_wrist", "det_wrist_est", "det_wrist_ratio"]:
    N["feat:" + k] = ms(ev[k])
z = np.load("_ab.npz"); La, Lb = z["la"], z["lb"]
i = np.argmin(abs(La[:, 0] - ev["det_tac_fast10"])); j = np.argmin(abs(Lb[:, 0] - ev["det_tac_fast10"]))
N["featWristAtTac15"], N["featWristAtTac50"] = La[i, 2], Lb[j, 2]
N["featWarnTac"] = N["feat:t_loss"] - N["feat:det_tac_fast10"]; N["featWarnWrist"] = N["feat:t_loss"] - N["feat:det_wrist"]
N["featWristGapAtTac"] = N["featWristAtTac50"] - N["featWristAtTac15"]
N["featSlipFracAtTac"] = 100 * La[i, 5]
if os.path.exists("_bev.pkl"):
    for k, v in pickle.load(open("_bev.pkl", "rb")).items():
        N["held:" + k] = None if v is None else ms(v)
seen = {}
json.dump(N, open(f"{OUT}/numbers.json", "w"), indent=1, default=float)

DIG = dict(zip("0123456789", ["Zero", "One", "Two", "Three", "Four", "Five", "Six", "Seven", "Eight", "Nine"]))
def mac(k):
    s = "".join(w[:1].upper() + w[1:] for w in k.replace(":", "_").split("_")) if (":" in k or "_" in k) else k
    return "".join(DIG.get(c, c) for c in s if c.isalnum())
with open(f"{OUT}/numbers.tex", "w") as f:
    f.write("% Auto-generated by paper/make_numbers.py from detect2.json, reflex2.json, _aev.pkl, _ab.npz. Do not edit.\n")
    for k, v in N.items():
        if isinstance(v, str) or v is None:
            continue
        if k == "pairP":
            val = "10^{-6}" if v < 1e-6 else f"{v:.2g}"
        else:
            val = f"{v:.1f}" if k == "featWristGapAtTac" else f"{v:.0f}"
        f.write(f"\\newcommand{{\\n{mac(k)}}}{{{val}}}\n")
for k, v in N.items():
    print(k, v if isinstance(v, str) or v is None else round(float(v), 4))

# parameter tables straight from setups.py
from setups import TASKS
GN = {"franka_hand": "Franka Hand", "robotiq_2f85": "Robotiq 2F-85", "so_arm_jaw": "SO-ARM jaw",
      "finray_tpu": "Fin-ray TPU", "digit_gel": "DIGIT-like gel"}
with open(f"{OUT}/tab_grippers.tex", "w") as f:
    f.write("% Auto-generated from setups.py by paper/make_numbers.py\n\\begin{tabular}{lcccccccc}\n\\toprule\n"
            "Gripper & Taxels/pad & Pitch & $R$ & $k_n$ & $k_t$ & $\\mu$ & $F_{\\max}$ & $\\tau$\\\\\n"
            " & & (mm) & (mm) & (N/m) & (N/m) & & (N) & (ms)\\\\\n\\midrule\n")
    for g, G in GRIPPERS.items():
        f.write(f"{GN[g]} & ${G['nx']}\\times{G['ny']}$ & {G['pitch']*1e3:g} & {G['dome_r']*1e3:g} & {G['kn']:g} & {G['kt']:g} & "
                f"{G['mu']:g} & {G['fmax']:g} & {G['tau']*1e3:g} \\\\\n")
    f.write("\\bottomrule\n\\end{tabular}\n")
with open(f"{OUT}/tab_tasks.tex", "w") as f:
    f.write("% Auto-generated from setups.py by paper/make_numbers.py\n\\begin{tabular}{lcccccc}\n\\toprule\n"
            "Task & Mass (kg) & Damping (N\\,s/m) & Friction (N) & Catch (N) & Gravity & $\\mu$ scale\\\\\n\\midrule\n")
    for t, T in TASKS.items():
        f.write(f"{t.replace('_', chr(92) + '_')} & {T['mass']:g} & {T['damp']:g} & {T['fric']:g} & {T['catch']:g} & "
                f"{'yes' if T['gravity'] else 'no'} & {T['mu_scale']:g} \\\\\n")
    f.write("\\bottomrule\n\\end{tabular}\n")
print({k: v for k, v in TASKS["drawer_softclose"].items()}, list(GRIPPERS["franka_hand"]))
