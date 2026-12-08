"""Multi-gripper x multi-task sweep. Grip is set as a safety factor over the estimated grip needed to hold the task."""
import itertools, json, sys
from multiprocessing import Pool
import sim2
from setups import GRIPPERS, TASKS

SF = [0.6, 0.9, 1.3, 1.8, 2.6]
V = [0.1, 0.25]
MUJ = [0.8, 1.2]
DETS = ["oracle", "tac_fast", "tac_fast10", "tac_cam", "wrist", "wrist_est", "wrist_ratio"]


def needed_grip(g, t, v):
    G, P = GRIPPERS[g], TASKS[t]
    pull = P["catch"] + P["fric"] + P["damp"] * v + P["mass"] * v / 0.08 + (P["mass"] * 9.81 if P["gravity"] else 0)
    return pull / (2 * G["mu"] * P["mu_scale"])


def one(kw):
    r = sim2.run(log=False, **kw)
    r.update(reflex=kw.get("reflex"))
    return r


if __name__ == "__main__":
    stage = sys.argv[1]
    if stage == "detect":
        jobs, meta = [], []
        for g, t, sf, v, mj in itertools.product(GRIPPERS, TASKS, SF, V, MUJ):
            need = needed_grip(g, t, v)
            grip = min(sf * need, GRIPPERS[g]["fmax"])
            jobs.append(dict(gripper=g, task=t, grip=grip, v=v, mu_jit=mj, seed=0))
            meta.append(dict(sf=sf, need=need, clipped=sf * need > GRIPPERS[g]["fmax"]))
    else:
        base = [r for r in json.load(open("detect2.json")) if r["t_loss"] is not None and not r["clipped"]]
        jobs = [dict(gripper=r["gripper"], task=r["task"], grip=r["grip"], v=r["v"], mu_jit=r["mu_jit"], seed=0,
                     reflex=dict(detector=dn, latency=0.005, tau=GRIPPERS[r["gripper"]]["tau"],
                                 boost=float(GRIPPERS[r["gripper"]]["fmax"])))
                for r in base for dn in DETS]
        meta = [dict(sf=r["sf"], need=r["need"], clipped=r["clipped"]) for r in base for _ in DETS]
    with Pool(8) as p:
        out = p.map(one, jobs, chunksize=1)
    for r, m in zip(out, meta):
        r.update(m)
    json.dump(out, open(f"{stage}2.json", "w"), indent=0)
    print(stage, len(out))
