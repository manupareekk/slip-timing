import itertools, json, sys
from multiprocessing import Pool
import sim

def one(kw):
    r = sim.run(log=False, open_to=0.08, **kw)
    r.update(reflex=kw.get("reflex"))
    return r

if __name__ == "__main__":
    stage = sys.argv[1]
    if stage == "detect":
        jobs = [dict(drawer="heavy_sc", grip=g, v=v, mu=mu, seed=s)
                for g, v, mu, s in itertools.product([12, 15, 18, 22, 26, 30, 50], [0.1, 0.2, 0.35], [0.5, 0.8, 1.1], [0, 1])]
        jobs += [dict(drawer="light", grip=15, v=v, mu=mu, seed=s)
                 for v, mu, s in itertools.product([0.1, 0.2, 0.35], [0.5, 0.8, 1.1], [0, 1])]
    else:
        base = [r for r in json.load(open("detect.json")) if r["t_loss"] is not None and r["seed"] == 0] \
            if False else [r for r in json.load(open("detect.json")) if r["t_loss"] is not None]
        base = [r for r in base if r.get("seed", 0) == 0]
        jobs = [dict(drawer=r["drawer"], grip=r["grip"], v=r["v"], mu=r["mu"], seed=0,
                     reflex=dict(detector=dname, latency=0.005, tau=tau, boost=70.0))
                for r in base for dname in ["oracle", "tac_fast", "tac_fast10", "tac_cam", "wrist", "wrist_est", "wrist_ratio"]
                for tau in [0.01, 0.03, 0.1]]
    with Pool(8) as p:
        out = p.map(one, jobs, chunksize=1)
    for j, r in zip(jobs, out):
        r["seed"] = j["seed"]
    json.dump(out, open(f"{stage}.json", "w"), indent=0)
    print(stage, len(out))
