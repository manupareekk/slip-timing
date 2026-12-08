"""Featured run for the social video/graphics: heavy soft-close drawer, 15 N (slips) vs 50 N (holds)."""
import pickle, numpy as np, sim
a = sim.run("heavy_sc", 15.0, v=0.2, open_to=0.08, seed=0)
b = sim.run("heavy_sc", 50.0, v=0.2, open_to=0.08, seed=0)
np.savez_compressed("_ab.npz", la=a["log"], ta=a["tax"], lb=b["log"], tb=b["tax"])
pickle.dump({k: v for k, v in a.items() if k.startswith(("t_", "det_"))}, open("_aev.pkl", "wb"))
