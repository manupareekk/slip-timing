"""Re-run the featured 50 N (held) pull and save its event times to _bev.pkl."""
import pickle, sys, os
sys.path.insert(0, os.getcwd())
import sim
b = sim.run("heavy_sc", 50.0, v=0.2, open_to=0.08, seed=0, log=False)
pickle.dump({k: v for k, v in b.items() if k.startswith(("t_", "det_"))}, open("_bev.pkl", "wb"))
print({k: v for k, v in b.items() if k.startswith(("t_", "det_"))})
