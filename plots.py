import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import sim, model as M

def timeline(fn="timeline.png", v=0.2, mu=0.8):
    a = sim.run("heavy_sc", 15, v, mu=mu, open_to=0.08)   # slips
    b = sim.run("heavy_sc", 50, v, mu=mu, open_to=0.08)   # holds
    fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    for r, c, lab in ((a, "C3", "grip 15 N (slips off)"), (b, "C0", "grip 50 N (holds)")):
        L = r["log"]; t = L[:, 0] * 1000
        ax[0].plot(t, L[:, 2], c, lw=2, label=f"wrist F/T, {lab}")
        ax[0].plot(t, L[:, 3], c, lw=0.6, alpha=0.4)
        ax[1].plot(t, L[:, 5] * 100, c, lw=2, label=lab)
        ax[2].plot(t, L[:, 4], c, lw=2, label=lab)
    ev = [("t_first", "first edge taxel slips", "0.6"), ("t_inc", "10% of load slipping", "k"),
          ("det_tac_fast", "tactile alarm (1 kHz)", "g"), ("t_gross", "gross slip", "m"),
          ("det_wrist", "wrist drop alarm", "C1"), ("t_loss", "handle out of jaws", "r")]
    for n, (k, lab, c) in enumerate(ev):
        if a[k] is not None:
            for x in ax:
                x.axvline(a[k] * 1000, color=c, ls="--", lw=1)
            ax[0].text(a[k] * 1000 + 1, ax[0].get_ylim()[1] * (0.97 - 0.12 * (n % 3)), f"{lab}\n{a[k]*1000:.0f} ms", color=c, fontsize=8, va="top")
    ax[0].set_ylabel("wrist pull force (N)\nthick: ATI-class 0.05 N noise\nthin: 1 N noise")
    ax[1].set_ylabel("% of grip load\non slipping taxels")
    ax[2].set_ylabel("tactile estimate:\nload share on lagging taxels")
    ax[2].axhline(0.05, color="g", lw=0.8)
    ax[2].set_xlabel("ms since pull start")
    ax[0].legend(loc="center right", fontsize=8); ax[1].legend(fontsize=8)
    ax[0].set_xlim(0, 260)
    fig.suptitle(f"Heavy soft-close drawer, same pull ({v} m/s, mu {mu}): slipping grasp vs held grasp")
    fig.tight_layout(); fig.savefig(fn, dpi=130)
    return a, b

def pads(a, fn="pads.png"):
    L, T = a["log"], a["tax"]; t = L[:, 0]
    times = [("before slip", (a["t_first"] or 0.03) - 0.015), ("first edge slip", a["t_first"]),
             ("10% load slipping", a["t_inc"]), ("gross slip", a["t_gross"])]
    fig, ax = plt.subplots(2, 4, figsize=(13, 5.5))
    for j, (lab, x) in enumerate(times):
        i = np.argmin(abs(t - x))
        u = T[i, 2, :50].reshape(M.NX, M.NY).T; s = T[i, 3, :50].reshape(M.NX, M.NY).T
        fnm = T[i, 0, :50].reshape(M.NX, M.NY).T
        im = ax[0, j].imshow(np.where(fnm > 0.01, u, np.nan), vmin=0, vmax=1, cmap="viridis", origin="lower")
        ax[0, j].set_title(f"{lab}\n{x*1000:.0f} ms, wrist {L[i,1]:.1f} N", fontsize=9)
        ax[1, j].imshow(np.where(fnm > 0.01, s, np.nan), vmin=0, vmax=1, cmap="Reds", origin="lower")
        for r in ax[:, j]:
            r.set_xticks([]); r.set_yticks([])
    ax[0, 0].set_ylabel("friction use |Ft|/(mu Fn)"); ax[1, 0].set_ylabel("slipping taxels (red)")
    fig.colorbar(im, ax=ax[0, :].tolist(), shrink=0.8)
    fig.suptitle("Upper fingertip pad (10x5 taxels, pull direction left-right): edges slip first")
    fig.savefig(fn, dpi=130, bbox_inches="tight")

if __name__ == "__main__":
    a, b = timeline()
    pads(a)
    print({k: a[k] for k in a if k.startswith(("t_", "det_"))})
    print({k: b[k] for k in b if k.startswith(("t_", "det_"))})
