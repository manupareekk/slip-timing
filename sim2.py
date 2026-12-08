"""Run one drawer pull; log wrist F/T + taxels; run online slip detectors (+ optional grip reflex)."""
import numpy as np, mujoco
from scipy.signal import butter, sosfilt, sosfilt_zi
import model2 as M2
from setups import GRIPPERS, TASKS

DRAWERS = {
    # name: xml params + opening resistance (latch detent force over first latch_d metres, rail viscous c)
    "light":     dict(mass=1.5, damp=3.0,  fric=2.0, latch=0.0,  latch_d=0.01),
    "heavy_sc":  dict(mass=8.0, damp=40.0, fric=6.0, latch=30.0, latch_d=0.010),
}
SAMPLE_HZ = 1000
WRIST_LPF_HZ = 30


class WristDetector:
    """Detect a drop of filtered wrist pull force below its running max."""
    def __init__(self, sigma, rng, k=5.0, gate=0.0):
        self.sigma, self.rng, self.gate = sigma, rng, gate
        self.sos = butter(2, WRIST_LPF_HZ, fs=SAMPLE_HZ, output="sos")
        self.zi = None
        wn = sosfilt(self.sos, rng.standard_normal(200000))[1000:]
        self.thr = max(k * sigma * wn.std(), 0.02)
        self.fmax, self.t = -1e9, None

    def step(self, t, f, active):
        y = f + self.sigma * self.rng.standard_normal()
        if self.zi is None:
            self.zi = sosfilt_zi(self.sos) * y
        yf, self.zi = sosfilt(self.sos, [y], zi=self.zi)
        yf = yf[0]
        if active:
            self.fmax = max(self.fmax, yf)
            if self.t is None and t >= self.gate and self.fmax > 1.0 and yf < self.fmax - self.thr:
                self.t = t
        return yf


class RatioDetector:
    """Wrist pull force / (2 x commanded grip) = average friction use. Needs an assumed mu."""
    def __init__(self, mu_assumed, safety=0.8):
        self.lim, self.t = mu_assumed * safety, None

    def step(self, t, f_filt, grip, active):
        if active and self.t is None and f_filt / (2 * grip) > self.lim:
            self.t = t


class TactileDetector:
    """Partial-slip detector from the measured shear-displacement field (no friction coefficient needed).
    Under full stick every contacting taxel has the same shear displacement; when the low-pressure
    edge taxels slip their displacement saturates below the stuck centre."""
    def __init__(self, rng, npad, kt, rate_hz=1000, latency=0.0, sigma_s=0.0005, sigma_f=0.005, thr=0.05, lag=0.15, smin=0.045):
        self.rng, self.period, self.lat = rng, 1.0 / rate_hz, latency
        self.npad, self.kt, self.ss, self.sf, self.thr, self.lag, self.smin = npad, kt, sigma_s, sigma_f, thr, lag, smin
        self.next, self.t, self.feat = rng.uniform(0, self.period), None, 0.0

    def step(self, t, delta, fn, active):
        if t + 1e-9 < self.next:
            return self.feat
        self.next = t + self.period
        d = np.abs(self.kt * delta + self.ss * self.rng.standard_normal(delta.shape))
        f = fn + self.sf * self.rng.standard_normal(fn.shape)
        feat = 0.0
        for pad in (slice(0, self.npad), slice(self.npad, None)):
            dp, fp = d[pad], f[pad]
            c = fp > 0.03
            if c.sum() < 4:
                continue
            dmax = np.percentile(dp[c], 90)
            if dmax < self.smin:
                continue
            lag = c & (dp < (1 - self.lag) * dmax)
            feat = max(feat, fp[lag].sum() / fp[c].sum())
        self.feat = feat
        if active and self.t is None and feat > self.thr:
            self.t = t + self.lat
        return feat


def run(gripper="franka_hand", task="drawer_softclose", grip=15.0, v=0.2, mu_jit=1.0, sigma_w=0.05, reflex=None,
        open_to=0.06, seed=0, log=True, settle=0.3):
    """reflex: None or dict(detector=..., latency=s, tau=s, boost=N)"""
    G, P = GRIPPERS[gripper], TASKS[task]
    mu = G["mu"] * P["mu_scale"] * mu_jit
    m = mujoco.MjModel.from_xml_string(M2.build_xml(G, P, mu))
    d = mujoco.MjData(m)
    rng = np.random.default_rng(seed)
    jid = lambda n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]
    vid = lambda n: m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]
    qdx, vdx, qhx, vhx = jid("dx"), vid("dx"), jid("hx"), vid("hx")
    npad = G["nx"] * G["ny"]
    NT = 2 * npad
    names = [f"t{s}{i}" for s in "ul" for i in range(npad)]
    qtt = np.array([jid("tt" + n[1:]) for n in names]); vtt = np.array([vid("tt" + n[1:]) for n in names])
    gid2tax = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "g" + n[1:]): k for k, n in enumerate(names)}
    sens_adr = m.sensor_adr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, "ft_f")]
    dofdx = vdx
    loss_disp = min(0.015, (G["nx"] - 1) / 2 * G["pitch"] + P["handle_hx"] - 0.001)
    kt = G["kt"]
    det = dict(wrist=WristDetector(sigma_w, rng),
               wrist_est=WristDetector(1.0, rng),
               wrist_gated=WristDetector(sigma_w, rng, gate=settle + 0.08),
               tac_fast=TactileDetector(rng, npad, kt, 1000, 0.002),
               tac_fast10=TactileDetector(rng, npad, kt, 1000, 0.002, thr=0.10),
               tac_cam=TactileDetector(rng, npad, kt, 30, 0.015))
    ratio = RatioDetector(G["mu"])
    dt = m.opt.timestep
    sub = int(round(1 / (SAMPLE_HZ * dt)))
    t_pull0 = settle
    t_end = settle + 0.08 + open_to / v + 0.3
    grip_cmd, grip_target, trig_t = grip, grip, None
    gt = dict(t_first=None, t_inc=None, t_gross=None, t_loss=None, t_open=None)
    rows, taxlog = [], []
    fn = np.zeros(NT); ft = np.zeros(NT)
    x_hand0 = d.qpos[qhx]
    step = 0
    while d.time < t_end:
        t = d.time
        # pull command: smooth accel over 80 ms then constant v
        tp = max(0.0, t - t_pull0)
        ta = 0.08
        s = v * (tp * tp / (2 * ta)) if tp < ta else v * (tp - ta / 2)
        d.ctrl[0] = x_hand0 + s
        # grip with optional reflex boost (first-order rise)
        if reflex and trig_t is not None and t >= trig_t + reflex["latency"]:
            grip_target = reflex["boost"]
            grip_cmd += (grip_target - grip_cmd) * dt / reflex["tau"]
        d.ctrl[1] = d.ctrl[2] = grip_cmd
        # drawer opening resistance: detent/catch spring over first latch_d
        x = d.qpos[qdx]
        if P["prof"] == "lin":
            fc = P["catch"] * max(0.0, 1 - x / P["catch_d"])
        else:
            fc = P["catch"] * np.exp(-x / P["catch_d"])
        d.qfrc_applied[dofdx] = -fc - (P["mass"] * 9.81 if P["gravity"] else 0.0)
        mujoco.mj_step(m, d)
        step += 1
        if step % sub:
            continue
        t = d.time
        # contacts
        fn[:] = 0; ft[:] = 0
        f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            k = gid2tax.get(c.geom1, gid2tax.get(c.geom2))
            if k is None:
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            fw = c.frame.reshape(3, 3).T @ f6[:3]
            fn[k] += f6[0]; ft[k] += abs(fw[0])
        vrel = d.qvel[vhx] + d.qvel[vtt] - d.qvel[vdx]
        delta = d.qpos[qtt]
        incon = fn > 0.01
        util = np.where(incon, ft / (mu * np.maximum(fn, 1e-9)), 0)
        slipping = incon & (np.abs(vrel) > 1e-3) & (util > 0.95)
        load = fn.sum()
        slip_frac = fn[slipping].sum() / load if load > 0 else 1.0
        fwrist = d.sensordata[sens_adr]          # x-force parent->hand in site frame (pull load)
        active = t > t_pull0 + 0.005
        rel_disp = (d.qpos[qhx] - x_hand0) - (d.qpos[qdx])  # hand travel minus drawer travel
        if active:
            if gt["t_first"] is None and slipping.any():
                gt["t_first"] = t
            if gt["t_inc"] is None and slip_frac >= 0.10:
                gt["t_inc"] = t
            if gt["t_gross"] is None and slip_frac > 0.9:
                gt["t_gross"] = t
            if gt["t_loss"] is None and (rel_disp > loss_disp or load < 0.1 * grip):
                gt["t_loss"] = t
            if gt["t_open"] is None and d.qpos[qdx] >= open_to:
                gt["t_open"] = t
        yf = {}
        for k2, D in det.items():
            if k2.startswith("wrist"):
                yf[k2] = D.step(t, fwrist, active)
            else:
                yf[k2] = D.step(t, delta, fn, active)
        ratio.step(t, yf["wrist"], grip_cmd, active)
        if reflex and trig_t is None:
            src = {"oracle": gt["t_inc"], "wrist_ratio": ratio.t}.get(reflex["detector"]) \
                if reflex["detector"] in ("oracle", "wrist_ratio") else det[reflex["detector"]].t
            if src is not None:
                trig_t = src
        if log:
            rows.append((t - t_pull0, fwrist, yf["wrist"], yf["wrist_est"], yf["tac_fast"], slip_frac, load,
                         d.qpos[qdx], d.qpos[qhx] - x_hand0, rel_disp, grip_cmd, incon.sum()))
            taxlog.append(np.stack([fn, ft, util, slipping.astype(float), delta]))
        if gt["t_loss"] is not None and t > gt["t_loss"] + 0.1:
            break
        if gt["t_open"] is not None and t > gt["t_open"] + 0.05:
            break
    rel = lambda x: None if x is None else x - t_pull0
    out = dict(gripper=gripper, task=task, grip=grip, v=v, mu=mu, mu_jit=mu_jit, sigma_w=sigma_w,
               **{k: rel(val) for k, val in gt.items()},
               **{"det_" + k: rel(D.t) for k, D in det.items()},
               det_wrist_ratio=rel(ratio.t),
               success=gt["t_open"] is not None and gt["t_loss"] is None,
               reflex_trig=rel(trig_t))
    if log:
        out["log"] = np.array(rows)
        out["tax"] = np.array(taxlog)
    return out
