"""Gripper and task parameter sets. Gripper numbers marked (A) are assumptions, not datasheet values."""

GRIPPERS = {
    # pad: NX x NY taxels at pitch (m); dome_r: pad curvature (small = domed, large = flat);
    # kn/kt: per-taxel normal/shear stiffness (N/m); mu: pad friction on a typical handle;
    # fmax: max grip force (N); tau: grip-force rise time constant for a reflex (s)
    "franka_hand":  dict(nx=9,  ny=6, pitch=0.002, dome_r=0.05, kn=2000, kt=600,  mu=0.6,  fmax=70,  tau=0.08,
                         note="70 N continuous (datasheet); pad geometry/stiffness, rise time (A)"),
    "robotiq_2f85": dict(nx=11, ny=8, pitch=0.002, dome_r=0.08, kn=1500, kt=400,  mu=1.0,  fmax=235, tau=0.03,
                         note="20-235 N (datasheet); silicone pad stiffness, rise time (A)"),
    "so_arm_jaw":   dict(nx=8,  ny=5, pitch=0.002, dome_r=0.20, kn=8000, kt=4000, mu=0.35, fmax=25,  tau=0.05,
                         note="AlohaMini/SO-ARM100 printed jaw, STS3215 servo; force, PLA friction, rise time (A)"),
    "finray_tpu":   dict(nx=14, ny=6, pitch=0.003, dome_r=0.03, kn=400,  kt=120,  mu=1.0,  fmax=30,  tau=0.06,
                         note="UMI-style TPU fin-ray finger; all values (A)"),
    "digit_gel":    dict(nx=9,  ny=8, pitch=0.002, dome_r=0.015, kn=300, kt=150,  mu=1.1,  fmax=40,  tau=0.03,
                         note="DIGIT/GelSight-style domed gel on a parallel jaw; all values (A)"),
}

TASKS = {
    # object on a slide joint along the pull axis. mass kg, damp N s/m, fric N (Coulomb),
    # catch: breakaway force N with profile 'lin' (falls to 0 over catch_d) or 'exp' (decay length catch_d),
    # gravity: object weight acts against the pull (lift), handle_hx: half-width of grasped region along pull
    "drawer_light":   dict(mass=1.5, damp=3,  fric=2,  catch=0,  catch_d=0.01,  prof="lin", gravity=False, handle_hx=0.006, mu_scale=1.0),
    "drawer_softclose": dict(mass=8.0, damp=40, fric=6, catch=30, catch_d=0.010, prof="lin", gravity=False, handle_hx=0.006, mu_scale=1.0),
    "cabinet_magnet": dict(mass=2.5, damp=2,  fric=1,  catch=25, catch_d=0.003, prof="exp", gravity=False, handle_hx=0.006, mu_scale=1.0),
    "jug_lift":       dict(mass=3.0, damp=0,  fric=0,  catch=0,  catch_d=0.01,  prof="lin", gravity=True,  handle_hx=0.010, mu_scale=1.0),
    "tight_book":     dict(mass=0.8, damp=5,  fric=18, catch=10, catch_d=0.002, prof="lin", gravity=False, handle_hx=0.012, mu_scale=1.0),
    "unplug":         dict(mass=0.2,  damp=0, fric=3,  catch=35, catch_d=0.004, prof="lin", gravity=False, handle_hx=0.008, mu_scale=1.0),
    "wet_handle":     dict(mass=4.0, damp=20, fric=4,  catch=15, catch_d=0.010, prof="lin", gravity=False, handle_hx=0.006, mu_scale=0.4),
}
