"""Drawer-pull MuJoCo model: wrist F/T + brush-model fingertip pads (taxels)."""
import numpy as np

NX, NY = 10, 5          # taxels per pad (x = pull dir, y = along handle)
PITCH = 0.002           # 2 mm taxel pitch
DOME_R = 0.020          # pad dome radius (edges sit higher -> lower pressure)
KN, KT = 1000.0, 300.0   # per-taxel normal / tangential stiffness N/m
TAX_M = 5e-3
HANDLE_HZ = 0.006       # handle half-thickness (z)
HANDLE_HX = 0.006       # handle half-width along pull dir


def taxel_xy():
    xs = (np.arange(NX) - (NX - 1) / 2) * PITCH
    ys = (np.arange(NY) - (NY - 1) / 2) * PITCH
    return [(x, y) for x in xs for y in ys]


def build_xml(mu=0.8, drawer_mass=5.0, drawer_damp=5.0, drawer_fric=4.0, kp=3000.0):
    tax = []
    for side, sgn in (("u", 1), ("l", -1)):
        bodies = []
        for i, (x, y) in enumerate(taxel_xy()):
            sag = (x * x + y * y) / (2 * DOME_R)
            # taxel tip rest position relative to finger frame (finger frame at handle face)
            z = -sgn * (0.0012 - sag)  # tip protrudes 1.2mm at centre, less at edges
            c = 2 * np.sqrt(KN * TAX_M)
            bodies.append(f"""
          <body name="t{side}{i}" pos="{x:.5f} {y:.5f} {z:.5f}">
            <joint name="tn{side}{i}" type="slide" axis="0 0 1" stiffness="{KN}" damping="{c:.4f}" range="-0.006 0.006" limited="true"/>
            <joint name="tt{side}{i}" type="slide" axis="1 0 0" stiffness="{KT}" damping="{2*np.sqrt(KT*TAX_M):.4f}"/>
            <geom name="g{side}{i}" type="sphere" size="0.0008" mass="{TAX_M}" contype="1" conaffinity="0"
                  friction="{mu} 0.005 0.0001" condim="3" solref="0.0005 1" solimp="0.95 0.99 0.0002"/>
          </body>""")
        tax.append("".join(bodies))
    return f"""
<mujoco model="drawer_slip">
  <option timestep="0.0002" gravity="0 0 0" cone="elliptic" impratio="20" noslip_iterations="15" integrator="implicitfast"/>
  <worldbody>
    <body name="drawer" pos="0 0 0">
      <joint name="dx" type="slide" axis="1 0 0" damping="{drawer_damp}" frictionloss="{drawer_fric}" range="0 0.4" limited="true"/>
      <geom type="box" size="0.2 0.25 0.08" pos="-0.25 0 0" mass="{drawer_mass}" contype="0" conaffinity="0" rgba=".7 .55 .35 1"/>
      <geom name="handle" type="box" size="{HANDLE_HX} 0.05 {HANDLE_HZ}" pos="0.03 0 0" mass="0.05" contype="0" conaffinity="1"
            friction="{mu} 0.005 0.0001" rgba=".8 .8 .8 1"/>
    </body>
    <body name="hand" pos="0.03 0 0">
      <joint name="hx" type="slide" axis="1 0 0" damping="1"/>
      <site name="wrist" pos="0 0 0"/>
      <geom type="box" size="0.012 0.03 0.03" pos="0.045 0 0" mass="0.6" contype="0" conaffinity="0" rgba=".9 .9 .9 1"/>
      <body name="fu" pos="0 0 {HANDLE_HZ + 0.0015}">
        <joint name="fzu" type="slide" axis="0 0 1" range="-0.009 0.01" limited="true" damping="20"/>
        <geom type="box" size="0.011 0.006 0.003" pos="0 0 0.003" mass="0.05" contype="0" conaffinity="0" rgba=".3 .3 .3 1"/>
        {tax[0]}
      </body>
      <body name="fl" pos="0 0 {-(HANDLE_HZ + 0.0015)}">
        <joint name="fzl" type="slide" axis="0 0 1" range="-0.01 0.009" limited="true" damping="20"/>
        <geom type="box" size="0.011 0.006 0.003" pos="0 0 -0.003" mass="0.05" contype="0" conaffinity="0" rgba=".3 .3 .3 1"/>
        {tax[1]}
      </body>
    </body>
  </worldbody>
  <actuator>
    <position name="pull" joint="hx" kp="{kp}" kv="{2*np.sqrt(kp*0.8):.2f}"/>
    <motor name="gu" joint="fzu" gear="-1"/>
    <motor name="gl" joint="fzl" gear="1"/>
  </actuator>
  <sensor>
    <force name="ft_f" site="wrist"/>
    <torque name="ft_t" site="wrist"/>
  </sensor>
</mujoco>"""
