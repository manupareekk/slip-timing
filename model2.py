"""Generalised pull model: any gripper pad (brush-model taxels) on any task object; wrist F/T between arm and hand."""
import numpy as np

HANDLE_HZ = 0.006
TAX_M = 5e-3


def taxel_xy(g):
    xs = (np.arange(g["nx"]) - (g["nx"] - 1) / 2) * g["pitch"]
    ys = (np.arange(g["ny"]) - (g["ny"] - 1) / 2) * g["pitch"]
    return [(x, y) for x in xs for y in ys]


def build_xml(g, task, mu, kp=3000.0):
    tax = []
    kn, kt = g["kn"], g["kt"]
    for side, sgn in (("u", 1), ("l", -1)):
        bodies = []
        for i, (x, y) in enumerate(taxel_xy(g)):
            sag = (x * x + y * y) / (2 * g["dome_r"])
            z = -sgn * (0.0012 - sag)
            bodies.append(f"""
          <body name="t{side}{i}" pos="{x:.5f} {y:.5f} {z:.5f}">
            <joint name="tn{side}{i}" type="slide" axis="0 0 1" stiffness="{kn}" damping="{2*np.sqrt(kn*TAX_M):.4f}" range="-0.006 0.006" limited="true"/>
            <joint name="tt{side}{i}" type="slide" axis="1 0 0" stiffness="{kt}" damping="{2*np.sqrt(kt*TAX_M):.4f}"/>
            <geom name="g{side}{i}" type="sphere" size="0.0008" mass="{TAX_M}" contype="1" conaffinity="0"
                  friction="{mu} 0.005 0.0001" condim="3" solref="0.0005 1" solimp="0.95 0.99 0.0002"/>
          </body>""")
        tax.append("".join(bodies))
    padx = (g["nx"] - 1) / 2 * g["pitch"] + 0.001
    pady = (g["ny"] - 1) / 2 * g["pitch"] + 0.001
    return f"""
<mujoco model="pull_slip">
  <option timestep="0.0002" gravity="0 0 0" cone="elliptic" impratio="20" noslip_iterations="15" integrator="implicitfast"/>
  <worldbody>
    <body name="drawer" pos="0 0 0">
      <joint name="dx" type="slide" axis="1 0 0" damping="{task['damp']}" frictionloss="{task['fric']}" range="0 0.4" limited="true"/>
      <geom type="box" size="0.05 0.05 0.05" pos="-0.08 0 0" mass="{task['mass']}" contype="0" conaffinity="0" rgba=".7 .55 .35 1"/>
      <geom name="handle" type="box" size="{task['handle_hx']} 0.05 {HANDLE_HZ}" pos="0.03 0 0" mass="0.001" contype="0" conaffinity="1"
            friction="{mu} 0.005 0.0001" rgba=".8 .8 .8 1"/>
    </body>
    <body name="hand" pos="0.03 0 0">
      <joint name="hx" type="slide" axis="1 0 0" damping="1"/>
      <site name="wrist" pos="0 0 0"/>
      <geom type="box" size="0.012 0.03 0.03" pos="0.06 0 0" mass="0.6" contype="0" conaffinity="0"/>
      <body name="fu" pos="0 0 {HANDLE_HZ + 0.0015}">
        <joint name="fzu" type="slide" axis="0 0 1" range="-0.009 0.01" limited="true" damping="20"/>
        <geom type="box" size="{padx} {pady} 0.003" pos="0 0 0.003" mass="0.05" contype="0" conaffinity="0"/>
        {tax[0]}
      </body>
      <body name="fl" pos="0 0 {-(HANDLE_HZ + 0.0015)}">
        <joint name="fzl" type="slide" axis="0 0 1" range="-0.01 0.009" limited="true" damping="20"/>
        <geom type="box" size="{padx} {pady} 0.003" pos="0 0 -0.003" mass="0.05" contype="0" conaffinity="0"/>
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
  </sensor>
</mujoco>"""
