"""Franka Panda (MuJoCo Menagerie) replaying the hand/handle motion of the 15 N slip run at a kitchen drawer."""
import os, numpy as np, mujoco
import model as M
PANDA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "mujoco_menagerie", "franka_emika_panda", "panda.xml")
HX, HZ = 0.57, 0.72          # handle bar centre (world) when drawer closed
FRONT = 0.60                 # cabinet front face x
TCP = 0.1034                 # hand origin -> fingertip centre

def build():
    s = mujoco.MjSpec.from_file(PANDA)
    s.visual.global_.offwidth, s.visual.global_.offheight = 1920, 1080
    s.visual.headlight.ambient = [0.35, 0.35, 0.35]; s.visual.headlight.diffuse = [0.5, 0.5, 0.5]
    s.visual.quality.shadowsize = 4096
    s.add_texture(name="wood", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                  rgb1=[0.55, 0.42, 0.30], rgb2=[0.50, 0.38, 0.27], width=512, height=512)
    s.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                  rgb1=[0.92, 0.93, 0.95], rgb2=[0.75, 0.77, 0.80], width=256, height=1536)
    s.add_material(name="floor", textures=["", "wood"], texrepeat=[8, 8], reflectance=0.05)
    s.add_material(name="cab", rgba=[0.93, 0.92, 0.88, 1])
    s.add_material(name="top", rgba=[0.25, 0.25, 0.27, 1], reflectance=0.2)
    s.add_material(name="steel", rgba=[0.75, 0.76, 0.78, 1], reflectance=0.4, specular=0.8)
    w = s.worldbody
    w.add_light(pos=[0.2, -0.6, 2.2], dir=[0.2, 0.3, -1], diffuse=[0.6, 0.6, 0.6], castshadow=True)
    w.add_light(pos=[-1.0, 1.0, 2.0], dir=[0.5, -0.5, -1], diffuse=[0.3, 0.3, 0.3], castshadow=False)
    B = mujoco.mjtGeom
    w.add_geom(type=B.mjGEOM_PLANE, size=[3, 3, 0.05], material="floor")
    w.add_geom(type=B.mjGEOM_BOX, size=[0.01, 2.0, 1.3], pos=[1.25, 0, 1.3], rgba=[0.86, 0.87, 0.89, 1])
    D = 0.32; cx = FRONT + D
    w.add_geom(type=B.mjGEOM_BOX, size=[D, 0.9, 0.40], pos=[cx, 0, 0.40], material="cab")       # cabinet body
    w.add_geom(type=B.mjGEOM_BOX, size=[D + 0.03, 0.92, 0.02], pos=[cx - 0.02, 0, 0.82], material="top")
    for y in (-0.6, 0.6):   # neighbouring drawer/door fronts
        w.add_geom(type=B.mjGEOM_BOX, size=[0.01, 0.29, 0.07], pos=[FRONT - 0.01, y, HZ], material="cab", rgba=[0.97, 0.96, 0.93, 1])
        w.add_geom(type=B.mjGEOM_BOX, size=[0.01, 0.29, 0.30], pos=[FRONT - 0.01, y, 0.34], material="cab", rgba=[0.97, 0.96, 0.93, 1])
        w.add_geom(type=B.mjGEOM_BOX, size=[0.006, 0.05, 0.006], pos=[FRONT - 0.05, y, HZ], material="steel")
    w.add_geom(type=B.mjGEOM_BOX, size=[0.01, 0.29, 0.30], pos=[FRONT - 0.01, 0, 0.34], rgba=[0.97, 0.96, 0.93, 1])
    dr = w.add_body(name="drawer", pos=[0, 0, 0])
    dr.add_joint(name="drawer", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[-1, 0, 0])
    dr.add_geom(type=B.mjGEOM_BOX, size=[0.01, 0.29, 0.07], pos=[FRONT - 0.01, 0, HZ], rgba=[0.97, 0.96, 0.93, 1])
    dr.add_geom(type=B.mjGEOM_BOX, size=[0.25, 0.27, 0.005], pos=[FRONT + 0.25, 0, HZ - 0.06], rgba=[0.8, 0.7, 0.55, 1])
    dr.add_geom(type=B.mjGEOM_BOX, size=[M.HANDLE_HX, 0.05, M.HANDLE_HZ], pos=[HX, 0, HZ], material="steel")
    for y in (-0.045, 0.045):
        dr.add_geom(type=B.mjGEOM_CYLINDER, size=[0.004, (FRONT - 0.02 - HX) / 2], pos=[(FRONT - 0.02 + HX) / 2, y, HZ],
                    quat=[0.7071, 0, 0.7071, 0], material="steel")
    keep = {"steel"}
    for g in s.geoms:
        g.contype = g.conaffinity = 0
        if g.parent.name in ("world", "drawer") and not (g.parent.name == "drawer" and g.material == "steel"):
            g.group = 5 if g.material == "top" else 1   # environment hidden in the close-up; worktop hideable
    s.visual.global_.fovy = 30
    return s.compile()

class Arm:
    def __init__(self):
        self.m = m = build(); self.d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, self.d, 0)
        self.hand = m.body("hand").id
        self.qadr = [m.joint(f"joint{i}").qposadr[0] for i in range(1, 8)]
        self.fj = [m.joint("finger_joint1").qposadr[0], m.joint("finger_joint2").qposadr[0]]
        self.dj = m.joint("drawer").qposadr[0]
        # hand z -> world +x (toward cabinet), hand y (finger axis) -> world z
        self.Rt = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]]).T @ np.eye(3)
        self.Rt = np.column_stack([[0, -1, 0], [0, 0, 1], [1, 0, 0]])  # columns: hand x, y, z in world

    def ik(self, p, it=60):
        m, d = self.m, self.d
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(it):
            mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
            R = d.xmat[self.hand].reshape(3, 3)
            tip = d.xpos[self.hand] + R[:, 2] * TCP
            ep = p - tip
            er = 0.5 * sum(np.cross(R[:, i], self.Rt[:, i]) for i in range(3))
            if np.linalg.norm(ep) < 1e-5 and np.linalg.norm(er) < 1e-4:
                break
            mujoco.mj_jac(m, d, jp, jr, tip, self.hand)
            J = np.vstack([jp, jr])[:, :7]
            e = np.r_[ep, er]
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
            for k, a in enumerate(self.qadr):
                d.qpos[a] += dq[k]
        return d.qpos[self.qadr].copy()

    def pose(self, hand_travel, drawer_x, finger):
        self.ik(np.array([HX - hand_travel, 0, HZ]))
        self.d.qpos[self.fj] = finger
        self.d.qpos[self.dj] = drawer_x
        mujoco.mj_forward(self.m, self.d)

def taxel_geoms(scn, arm, rel, fn, sl, y=None):
    """Draw the near column of each pad's 10 taxels on the handle surface, coloured stuck/slipping/no contact."""
    xs = (np.arange(M.NX) - (M.NX - 1) / 2) * M.PITCH
    d = arm.d; R = d.xmat[arm.hand].reshape(3, 3)
    tip = d.xpos[arm.hand] + R[:, 2] * TCP
    for p, sgn in enumerate((1, -1)):
        for j, x in enumerate(xs):
            k = p * 50 + j * M.NY + M.NY - 1
            c = (0.75, 0.75, 0.75, 1) if fn[k] < 0.01 else ((0.84, 0.10, 0.11, 1) if sl[k] > 0.5 else (0.10, 0.60, 0.31, 1))
            pos = tip + np.array([-x, -0.012 if y is None else y, sgn * (M.HANDLE_HZ + 0.0035)])
            if scn.ngeom >= scn.maxgeom: return
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.0011, 0, 0]), pos, np.eye(3).ravel(), np.array(c, dtype=np.float32))
            scn.ngeom += 1
