# slip-timing

When does a robot notice its fingers slipping? This is a MuJoCo study comparing fingertip tactile sensing with
wrist force/torque sensing on grasped pulls and lifts: 700 pulls across 5 grippers and 7 household tasks, plus
973 reruns with a grip-force reflex.

Everything here is simulation. Sensor noise, sample rates, pad stiffness, friction and several gripper numbers
are assumptions (marked `(A)` in `setups.py`), so treat the numbers as a comparison between sensors under the same
assumptions, not as hardware benchmarks.

![Panda video frame](social/panda_frame.png)

Videos: [`social/slip_video_vertical.mp4`](social/slip_video_vertical.mp4) (4:5 social cut, single 15 N pull, `python social_arm_short.py`),
[`social/slip_video_panda.mp4`](social/slip_video_panda.mp4) (Franka Panda, 15 N vs 50 N grip, full traces) and
[`social/slip_video.mp4`](social/slip_video.mp4) (2D pad view).

## Question

Squeeze force cancels inside the gripper, so a wrist sensor only sees the net pull. It cannot measure how close each
fingertip contact is to sliding. The study measures:

- how many ms pass between the first fingertip patch slipping and each sensor firing,
- whether that warning arrives before the object leaves the fingers, with time left to squeeze harder,
- whether the wrist can tell slip apart from the task simply getting easier or harder (a catch releasing).

## Setup

- Two opposing compliant fingertip pads made of brush-model taxels (per-taxel normal and shear springs). Pads are
  domed, so low-pressure edges slip first, like a real fingertip.
- A wrist F/T sensor between the arm and the hand.
- Grippers (`setups.py`): Franka Hand, Robotiq 2F-85, SO-ARM100 printed jaw (AlohaMini), TPU fin-ray finger (UMI-like),
  DIGIT/GelSight-style gel tip. Each has its own taxel grid, curvature, stiffness, friction, max force and grip rise time.
- Tasks: light drawer, soft-close drawer, magnetic cabinet catch, 3 kg jug lift, tight book off a shelf, unplugging a
  charger, wet handle (friction x0.4). Each is a slide joint with its own mass, damping, friction and catch profile.
- Grip is a safety factor (0.6 to 2.6x) over the estimated grip needed, capped at the gripper max. Pull speeds 0.1 and
  0.25 m/s, friction x0.8 and x1.2.

Detectors:

| Detector | What it uses |
|---|---|
| Fingertip tactile, 1 kHz | share of grip load on taxels whose shear lags the stuck centre |
| Camera tactile, 30 fps | same signal at GelSight-like frame rate and noise |
| Wrist force / grip force | wrist pull over known grip, compared with assumed dry friction |
| Wrist F/T force drop, 0.05 N noise | wrist force falling from its peak |
| Joint-torque estimate, 1 N noise | same, at Franka-style external-torque noise |

Times are measured from the moment 10% of the grip load is slipping.

## Results

![warning race](social/2_warning_race.png)

All 259 slipping pulls:

| Sensor | Fires after 10% load slipping | Median warning before object lost | Fires on pulls where no taxel slipped |
|---|---|---|---|
| Fingertip tactile, 1 kHz | +6 ms | 143 ms | 29% |
| Camera tactile, 30 fps | +32 ms | 103 ms | 30% |
| Wrist force / grip | +13 ms | 125 ms | 14% |
| Wrist F/T drop, 0.05 N | +54 ms | 76 ms | always |
| Joint-torque estimate, 1 N | +69 ms | 57 ms | always |

The window from 10% load slipping to object lost ranged from 72 ms (fin-ray finger, light drawer) to 212 ms
(Robotiq, soft-close drawer).

![15 N vs 50 N](social/1_wrist_cannot_tell.png)

On the featured soft-close drawer pull, a 15 N grip that slips and a 50 N grip that holds give the same wrist force
curve until about 95 ms. Tactile fired at 90 ms, the wrist F/T at 124 ms, and the handle left the fingers at 172 ms.

![wet handle](social/3_wet_handle.png)

Wrist force over grip warns almost as early as tactile when friction matches its assumption. On the wet handle it
caught 5 of 28 slips, and a reflex triggered by it saved 0 of 8. Tactile caught all 28 and saved 8 of 8.

![gripper x task](social/4_gripper_task_heatmap.png)

Grip reflex (5 ms latency, each gripper's own rise time, boost to its max), on slips where the gripper had force to
spare: 1 kHz tactile saved 99%, camera tactile 94%, wrist/grip ratio 92%, wrist F/T drop 86%, joint-torque estimate 71%.
On the fin-ray finger: tactile 93%, wrist F/T drop 56%.

Full tables: [`results2.md`](results2.md). The first drawer-only study is in [`results.md`](results.md).

## Limits

- MuJoCo uses one friction coefficient, with no drop from static to sliding friction, so recovering after gross slip
  is easier here than on hardware. This flatters the late detectors in the reflex numbers.
- Squeezing harder costs nothing in the sim, so a detector that always fires (the wrist force drop) still saves pulls.
- No stick-slip vibration, so high-bandwidth wrist vibration detectors are not modelled.
- The tactile detector fired on 29% of held pulls where no taxel slipped, because curved pads have uneven shear. It
  needs a per-gripper threshold tuned on held data.
- The SO-ARM jaw needed more than its assumed 25 N max in 87% of runs, so no sensor helps it much.
- Tasks are parameterised slide/lift joints, not full geometric models of cabinets, jugs or chargers.
- In the Panda video the arm replays the hand and handle motion of the taxel-pad runs through inverse kinematics; the
  contact physics comes from the taxel-pad model, not from the Panda's own finger meshes.

## Run it

```bash
pip install mujoco scipy matplotlib pandas tabulate
python sweep2.py detect     # 700 pulls -> detect2.json
python sweep2.py reflex     # reflex reruns -> reflex2.json
python analyze2.py          # tables -> results2.md, warning_by_task.png
python make_featured.py     # 15 N / 50 N featured runs -> _ab.npz, _aev.pkl
python social_graphics.py   # social/1-4 *.png
python social_video.py      # social/slip_video.mp4
# Panda video needs MuJoCo Menagerie next to this repo:
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie ../mujoco_menagerie
python social_arm_video.py  # social/slip_video_panda.mp4
```

v1 (drawer only, 144 pulls): `python plots.py`, `python sweep.py detect`, `python sweep.py reflex`, `python analyze.py`.
