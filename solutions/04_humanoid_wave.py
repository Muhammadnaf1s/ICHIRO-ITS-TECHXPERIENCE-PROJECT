"""
04 - Humanoid wave
==================
The SAME PD controller as 03, now on a real robot model: the Booster K1.
Its motors take a torque as ctrl, just like your arm. The only new parts:
which joints to move, and where to put their targets.

    Run:  uv run python 04_humanoid_wave.py
"""

import time

import mujoco
import mujoco.viewer
import numpy as np


# ======================================================================
# 1. Load the robot (already done for you)
# ======================================================================
# The K1 has no balance controller, so we delete its free joint.
# That pins the body in the air and it can't fall over.

spec = mujoco.MjSpec.from_file("models/k1/K1_22dof.xml")
for j in [j for j in spec.joints if j.type == mujoco.mjtJoint.mjJNT_FREE]:
    spec.delete(j)
model = spec.compile()
data = mujoco.MjData(model)


# ======================================================================
# 2. Joint lookup by name (already done for you)
# ======================================================================
# idx["right_elbow_yaw_joint"] -> position of that motor in data.ctrl
# qadr / vadr                  -> where that motor's joint lives in qpos / qvel

names = [model.actuator(i).name for i in range(model.nu)]
idx = {n: i for i, n in enumerate(names)}
joint = [model.actuator_trnid[i, 0] for i in range(model.nu)]
qadr = [model.jnt_qposadr[j] for j in joint]
vadr = [model.jnt_dofadr[j] for j in joint]

KP = np.full(model.nu, 30.0)   # same gain for all 22 joints
KD = np.full(model.nu, 1.5)


# ======================================================================
# 3. The motion: target angle of every joint at time t
# ======================================================================
# At angle 0 the arms point straight out to the sides (T-pose).
# Joints you don't set stay at 0.

def target_angles(t):
    ramp = min(t / 1.5, 1.0)       # 0 -> 1 over 1.5 s: smooth lift, no jerk
    target = np.zeros(model.nu)

    target[idx["left_shoulder_roll_joint"]] = -1.3 * ramp   # lower the left arm

    # TODO-START 1: lift the right arm (multiply by ramp so it rises slowly)
    #   right_shoulder_roll_joint  ->  -1.4 * ramp
    #   right_elbow_pitch_joint    ->  -0.9 * ramp
    target[idx["right_shoulder_roll_joint"]] = -1.4 * ramp
    target[idx["right_elbow_pitch_joint"]] = -0.9 * ramp
    # TODO-END

    # TODO-START 2: wave, but only once the arm is up (t > 1.5)
    #   right_elbow_yaw_joint  ->  0.3 + 0.6 * np.sin(5 * (t - 1.5))
    if t > 1.5:
        target[idx["right_elbow_yaw_joint"]] = 0.3 + 0.6 * np.sin(5 * (t - 1.5))
    # TODO-END

    return target


# ======================================================================
# 4. Control loop
# ======================================================================

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        t0 = time.time()

        q = data.qpos[qadr]       # current angles, in ctrl order
        qvel = data.qvel[vadr]

        # TODO-START 3: the same PD line as 03, for all 22 joints at once
        #   data.ctrl[:] = KP * (target_angles(data.time) - q) - KD * qvel
        data.ctrl[:] = KP * (target_angles(data.time) - q) - KD * qvel
        # TODO-END

        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(max(0, model.opt.timestep - (time.time() - t0)))


# ======================================================================
# BONUS
# ======================================================================
# 1. Nod: set aahead_pitch_joint to 0.3 * np.sin(3 * t) in target_angles.
# 2. Wave the LEFT arm too. The left side is mirrored, so
#    left_shoulder_roll_joint needs +1.4 to lift it.
