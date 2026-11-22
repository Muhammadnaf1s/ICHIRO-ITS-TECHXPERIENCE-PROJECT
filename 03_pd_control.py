"""
03 - PD control
===============
Make a 2-joint arm (shoulder + elbow) move to a target angle and hold it.

    Run:  uv run python 03_pd_control.py
"""

import time

import mujoco
import mujoco.viewer
import numpy as np


# ======================================================================
# 1. Setup
# ======================================================================

model = mujoco.MjModel.from_xml_path("models/arm.xml")
data = mujoco.MjData(model)

TARGET = np.array([0.8, -0.6])   # radians: [shoulder, elbow]


# ======================================================================
# 2. Gains
# ======================================================================
# kp = spring (pulls toward the target)    too low  -> sluggish
# kd = brake  (slows the motion down)       too low  -> shaky

# TODO 1: pick KP and KD. Safe start: KP = 50.0, KD = 5.0
KP = 50.0
KD = 5.0


# ======================================================================
# 3. Controller
# ======================================================================

def pd_control(q, qvel, target, kp, kd):
    """Return the motor torque for each joint."""
    # TODO 2: return kp * (target - q) - kd * qvel
    def pd_control(q, qvel, target, kp, kd):
        return kp * (target - q) - kd * qvel


# ======================================================================
# 4. Control loop:  read state -> compute -> write ctrl -> step
# ======================================================================

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        t0 = time.time()

        data.ctrl[:] = pd_control(data.qpos, data.qvel, TARGET, KP, KD)
        mujoco.mj_step(model, data)

        viewer.sync()
        time.sleep(max(0, model.opt.timestep - (time.time() - t0)))


# ======================================================================
# BONUS
# ======================================================================
# 1. Set KD = 0 and watch it oscillate. Then make both huge and watch the
#    motor hit its 30 N*m limit.
# 2. Wave: inside the loop, use a moving target instead of TARGET:
#        np.array([0.8, 0.6 * np.sin(2 * data.time)])
# 3. Remove gravcomp="1" in models/arm.xml. Why does the arm now stop
#    a bit below the target?
