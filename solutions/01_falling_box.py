"""
01 - Falling box
================
Your first MuJoCo simulation: a box starts 1 m in the air and falls.

    Run:  uv run python 01_falling_box.py
"""

import time

import mujoco
import mujoco.viewer


# ======================================================================
# 1. Load the world
# ======================================================================
# model = the rules of the world (sizes, masses, gravity)
# data  = the current state (positions, velocities, time)

# TODO-START 1: load the model -> mujoco.MjModel.from_xml_path("models/falling_box.xml")
model = mujoco.MjModel.from_xml_path("models/falling_box.xml")
# TODO-END

# TODO-START 2: create the data from the model -> mujoco.MjData(...)
data = mujoco.MjData(model)
# TODO-END


# ======================================================================
# 2. Simulation loop
# ======================================================================

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        t0 = time.time()

        # TODO-START 3: advance the world by ONE step -> mujoco.mj_step(model, data)
        mujoco.mj_step(model, data)
        # TODO-END

        viewer.sync()                                                # show the new state
        time.sleep(max(0, model.opt.timestep - (time.time() - t0)))  # keep real-time speed


# ======================================================================
# BONUS
# ======================================================================
# 1. Change the box size or color in models/falling_box.xml and rerun.
# 2. Live reload: skip this script, run
#        uv run python -m mujoco.viewer --mjcf=models/falling_box.xml
#    then edit the XML and press Ctrl+L in the window.
