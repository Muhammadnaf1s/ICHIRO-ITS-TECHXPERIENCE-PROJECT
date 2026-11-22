"""
02 - Read state
===============
Print the box height while it falls, and stop the moment it lands.

    Run:  uv run python 02_read_state.py
"""

import time

import mujoco
import mujoco.viewer


# ======================================================================
# 1. Setup
# ======================================================================

model = mujoco.MjModel.from_xml_path("models/falling_box.xml")
data = mujoco.MjData(model)

# A freejoint stores 7 numbers in qpos (x, y, z + 4 for orientation)
# but only 6 in qvel. More on this in the module.
print("nq =", model.nq, " nv =", model.nv)

LANDED_HEIGHT = 0.101   # box is 0.2 m tall, so its center rests at z = 0.1


# ======================================================================
# 2. Simulation loop
# ======================================================================

with mujoco.viewer.launch_passive(model, data) as viewer:
    last_print = 0.0

    while viewer.is_running():
        t0 = time.time()
        mujoco.mj_step(model, data)

        # TODO-START 1: read the box height -> z = data.qpos[...]  (z is the 3rd number)
        z = data.qpos[2]
        # TODO-END

        if data.time - last_print >= 0.1:                  # every 0.1 s of sim time
            print(f"t = {data.time:.2f} s   z = {z:.3f} m")
            last_print = data.time

        # TODO-START 2: once z < LANDED_HEIGHT, print the landing time and break
        if z < LANDED_HEIGHT:
            print(f"Landed after {data.time:.2f} s!")
            break
        # TODO-END

        viewer.sync()
        time.sleep(max(0, model.opt.timestep - (time.time() - t0)))

    time.sleep(1.5)   # keep the window open a moment so you see the landing


# ======================================================================
# BONUS
# ======================================================================
# 1. Give the box a sideways push: data.qvel[0] = 1.0 before the loop.
# 2. Also print the falling speed data.qvel[2]. What is it right before impact?
