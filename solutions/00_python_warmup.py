"""
00 - Python warm-up
===================
Just enough Python for the workshop. Every idea here comes back in 01-04.

    Run:  uv run python 00_python_warmup.py

Work top to bottom. Until the TODOs are filled in, the program stops partway
with a NameError. That's normal: fill in the next TODO, then run again.
"""

import numpy as np


# ======================================================================
# 1. Numbers and f-strings
# ======================================================================
# Joint angles, gains and timesteps are all plain numbers.
# MuJoCo angles are in RADIANS (3.14 rad = 180 degrees).

angle = 0.5        # radians
timestep = 0.002   # seconds
steps = 250

# TODO-START 1: print "250 steps = 0.50 s" with an f-string
print(f"{steps} steps = {steps * timestep:.2f} s")
# TODO-END


# ======================================================================
# 2. Lists, dicts and loops
# ======================================================================
# 04_humanoid_wave.py looks up every joint by name, exactly like this.

joint_names = ["shoulder", "elbow", "wrist"]
for name in joint_names:
    print("joint:", name)

# name -> position in the list
idx = {n: i for i, n in enumerate(joint_names)}
print(idx)   # {'shoulder': 0, 'elbow': 1, 'wrist': 2}

# TODO-START 2: find the number of "elbow" with the dict -> elbow_i = idx[...]
elbow_i = idx["elbow"]
# TODO-END
print("elbow is joint number", elbow_i, "  <- should be 1")

# The simulator is literally a loop that repeats one step:
t = 0.0
for step in range(5):
    t += timestep
print("after 5 steps, time =", round(t, 3))


# ======================================================================
# 3. if and min()
# ======================================================================
# "Has the box landed yet?"  (02_read_state.py)

height = 0.08
if height < 0.1:
    print("landed!")
else:
    print("still falling")

# min() caps a value. 04_humanoid_wave.py uses it to lift the arm smoothly:
# ramp goes 0 -> 1 over 1.5 s, then stays at 1.
for t in [0.0, 0.5, 1.5, 3.0]:
    ramp = min(t / 1.5, 1.0)
    print(f"t = {t}: ramp = {ramp:.2f}")


# ======================================================================
# 4. Functions
# ======================================================================
# A controller is a function: robot state in, motor command out.

# TODO-START 3: write p_control(target, current, kp) that RETURNS kp * (target - current)
def p_control(target, current, kp):
    return kp * (target - current)
# TODO-END

print("p_control(1.0, 0.2, 10) =", p_control(1.0, 0.2, 10), "  <- should be 8.0")


# ======================================================================
# 5. numpy arrays
# ======================================================================
# qpos, qvel and ctrl in MuJoCo are all numpy arrays.

qpos = np.array([0.1, 0.5, -0.3])
print("first joint:", qpos[0], "| first two:", qpos[:2])

qpos[1] = 0.9                                  # change one joint
print("after editing joint 1:", qpos)

targets = np.array([1.0, 1.0, 1.0])
print("errors:", targets - qpos)               # whole array at once, no loop

print("zeros:", np.zeros(3), "| twos:", np.full(3, 2.0))

# TODO-START 4: make a gain array with 30.0 for all 3 joints -> np.full(...)
KP = np.full(3, 30.0)
# TODO-END

# p_control works on whole arrays too: one call, three joints.
print("push for each joint:", p_control(targets, qpos, KP))   # [27.  3. 39.]

print("sin(pi/2) =", np.sin(np.pi / 2), "| 90 deg =", round(np.deg2rad(90), 3), "rad")


# ======================================================================
# 6. Reading errors
# ======================================================================
# Uncomment the next line, run, and read the LAST line of the error first.

# print(qpos[5])


# ======================================================================
# BONUS
# ======================================================================

# BONUS-START 1: a moving target. Print 0.5 * np.sin(2 * t) for t = 0, 0.5, 1.0, 1.5
for t in [0.0, 0.5, 1.0, 1.5]:
    print(f"t = {t}: target = {0.5 * np.sin(2 * t):.3f}")
# BONUS-END

# BONUS-START 2: fill a target array by name
#   target = np.zeros(3), then target[idx["wrist"]] = 0.4
target = np.zeros(3)
target[idx["wrist"]] = 0.4
print("target array:", target)
# BONUS-END

# BONUS-START 3: write clamp(x, lo, hi) that keeps x between lo and hi (hint: min and max)
def clamp(x, lo, hi):
    return max(lo, min(x, hi))

print("clamp(40, -30, 30) =", clamp(40, -30, 30))   # 30
# BONUS-END
