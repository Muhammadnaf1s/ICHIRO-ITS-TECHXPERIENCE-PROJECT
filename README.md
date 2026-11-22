# MuJoCo Workshop: robot simulation with Python (15 Nov 2026)

Full module: [module link: filled in by the committee]

## Getting started

Run everything from this folder (`mujoco-workshop`):

```bash
uv sync                                    # once, needs internet
uv run python 01_falling_box.py
```

If a window opens with a blue box falling to the floor, you're ready. Stuck? See **Troubleshooting** at the end of the module.

## What's in this folder

| File | Module | What it does |
|---|---|---|
| `00_python_warmup.py` | Chapter 2 | Python basics |
| `01_falling_box.py` | Chapter 3 | Falling box: your first simulation |
| `02_read_state.py` | Chapter 3 | Read the box height and detect the landing |
| `03_pd_control.py` | Chapter 4 | 2-joint arm moving to a target |
| `04_humanoid_wave.py` | Chapter 5 | Booster K1 humanoid waving |
| `models/` | all chapters | World and robot models (don't delete) |
| `solutions/` | when stuck | Full answer for every exercise |

In every file, look for `TODO`: that's the part you fill in. `BONUS` is an extra challenge.

## Final challenge (Chapter 6)

Make the K1 do your own ~5-second motion, then submit it through the form (details in the module, Chapter 6).

```bash
# Windows (cmd): copy solutions\04_humanoid_wave.py my_motion.py
cp solutions/04_humanoid_wave.py my_motion.py   # starting point

uv run python my_motion.py
```

Credits: Booster K1 robot model by Booster Robotics (BSD-3-Clause, license in `models/k1/`). MuJoCo simulator by Google DeepMind.
