"""
my_motion - "Victory Cheer"
===========================
Motion K1 selama ~5 detik, dibuat dari 04_humanoid_wave.py.

  0.0 - 1.2 s : KEDUA tangan naik pelan (ramp) ke atas
  1.2 - 4.0 s : kedua tangan melambai BERGANTIAN (fase beda 180 derajat),
                kepala mengangguk + menoleh kiri-kanan
  4.0 - 5.0 s : lambaian memudar, kedua tangan turun pelan ke sisi badan
  > 5.0 s     : robot diam di pose akhir (jendela tetap terbuka)

Rumus PD tetap sama: KP * (target - q) - KD * qvel. Model tidak diubah.

    Run:  uv run python my_motion.py      (Mac: uv run mjpython my_motion.py)
"""

import time

import mujoco
import mujoco.viewer
import numpy as np


# ======================================================================
# 1. Load the robot (sama seperti 04)
# ======================================================================
spec = mujoco.MjSpec.from_file("models/k1/K1_22dof.xml")
for j in [j for j in spec.joints if j.type == mujoco.mjtJoint.mjJNT_FREE]:
    spec.delete(j)
model = spec.compile()
data = mujoco.MjData(model)


# ======================================================================
# 2. Joint lookup by name (sama seperti 04)
# ======================================================================
names = [model.actuator(i).name for i in range(model.nu)]
idx = {n: i for i, n in enumerate(names)}
joint = [model.actuator_trnid[i, 0] for i in range(model.nu)]
qadr = [model.jnt_qposadr[j] for j in joint]
vadr = [model.jnt_dofadr[j] for j in joint]

KP = np.full(model.nu, 30.0)
KD = np.full(model.nu, 1.5)


# ======================================================================
# 3. [EDIT SAYA] Pengaturan motion - ubah angka di sini untuk bereksperimen
# ======================================================================
RAISE_TIME = 1.2     # detik: tangan naik
LOWER_START = 4.0    # detik: mulai turun
DURATION = 5.0       # detik: motion selesai
START_DELAY = 8.0    # detik: jeda diam sebelum robot mulai (waktu untuk mulai rekam layar)

WAVE_SPEED = 6.0     # makin besar = lambai makin cepat
WAVE_ROLL_AMP = 0.3  # lebar lambaian KIRI-KANAN (rad), lewat sendi bahu (roll)
WAVE_YAW_AMP = 0.0   # ayunan siku (condong depan-belakang). 0.0 = dimatikan
UP_ROLL = -1.3       # sudut bahu kanan saat tangan terangkat (pusat lambaian)
LEFT_PHASE = np.pi   # np.pi = kiri & kanan bergantian, 0.0 = bersamaan

# Sisi kiri adalah cermin sisi kanan. Kalau tangan KIRI terlihat aneh
# (siku nekuk ke arah salah / lambai terbalik), ganti tanda -1.0 jadi 1.0
# pada baris yang bermasalah, lalu jalankan lagi.
MIRROR_ROLL = -1.0   # bahu kiri: +1.4 mengangkat (sesuai bonus modul)
MIRROR_PITCH = -1.0  # siku kiri nekuk (kalau salah arah: ganti 1.0)
MIRROR_YAW = -1.0    # putaran siku kiri


def smooth01(x):
    """Jepit x ke 0..1 (dipakai untuk ramp naik/turun yang halus)."""
    return float(np.clip(x, 0.0, 1.0))


# ======================================================================
# 4. [EDIT SAYA] Motion: target sudut semua joint pada waktu t
# ======================================================================
def target_angles(t):
    target = np.zeros(model.nu)

    raise_ = smooth01(t / RAISE_TIME)                   # 0 -> 1 saat naik
    lower = smooth01((t - LOWER_START) / (DURATION - LOWER_START))  # 0 -> 1 saat turun
    wave_gate = smooth01((t - RAISE_TIME) / 0.4) * (1.0 - lower)    # lambai nyala/mati halus

    # --- Nilai tangan KANAN (acuan) ---
    # naik: roll UP_ROLL, siku -0.9 | turun ke sisi badan: roll +1.3, siku 0
    base_roll_r = UP_ROLL * raise_ + (1.3 - UP_ROLL) * lower
    pitch_r = -0.9 * raise_ * (1.0 - lower)
    center_yaw = 0.3 * raise_ * (1.0 - lower)
    phase = WAVE_SPEED * (t - RAISE_TIME)

    # Lambai KIRI-KANAN: sendi bahu (roll) digetarkan di sekitar posisi angkat,
    # jadi seluruh lengan menyapu ke samping seperti wiper.
    roll_r = base_roll_r + WAVE_ROLL_AMP * wave_gate * np.sin(phase)
    roll_l = base_roll_r + WAVE_ROLL_AMP * wave_gate * np.sin(phase + LEFT_PHASE)

    # Ayunan siku (depan-belakang), default dimatikan (WAVE_YAW_AMP = 0.0)
    yaw_r = center_yaw + WAVE_YAW_AMP * wave_gate * np.sin(phase)
    yaw_l = center_yaw + WAVE_YAW_AMP * wave_gate * np.sin(phase + LEFT_PHASE)

    # --- Tangan kanan ---
    target[idx["right_shoulder_roll_joint"]] = roll_r
    target[idx["right_elbow_pitch_joint"]] = pitch_r
    target[idx["right_elbow_yaw_joint"]] = yaw_r

    # --- Tangan kiri (cermin) ---
    target[idx["left_shoulder_roll_joint"]] = MIRROR_ROLL * roll_l
    target[idx["left_elbow_pitch_joint"]] = MIRROR_PITCH * pitch_r
    target[idx["left_elbow_yaw_joint"]] = MIRROR_YAW * yaw_l

    # --- Kepala: mengangguk + menoleh saat lambai (nama joint diawali "aa") ---
    target[idx["aahead_pitch_joint"]] = 0.25 * np.sin(4.0 * t) * wave_gate
    target[idx["aahead_yaw_joint"]] = 0.4 * np.sin(2.5 * (t - RAISE_TIME)) * wave_gate

    return target


# ======================================================================
# 5. Control loop (PD sama seperti 04)
# ======================================================================
with mujoco.viewer.launch_passive(model, data) as viewer:
    # [EDIT SAYA] Jeda hitung mundur: simulasi belum jalan, robot diam di pose awal.
    # Pakai waktu ini untuk menekan tombol rekam layar.
    t_begin = time.time()
    last_shown = None
    while viewer.is_running() and time.time() - t_begin < START_DELAY:
        remaining = int(np.ceil(START_DELAY - (time.time() - t_begin)))
        if remaining != last_shown:
            print(f"Robot mulai dalam {remaining} detik...")
            last_shown = remaining
        viewer.sync()
        time.sleep(0.02)

    done_printed = False
    while viewer.is_running():
        t0 = time.time()

        q = data.qpos[qadr]
        qvel = data.qvel[vadr]

        data.ctrl[:] = KP * (target_angles(data.time) - q) - KD * qvel

        mujoco.mj_step(model, data)
        viewer.sync()

        if not done_printed and data.time >= DURATION:
            print("Motion selesai (5 detik). Robot menahan pose akhir.")
            done_printed = True

        time.sleep(max(0, model.opt.timestep - (time.time() - t0)))