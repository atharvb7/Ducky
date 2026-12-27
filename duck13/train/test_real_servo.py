"""All skills with the MG996R as measured on 2026-12-27: reacts after 14-34 ms, tops out at 293 deg/s, peaks at about 0.8-1.08 Nm.
    python test_real_servo.py [runs]"""
import os, sys
from concurrent.futures import ProcessPoolExecutor
os.environ["CUDA_VISIBLE_DEVICES"] = ""; os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np
V0 = np.radians(float(os.environ.get("TOP", "300")))                  # no-load speed
def one(seed):
    import torch; torch.set_num_threads(1)
    import mujoco, duck_sim as D
    r = np.random.default_rng(seed); s = D.DuckSim(seed=seed, extra_mass=r.uniform(.05, .16), friction=r.uniform(.6, 1.1)); s.lag = 1 + seed % 2; m, d = s.m, s.d
    big = [a for a in range(m.nu) if any(k in m.actuator(a).name for k in ("hip_roll", "hip_pitch", "knee", "ankle"))]
    dof = np.array([m.jnt_dofadr[m.actuator_trnid[a, 0]] for a in big]); stall = r.uniform(.9, 1.08); s.power(1.0); top = [0.0]
    def drive(t):                                                     # as DuckSim.drive, with the motor's torque falling with speed
        s._buf = (s._buf + [np.asarray(t, float)])[-8:]; d.ctrl[s.ctrl_of] = s._buf[max(0, len(s._buf) - 1 - s.lag)][s.act_j]; cap = m.actuator_forcerange[big, 1].copy()
        for _ in range(s.DEC):
            v = d.qvel[dof]; top[0] = max(top[0], np.abs(v).max())
            m.actuator_forcerange[big, 1] = np.minimum(cap, np.maximum(0, stall * (1 - np.maximum(v, 0) / V0))); m.actuator_forcerange[big, 0] = -np.minimum(cap, np.maximum(0, stall * (1 - np.maximum(-v, 0) / V0)))
            mujoco.mj_step(m, d)
        m.actuator_forcerange[big, 0], m.actuator_forcerange[big, 1] = -cap, cap; s.t += .02; s.t_skill += .02
    s.drive = drive; o = {}; s.reset(); p = s.pos; dist = 0
    for i in range(500):
        s.step("walkreal", (.2, 0, 0) if i < 300 else (.1, 0, .6))
        if i == 299: dist = np.linalg.norm(s.pos[:2] - p[:2])
    o["walk"] = s.up > .95; o["speed"] = dist / 6; s.reset(ball=D.S.BALL_XY)
    for _ in range(200): s.step("kick")
    o["kick"] = s.up > .95 and s.ball[0] > .6; s.reset()
    for _ in range(480): s.step("dance")
    o["dance"] = s.up > .95; s.reset(rpy=(0, (np.pi / 2, -np.pi / 2)[seed % 2], 0), z=(.13, .21)[seed % 2]); o["get up"] = any(s.recover_step() == "up" for _ in range(1000))
    return o
if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 8
    with ProcessPoolExecutor(2) as ex: R = list(ex.map(one, range(n)))
    print(f"top speed {np.degrees(V0):.0f} deg/s:", "  ".join(f"{k} {sum(o[k] for o in R)}/{n}" for k in ("walk", "kick", "dance", "get up")), f"  walking {np.mean([o['speed'] for o in R]):.2f} m/s (asked 0.20)")
