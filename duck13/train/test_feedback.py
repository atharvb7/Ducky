"""Can it walk, kick, dance and get up if only some servos report their angle?  The others are assumed to be where they were told to go
(command, 20 ms late, smoothed).      python test_feedback.py [runs]"""
import os, sys
from concurrent.futures import ProcessPoolExecutor
os.environ["CUDA_VISIBLE_DEVICES"] = ""; os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np
SETS = {"all 13 read": None, "8 leg servos read (plan)": ("hip_roll", "hip_pitch", "knee", "ankle"), "6 read (no hip roll)": ("hip_pitch", "knee", "ankle"),
        "4 read (knee, ankle)": ("knee", "ankle"), "none read": ()}
def one(a):
    name, seed = a
    import torch; torch.set_num_threads(1)
    import duck_sim as D
    r = np.random.default_rng(seed); s = D.DuckSim(seed=seed, extra_mass=r.uniform(.05, .16), friction=r.uniform(.6, 1.1)); s.lag = 1 + seed % 2
    keep = SETS[name]; guess = np.array([keep is not None and not any(j.endswith(k) for k in keep) or (keep is not None and "head" in j) for j in s.jn])
    s.d_real = s.d; est = {"q": s.home.copy(), "v": np.zeros(13)}
    real_step, real_drive = s.step, s.drive
    def drive(t):
        b = getattr(s, "_buf", []); c = b[-1] if b else s.home; new = est["q"] + (c - est["q"]) * .45; est["v"] = (new - est["q"]) / .02; est["q"] = new; real_drive(t)
    class Seen:                                                  # what the policy gets to see instead of the true state
        def __init__(s2, d): s2.__dict__["d"] = d
        def __getattr__(s2, k):
            v = getattr(s2.d, k)
            if k == "qpos": v = v.copy(); v[s.qa[guess]] = est["q"][guess]
            if k == "qvel": v = v.copy(); v[s.va[guess]] = est["v"][guess]
            return v
    def step(skill, cmd=(0, 0, 0)):
        def drv(t): s.d = s.d_real; drive(t)
        s.drive = drv; s.d = Seen(s.d_real) if guess.any() else s.d_real
        try: real_step(skill, cmd)
        finally: s.d = s.d_real; s.drive = drive
    s.step, s.drive = step, drive; out = {}
    s.reset(); p = s.pos
    for i in range(500): step("walkreal", (.2, 0, 0) if i < 300 else (.1, 0, .6))
    out["walk"] = s.up > .95; out["dist"] = np.linalg.norm(s.pos[:2] - p[:2])
    s.reset(ball=D.S.BALL_XY); est.update(q=s.home.copy(), v=np.zeros(13))
    for i in range(200): step("kick")
    out["kick"] = s.up > .95 and s.ball[0] > .6
    s.reset(); est.update(q=s.home.copy(), v=np.zeros(13))
    for i in range(480): step("dance")
    out["dance"] = s.up > .95
    s.reset(rpy=(0, np.pi / 2, 0), z=.13); est.update(q=s.home.copy(), v=np.zeros(13)); out["getup"] = any(s.recover_step() == "up" for _ in range(900))
    return name, out
if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 8
    with ProcessPoolExecutor(2) as ex: R = list(ex.map(one, [(k, i) for k in SETS for i in range(n)]))
    for k in SETS:
        x = [o for m, o in R if m == k]; print(f"{k:28s} walk {sum(o['walk'] for o in x)}/{n} ({np.mean([o['dist'] for o in x]):.2f} m)  kick {sum(o['kick'] for o in x)}/{n}  dance {sum(o['dance'] for o in x)}/{n}  get up {sum(o['getup'] for o in x)}/{n}")
