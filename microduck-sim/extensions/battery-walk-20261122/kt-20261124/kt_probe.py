"""KT probe (read only): build the groundpick replay env on the 918 g body with 2 envs and list what head-contact
detection can use: sensors in the scene, bodies under the head, their collision geoms, the floor geom, and whether the
warp data exposes contacts. Run from the microduck_rl mirror root with PYTHONPATH=src."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path("cmu/finetune/kaggle").resolve()))
import skill_worker as skw

skw._install_stop_shim()
import mjlab_microduck.tasks  # noqa: F401,E402
import mujoco  # noqa: E402
from mjlab.envs import ManagerBasedRlEnv  # noqa: E402

cfg = skw.make_env_cfg("groundpick", "battery-v2m5-w918-20261123", recipe="pollen", conditions="robot")
cfg.scene.num_envs = 2
print("events", {k: getattr(e, "mode", "") for k, e in cfg.events.items()})
print("scene sensors", list(getattr(cfg.scene, "sensors", None) or []))
env = ManagerBasedRlEnv(cfg=cfg, device="cpu")
m = env.sim.mj_model
print("sensors in env.scene", list(env.scene.sensors.keys()) if hasattr(env.scene, "sensors") else None)
names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i) for i in range(m.nbody)]
par = list(m.body_parentid)
print("bodies", [(i, n, names[par[i]]) for i, n in enumerate(names)])
for g in range(m.ngeom):
    if m.geom_contype[g] or m.geom_conaffinity[g]:
        print("coll geom", g, mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g), "body", names[m.geom_bodyid[g]],
              "type", int(m.geom_type[g]), "aabb", [round(float(v), 4) for v in m.geom_aabb[g]])
d = env.sim.data
print("data attrs with contact", [a for a in dir(d) if "contact" in a.lower() or "nacon" in a.lower()])
c = getattr(d, "contact", None)
print("contact attrs", [a for a in dir(c) if not a.startswith("_")] if c is not None else None)
env.close()
