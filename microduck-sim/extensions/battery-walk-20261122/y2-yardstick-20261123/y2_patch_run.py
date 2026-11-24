"""Run a script of com-tip-test-20261123/sim-foot-contact (stand_place_test.py or sim_tip.py, both unchanged) with joint
stiction and BAM friction changed the way brain_sim_check.py's --stiction-hard and --bam-friction-scale change them, by
wrapping evaluate_delay.load. Usage (from that folder, ON the Mac mini):
  python y2_patch_run.py STICTION BAMSCALE script.py [script args ...]     (STICTION 1 and BAMSCALE 1 = unchanged)"""
import os
import runpy
import sys

stiction, bscale = float(sys.argv[1]), float(sys.argv[2])
script = os.path.abspath(sys.argv[3])
HERE = os.path.dirname(script)
RL = os.path.join(os.path.dirname(HERE), "..", "..", "..", "microduck_rl")
sys.path.insert(0, os.path.join(RL, "cmu", "whole", "delay-repair-20260912"))
sys.path.insert(0, os.path.join(RL, "cmu", "model"))
sys.path.insert(0, HERE)
import evaluate_delay as ev  # noqa: E402

orig = ev.load
BAM_P = ("friction_base", "friction_stribeck", "load_friction_base", "load_friction_stribeck", "load_friction_motor",
         "load_friction_external", "load_friction_motor_stribeck", "load_friction_external_stribeck")


def load(config, *a, **k):
    out = orig(config, *a, **k)
    m, bam = out[0], out[4]
    if stiction != 1.0:  # brain_sim_check.py --stiction-hard, same lines
        dmin = 1.0 - (1.0 - 0.99) / stiction
        m.dof_solimp[6:, 0], m.dof_solimp[6:, 1] = dmin, 1.0 - (1.0 - dmin) / 100
        m.dof_solref[6:, 1] = -200.0 * stiction
    if bscale != 1.0:
        for p in BAM_P:
            prm = getattr(bam, p, None)
            if prm is not None:
                prm.value = prm.value * bscale
    return out


ev.load = load
print(f"[y2_patch_run] stiction-hard {stiction} bam-friction-scale {bscale}", flush=True)
sys.argv = [script] + sys.argv[4:]
runpy.run_path(script, run_name="__main__")
