# Round 14: attack the restart plan (read-only; run no training, simulation, cloud or robot command)

Context. MicroDuck biped, 918 g with a 3000 mAh battery backpack, training code = Pollen's microduck_rl (mjlab).
On the robot today (2026-11-24): the walking policy from stage S3 looks like its parent (toe-out 15 to 17 deg per foot,
0.11 m/s under a 0.25 command, no backward travel); the sit policy dives 32 deg onto its forehead and never completes
a rise (0 of 2); the bend policy strikes the forehead going down and again in the rise (4 of 4). The owner wants all
three retrained and asked for one short plan. He leaves on 2026-12-05. He will not accept another run that returns no
lesson.

The plan to attack: `extensions/battery-walk-20261122/PLAN-RESTART-20261124.md` (repo root
/Users/xiangzheng/code/robotics/microduck-sim). Evidence files it cites:
- `extensions/battery-walk-20261122/robot-logs-20261124/FINDINGS.md`
- `extensions/battery-walk-20261122/k1-launch-20261124/retarget.txt`, `target_poses.txt`, `bend_statics.txt`, `reads.txt`
- `microduck_rl/src/mjlab_microduck/tasks/microduck_velocity_env_cfg.py`, `microduck_sitstand_env_cfg.py`,
  `microduck_ground_pick_env_cfg.py`, and the older sit env with a head-ground penalty if you can find it
- `extensions/battery-walk-20261122/REQUIREMENTS.json` (R7, R8)

Questions, most important first. Answer each in at most 8 lines, with file and line for every fact you rely on, and say
"I would cut this" where you would.

1. Section 1 claims one cause (centre of mass 6.1 mm ahead of the heel, reward targets measured on Pollen's body).
   Does the evidence support that this drives the walker's toe-out, slow speed and missing backing? Name the strongest
   evidence against, and the cheapest reading that would refute it.
2. Walking chain W1 (retargeted HOME: pose target, action offset and stand target together), W2 (hip-yaw walking
   tolerance 0.3 to 0.1 rad), W3 (speed-tracking width 0.1 to 0.04), from scratch, two seeds each. Which of the three
   would you expect to matter, which could break walking (for example a tighter tracking width with the standing
   share, or a moved action offset under the robot-condition randomisation), and is from scratch right against a
   1000-iteration continuation from the current policy for W2 and W3? Is there a more standard term for foot heading
   or step length in legged-RL practice that you would use instead?
3. Sit: adding head-floor contact as a ramped penalty plus an episode end, a trunk-pitch cost above 20 deg, and the
   fall termination, on top of the retargeted seat that alone "was not better". Will the policy still discover a sit
   and a rise on this body, or is the realistic outcome "never sits"? What would you change so the run teaches
   something either way?
4. Bend: forehead clearance cost, a descent pose target taken from Pollen's held joints, leg pacing, beak target 30 mm.
   The same pose does not hold open-loop in this sim (0 of 20) and an earlier variant with large penalties fell 60 of
   60. What is the smallest set of these changes you would run, and with what weights relative to the existing terms?
5. Step 0 and the probes: are the three zero-cost readings the right ones, and are the probe read points (500 and 750
   iterations) early enough to show the task metric moving for these recipes? What single reading would you add?
6. Anything in the plan that could pass its own lines while the owner still sees toe-out, a head on the floor, or a
   robot that will not stand up.
