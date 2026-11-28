# Battery walk: history moved off the overview page

## 2026-11-28 pick action as it stood before the near-ball line (overview.json now[2])

```json
{
 "what": "叼球：真机试过两版未训练文件，各 5 次里 3 次含住站稳；下一步是叼前位置微调",
 "gap": 4,
 "why": "真机要等你在场，训练先买下来省你一趟。仿真在叼球上三次没对上真机，所以今晚的仿真分数只记不取舍。",
 "basis": [
  {
   "kind": "robot",
   "text": "球在训练位置（脚尖前 3.2 厘米）且没被相机带偏的 6 次全部含住站稳；两版各 5 次，分不出谁更好",
   "source": "q1-20261127/out/q0r-robot-20261128/loop_leanonly_a2-a5.txt"
  },
  {
   "kind": "sim",
   "text": "带偏置那一路训 640 轮后回放：0 度 15/32，4 度 14/32，合计 29/64（未训练 29/64）；前后摔 4 次对 9 次，头磕地 8 次对 5 次",
   "source": "q1-20261127/out/bw-q1-leanimu-m0/q1_result.txt"
  },
  {
   "kind": "sim",
   "text": "只加踝前倾那一路训 640 轮后回放：0 度 16/32，4 度 3/32，合计 19/64（未训练 15/64）；4 度那格仍以侧摔为主（15 次）",
   "source": "q1-20261127/out/bw-q1-lean-m0/q1_result.txt"
  },
  {
   "kind": "sim",
   "text": "参照（同一命令、同一台机器）：两版未训练文件在 0 度和 4 度合计，只加踝前倾 15/64，带偏置 29/64",
   "source": "q1-20261127/out/bw-q1-ref-m0/q1_result.txt"
  },
  {
   "kind": "sim",
   "text": "预检：整条链路跑通；训练环境里未训练的带偏置版摔倒占比 0.30，只加踝前倾 0.41；每轮 4.7 秒",
   "source": "q1-20261127/out/bw-q1-pre/a/heartbeat.json"
  },
  {
   "kind": "sim",
   "text": "只加踝前倾：传感器多读 0、1、2、3、4 度前倾时完成 18、15、10、8、2（各 32 次；0 度那格换到同一台机器重读是 13）",
   "source": "q1-20261127/out/bw-q0r-m4/q1_result.txt"
  },
  {
   "kind": "sim",
   "text": "踝前倾再加 6.3 度俯仰偏置：0 度和 4 度两头都是 14 到 15/32，往后摔 3 到 6 次",
   "source": "q1-20261127/out/bw-q0r-m4/q1_result.txt"
  },
  {
   "kind": "sim",
   "text": "上机前检查（只和旧模型比）：只加踝前倾 17/24、带偏置 21/24，旧模型 4/24，两版都通过；自己仍摔 7 次和 3 次",
   "source": "q1-20261127/out/bw-q0r-m4/check_bw-q-leanonly.log"
  },
  {
   "kind": "robot",
   "text": "真机这副机身安静站立时，传感器比关节多读的前倾按天变：11-25 0.3 度，11-22 1.2 度，11-24 3.9 度，11-23 4.2 度；深弯腰时 8 到 9 度",
   "source": "q1-20261127/imu-mount/imu_mount_kin.txt"
  },
  {
   "kind": "sim",
   "text": "旧机身 seepick61：球在训练点完成 24/32，远 2.5 到 6 厘米完成 11/32，和真机近处夹住、远处四次咬空一致",
   "source": "q1-20261127/out/bw-q0c-1/q1_result.txt"
  },
  {
   "kind": "sim",
   "text": "脚不动时嘴尖在地面上够得到的范围只有前后约 3 厘米、左右不到 3 厘米",
   "source": "q0-20261127/pick_reach.txt"
  },
  {
   "kind": "robot",
   "text": "27 日真机停点：球在脚前 11.3 到 17.6 厘米，左右差 9 厘米；五次停下时都已看不到球，靠估算速度盲走",
   "source": "q0-20261127/approach_stops_20261127.json"
  }
 ],
 "pass_then": "叼前先微调位置：离球太近就后退一点，低头放慢，再弯腰叼。",
 "fail_then": "微调后仍咬空或后摔：先查相机报的球位为什么偏，再谈训练。",
 "status": "真机 11-28：只加踝前倾 3/5 含住站稳、1 次后摔（球近 4.8 厘米）、1 次咬空（球远 4 厘米）；带偏置 3/5、2 次咬空、没摔。"
}
```
