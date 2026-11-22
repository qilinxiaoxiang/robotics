# How the lead really lies: Shawn's photo of 2026-11-21 20:28

Photo `IMG_7408.HEIC` (Shawn's Downloads folder, taken 20:28:46 EST from above, not copied into this repository), sent with:
"这是一种可能的线的造型 ... 就是刚才我们晚上走的那一段。当然现在已经向前漂移了，刚才可能鸭子和充电宝之间没有离这么远。总之它会有一个环在那，
然后可能转身的时候就会被那个环提供的力顶住，也不完全是摩擦力。你看看那个线的构型，能不能做点柔性物体的构造。"

What the photo shows (pixel measurements scaled by the bank's 160 mm length; about 15 % uncertain because the camera was not exactly overhead):

- Lead: thin, black, smooth jacket (rubber or TPE, about 3 to 4 mm), not braided.
- Exit: the lead leaves the charger pack at its lower left corner and runs backward along the floor at once; it does not stand out sideways.
- Power bank: a black ribbed column lying on its long side behind the robot and to its left, port end toward the robot; port about 0.45 m
  from the lead's exit, about 20 deg to the left of straight behind. Its shape fits the Xiaomi 25000 (55 x 55 x 160 mm); the model name
  cannot be read in the photo.
- Loop: about half way the lead makes one closed loop on the floor, crossing over itself, 8 to 9 cm across, centred about 0.22 m behind and
  0.14 m to the left of the exit.
- Length on the floor about 0.75 m, plus the plug and the drop from the pack: consistent with the 1 m lead.
- Shawn: by the time of the photo the robot had drifted forward; during the stuck turns of 20:12 robot and bank were probably closer, so
  the lead had more slack than shown.

Shawn's reading: the loop pushes back when the robot turns; it is the loop's springiness, not only floor friction.

Hypothesis to test in stage Y2, not established: in a right turn the pack's rear left corner swings left and backward, into the loop, and
the stiff loop is squeezed and props against it; in a left turn the corner moves away and the loop only opens. That would give a load on
the right turn only.

Use in the sim: start layout `photo` of the lead model (waypoints above, loop diameter and extra slack as parameters, lead-to-lead contact,
a `memory` parameter for the curl a coiled lead keeps).
