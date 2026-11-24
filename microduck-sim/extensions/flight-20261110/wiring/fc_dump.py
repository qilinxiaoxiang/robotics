#!/usr/bin/env python3
"""Read-only: back up every parameter to fc-params-<stamp>.json and list sensor messages seen for 8 s."""
import json, sys, time, collections
from pymavlink import mavutil
port = sys.argv[1] if len(sys.argv) > 1 else "/dev/cu.usbmodem101"
m = mavutil.mavlink_connection(port, baud=115200)
m.wait_heartbeat(timeout=10)
m.mav.param_request_list_send(m.target_system, m.target_component)
params, total, t0 = {}, None, time.time()
counts = collections.Counter(); last = {}
while time.time() - t0 < 40:
    msg = m.recv_match(blocking=True, timeout=1)
    if msg is None:
        if total and len(params) >= total: break
        continue
    t = msg.get_type()
    if t == "PARAM_VALUE":
        params[msg.param_id] = msg.param_value; total = msg.param_count
        if len(params) >= total: break
    else:
        counts[t] += 1; last[t] = msg
stamp = time.strftime("%Y%m%d-%H%M%S")
out = f"fc-params-{stamp}.json"
json.dump(dict(sorted(params.items())), open(out, "w"), indent=0)
print("params", len(params), "of", total, "->", out)
m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
t0 = time.time()
while time.time() - t0 < 8:
    msg = m.recv_match(blocking=True, timeout=1)
    if msg: counts[msg.get_type()] += 1; last[msg.get_type()] = msg
print("messages:", dict(counts))
for k in ("DISTANCE_SENSOR", "OPTICAL_FLOW", "RANGEFINDER", "SYS_STATUS"):
    if k in last: print(k, last[k].to_dict())
for k in ("STATUSTEXT",):
    pass
keys = ["FRAME_CLASS","FRAME_TYPE","SERIAL1_PROTOCOL","SERIAL1_BAUD","SERIAL5_PROTOCOL","SERIAL5_BAUD","SERIAL4_PROTOCOL","SERIAL4_BAUD","FLOW_TYPE","RNGFND1_TYPE",
        "MOT_PWM_TYPE","BATT_MONITOR","BATT_AMP_PERVLT","BATT_VOLT_MULT","AHRS_ORIENTATION","SERVO1_FUNCTION","SERVO2_FUNCTION",
        "SERVO3_FUNCTION","SERVO4_FUNCTION","ARMING_CHECK","FS_THR_ENABLE","FS_GCS_ENABLE","SERVO_BLH_AUTO","SERVO_BLH_BDMASK"]
print({k: params.get(k) for k in keys})
