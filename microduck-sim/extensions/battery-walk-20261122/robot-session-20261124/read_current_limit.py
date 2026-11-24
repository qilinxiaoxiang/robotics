"""Read-only: Current Limit (control-table address 38, 2 bytes, EEPROM) of the 14 MicroDuck body servos (IDs 1-14).

Runs ON the A7Z, with the brain stopped (walk_wired.py owns the servo port; this refuses while it runs), and installs
nothing: the script goes over ssh on stdin.

    ssh a7z '/home/radxa/.venvs/duck-policy/bin/python - --port /dev/ttyAS2 --baud 500000' < read_current_limit.py
    python3 read_current_limit.py --dry-run          (anywhere) prints the packets it would send, sends nothing

Bus access is check_voltage_limit.py's (guide/firmware/pi/check_voltage_limit.py 62-101): one DYNAMIXEL Protocol 2.0
READ instruction (0x02) per ID covering addresses 32-145, the same packet byte for byte (test_motion_blocks.py checks
it); address 38 is taken from that block. It never sends a WRITE. Port and baud: CURRENT-STATE.json servo_bus_hosts
(A7Z over J12 UART2 /dev/ttyAS2 at 500 kbaud, through the OpenRB's openrb_dual_host bridge). The brain process pattern is
the deploy tool's (microduck_rl/cmu/deploy/deploy_policy.py 92, guide/firmware/pi/replace_servo.py 193).

Unit: 1 count = 1 mA. The repository writes this register raw in mA (jaw_ctl.py 33 ADDR_CURRENT_LIMIT 38, 39
CURRENT_LIMIT_MA 150, 157 sync_write); ROBOTIS XL330-M288 e-manual: Current Limit unit 1.0 mA, default and maximum 1750
(quoted in gpt-consult-20261124/brief_r7.md and CURRENT-STATE.json leg_torque_limit). The jaw (ID15) is not read: its 150
mA is set by jaw_ctl.py.
Exit 0 when all 14 answer, 1 when one does not answer, 2 when the brain runs or the port cannot be opened.
"""
import argparse
import struct
import subprocess
import sys
import time

BRAIN_PATTERN = "^/home/radxa/.venvs/duck-policy/bin/python walk_wired.py"
ROLES = {1: "R ankle pitch", 2: "R knee pitch", 3: "R hip pitch", 4: "R hip roll", 5: "R hip yaw",
         6: "L ankle pitch", 7: "L knee pitch", 8: "L hip pitch", 9: "L hip roll", 10: "L hip yaw",
         11: "Head pitch", 12: "Neck pitch", 13: "Head yaw", 14: "Head roll"}
START, LENGTH = 32, 146 - 32           # check_voltage_limit.py 55: one read covers addresses 32..145
ADDR_CURRENT_LIMIT = 38
EXPECTED = 1750
INST_READ = 0x02

_CRC = []
for _i in range(256):
    _c = _i << 8
    for _ in range(8):
        _c = ((_c << 1) ^ 0x8005) if _c & 0x8000 else (_c << 1)
    _CRC.append(_c & 0xFFFF)


def crc16(data):
    c = 0
    for b in data:
        c = ((c << 8) ^ _CRC[((c >> 8) ^ b) & 0xFF]) & 0xFFFF
    return c


def read_packet(dxl_id):
    """Protocol 2.0 READ (check_voltage_limit.read_packet): the only instruction this script sends."""
    params = struct.pack("<HH", START, LENGTH)
    body = bytes([0xFF, 0xFF, 0xFD, 0x00, dxl_id]) + struct.pack("<H", len(params) + 3) + bytes([INST_READ]) + params
    return body + struct.pack("<H", crc16(body))


def read_block(ser, dxl_id, timeout=0.05):
    """check_voltage_limit.read_block: (error byte, data for addresses 32..145) or None."""
    ser.reset_input_buffer()
    ser.write(read_packet(dxl_id))
    want = 11 + LENGTH
    buf = b""
    end = time.perf_counter() + timeout
    while time.perf_counter() < end:
        buf += ser.read(max(1, want - len(buf)))
        k = buf.find(b"\xff\xff\xfd\x00" + bytes([dxl_id]))
        if k >= 0 and len(buf) >= k + 7:
            n = struct.unpack_from("<H", buf, k + 5)[0]
            if len(buf) >= k + 7 + n:
                pkt = buf[k:k + 7 + n]
                if pkt[7] != 0x55 or n != 4 + LENGTH or crc16(pkt[:-2]) != struct.unpack_from("<H", pkt, len(pkt) - 2)[0]:
                    return None
                return pkt[8], pkt[9:9 + LENGTH]
    return None


def current_limit(data):
    return struct.unpack_from("<H", data, ADDR_CURRENT_LIMIT - START)[0]


def report(values):
    """values: {id: raw or None}. Lines to print and the exit code."""
    lines = [" ID  role            raw    amperes"]
    for i, role in ROLES.items():
        v = values.get(i)
        lines.append(f"{i:>3}  {role:<14}  " + ("no answer" if v is None else f"{v:>5}  {v / 1000:.3f} A"))
    got = [v for v in values.values() if v is not None]
    missing = [i for i in ROLES if values.get(i) is None]
    if got:
        lines.append(f"minimum {min(got)} = {min(got) / 1000:.3f} A; all {len(ROLES)} equal {EXPECTED}: "
                     f"{'yes' if not missing and all(v == EXPECTED for v in got) else 'no'}")
    if missing:
        lines.append(f"no answer from IDs {missing}")
    return lines, 1 if missing else 0


def brain_running():
    return subprocess.run(["pgrep", "-f", BRAIN_PATTERN], capture_output=True).returncode == 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--port", default="/dev/ttyAS2")
    ap.add_argument("--baud", type=int, default=500_000)
    ap.add_argument("--dry-run", action="store_true", help="print the READ packets and the brain check; open nothing")
    a = ap.parse_args(argv)
    if a.dry_run:
        print(f"would refuse while a process matches {BRAIN_PATTERN!r}; then open {a.port} at {a.baud} bps and send, "
              f"per ID, one READ of addresses {START}-{START + LENGTH - 1} (Current Limit = bytes {ADDR_CURRENT_LIMIT - START}-"
              f"{ADDR_CURRENT_LIMIT - START + 1} of the answer, little endian, 1 mA per count); no WRITE")
        for i in ROLES:
            print(f"  ID{i:>2} {ROLES[i]:<14} {read_packet(i).hex(' ')}")
        return 0
    if brain_running():
        print("the brain (walk_wired.py) is running and owns the servo port: stop it first; nothing read")
        return 2
    import serial
    try:
        ser = serial.Serial(a.port, a.baud, timeout=0.005)
    except (serial.SerialException, OSError) as e:
        print(f"Cannot open {a.port}: {e}")
        return 2
    values = {}
    for i in ROLES:
        got = None
        for _ in range(3):
            got = read_block(ser, i)
            if got:
                break
        values[i] = current_limit(got[1]) if got else None
    ser.close()
    print(f"Port {a.port} at {a.baud} bps; Current Limit (address {ADDR_CURRENT_LIMIT}), read only")
    lines, code = report(values)
    print("\n".join(lines))
    return code


if __name__ == "__main__":
    sys.exit(main())
