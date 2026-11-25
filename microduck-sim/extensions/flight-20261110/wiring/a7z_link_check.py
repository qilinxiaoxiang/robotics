#!/usr/bin/env python3
"""Check the A7Z <-> FC MAVLink lead from the A7Z side (runs on the A7Z, pyserial only, no pymavlink).

    python3 a7z_link_check.py [--port /dev/ttyAS4] [--baud 500000] [--seconds 15]

Prints one line per second while it runs, so the person at the robot sees each direction come alive:
- FC -> A7Z (FC TX5 -> A7Z pin 18): MAVLink2 HEARTBEAT frames from the FC (ArduPilot sends one per second on every
  MAVLink port).
- A7Z -> FC (A7Z pin 16 -> FC RX5): every second it sends COMMAND_LONG MAV_CMD_REQUEST_MESSAGE asking for
  AUTOPILOT_VERSION; the FC answers with COMMAND_ACK and AUTOPILOT_VERSION only if it received the request.
Exit 0 when both directions were seen, 1 otherwise. If nothing arrives at all, try the other baud (115200).
"""
import argparse
import struct
import sys
import time

import serial

CRC_EXTRA = {0: 50, 76: 152, 77: 143, 148: 178}
NAMES = {0: 'HEARTBEAT', 77: 'COMMAND_ACK', 148: 'AUTOPILOT_VERSION'}


def x25(data, crc=0xFFFF):
    for b in data:
        t = b ^ (crc & 0xFF)
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


def frame(seq, msgid, payload, sysid=255, compid=190):
    body =struct.pack('<BBBBBB', len(payload), 0, 0, seq & 0xFF, sysid, compid) + msgid.to_bytes(3, 'little') + payload
    crc = x25(bytes([CRC_EXTRA[msgid]]), x25(body))
    return b'\xfd' + body + struct.pack('<H', crc)


def request_version(seq, target_sys):
    # COMMAND_LONG: param1..7 (float), command (uint16), target_system, target_component, confirmation
    payload = struct.pack('<7fHBBB', 148.0, 0, 0, 0, 0, 0, 0, 512, target_sys, 1, 0)
    return frame(seq, 76, payload)


def parse(buf):
    """Yield (msgid, sysid, payload, ok) for complete MAVLink2 frames; return the unconsumed tail."""
    out = []
    while True:
        i = buf.find(b'\xfd')
        if i < 0:
            return out, b''
        buf = buf[i:]
        if len(buf) < 12:
            return out, buf
        ln, incompat = buf[1], buf[2]
        total = 10 + ln + 2 + (13 if incompat & 1 else 0)
        if len(buf) < total:
            return out, buf
        msgid = int.from_bytes(buf[7:10], 'little')
        body, crc = buf[1:10 + ln], struct.unpack('<H', buf[10 + ln:12 + ln])[0]
        ok = msgid in CRC_EXTRA and x25(bytes([CRC_EXTRA[msgid]]), x25(body)) == crc
        out.append((msgid, buf[5], buf[10:10 + ln], ok))
        buf = buf[total:] if ok or msgid not in CRC_EXTRA else buf[1:]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyAS4')
    # 500000: exact on the A7Z's 24 MHz UART clock (921600 arrived garbled, 2026-11-24); FC SERIAL5_BAUD 500
    ap.add_argument('--baud', type=int, default=500000)
    ap.add_argument('--seconds', type=float, default=15)
    a = ap.parse_args()
    s = serial.Serial(a.port, a.baud, timeout=0.05)
    t0, nxt, seq, tail = time.time(), 0.0, 0, b''
    nbytes, hb, replies, fc_sys, last = 0, 0, {}, 1, {}
    while time.time() - t0 < a.seconds:
        data = s.read(512)
        nbytes += len(data)
        frames, tail = parse(tail + data)
        for msgid, sysid, payload, ok in frames:
            if not ok:
                continue
            if msgid == 0:
                hb += 1
                fc_sys = sysid
                last['hb'] = payload
            elif msgid in (77, 148):
                replies[msgid] = replies.get(msgid, 0) + 1
                last[msgid] = payload
        el = time.time() - t0
        if el >= nxt:
            s.write(request_version(seq, fc_sys))
            # broadcast GCS heartbeat: ArduPilot forwards it to its other links, so a listener on the FC's USB sees
            # whether the FC receives this lead at all (separates "FC hears nothing" from "FC hears but does not answer")
            s.write(frame(seq + 1, 0, struct.pack('<IBBBBB', 0, 6, 8, 0, 4, 3)))
            seq += 2
            print(f'{el:4.0f} s  bytes in {nbytes:6d}  FC->A7Z heartbeats {hb:3d}  '
                  f'A7Z->FC answers: COMMAND_ACK {replies.get(77, 0)}, AUTOPILOT_VERSION {replies.get(148, 0)}', flush=True)
            nxt += 1.0
    ok_rx, ok_tx = hb > 0, bool(replies)
    print(f'FC -> A7Z (FC TX5 -> pin 18): {"OK" if ok_rx else "NOTHING"}; A7Z -> FC (pin 16 -> FC RX5): {"OK" if ok_tx else "NOTHING"}')
    if 148 in last and len(last[148]) >= 20:   # capabilities u64, uid u64, flight_sw_version u32
        sw = struct.unpack('<I', last[148][16:20])[0]
        print(f'FC firmware {sw >> 24}.{(sw >> 16) & 0xFF}.{(sw >> 8) & 0xFF} (FC sysid {fc_sys})')
    if nbytes == 0:
        print('no bytes at all: check the lead, the FC power, SERIAL5_PROTOCOL 2 on the FC, or try --baud 115200')
    elif not ok_rx:
        print('bytes but no valid frames: baud mismatch (try the other one) or TX/RX swapped')
    sys.exit(0 if ok_rx and ok_tx else 1)


if __name__ == '__main__':
    main()
