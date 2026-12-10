#!/usr/bin/env python3
"""Read-only measurement of the R2 MCU auto-report rate on /dev/myserial.

Receives only. The sole thing this script can ever transmit is ONE
set_auto_report_state(enable=True, forever=False) frame, and only if no valid
frame arrives within --no-packet-timeout seconds after opening the port.
No motor / motion / beep / servo command exists in this file. Nothing is
published on ROS. The serial port must be free (stop the nav stack first;
battery_osd.py releases it while /tmp/r2_serial_for_driver exists).

Frame layout (Rosmaster_Lib 3.3.9 __receive_data):
  0xFF 0xFB len type payload... checksum
  len      = payload_bytes + 3  (len byte + type byte + checksum byte + payload)
  checksum = (len + type + sum(payload)) & 0xFF
Payload sizes: 0x0A speed 7 (vx,vy,vz int16 /1000; battery u8 /10),
  0x0B MPU raw 18 (9x int16), 0x0E ICM raw 18 (9x int16),
  0x0C attitude 6 (roll,pitch,yaw int16 /10000), 0x0D encoder 16 (4x int32).

Every limit used here is logged at start and its hit count in the summary:
  NO_PACKET_TIMEOUT_S, MAX_LEN (resync if len byte is outside 3..MAX_LEN),
  per-type expected payload size (mismatch counted, frame not decoded),
  first MAX_EVENT_LINES anomaly lines are printed in full, the rest only counted.
"""
import argparse
import csv
import datetime
import math
import os
import struct
import sys
import time

import serial

KST = datetime.timezone(datetime.timedelta(hours=9))
HEAD1, HEAD2 = 0xFF, 0xFB
MAX_LEN = 64
MAX_EVENT_LINES = 30
EXPECT_PAYLOAD = {0x0A: 7, 0x0B: 18, 0x0E: 18, 0x0C: 6, 0x0D: 16}
NAMES = {0x0A: 'speed', 0x0B: 'mpu_raw', 0x0E: 'icm_raw', 0x0C: 'attitude', 0x0D: 'encoder'}
# fields tracked for value-change analysis: type -> [(name, fmt, offset, scale_text, scale)]
FIELDS = {
    0x0A: [('vx', '<h', 0, '/1000 m/s', 1 / 1000.0), ('steer_vy', '<h', 2, '/1000 (driver: steer angle)', 1 / 1000.0),
           ('vz', '<h', 4, '/1000', 1 / 1000.0), ('batt', '<B', 6, '/10 V', 0.1)],
    0x0B: [('gx', '<h', 0, '*1/3754.9 rad/s', 1 / 3754.9), ('gy', '<h', 2, '*-1/3754.9', -1 / 3754.9),
           ('gz', '<h', 4, '*-1/3754.9 rad/s (lib sign)', -1 / 3754.9),
           ('ax', '<h', 6, '/1671.84 m/s2', 1 / 1671.84), ('ay', '<h', 8, '/1671.84', 1 / 1671.84),
           ('az', '<h', 10, '/1671.84', 1 / 1671.84)],
    0x0E: [('gx', '<h', 0, '/1000 rad/s', 1e-3), ('gy', '<h', 2, '/1000', 1e-3), ('gz', '<h', 4, '/1000 rad/s', 1e-3),
           ('ax', '<h', 6, '/1000', 1e-3), ('ay', '<h', 8, '/1000', 1e-3), ('az', '<h', 10, '/1000', 1e-3)],
    0x0C: [('roll', '<h', 0, '/10000', 1e-4), ('pitch', '<h', 2, '/10000', 1e-4), ('yaw', '<h', 4, '/10000', 1e-4)],
    0x0D: [('enc1', '<i', 0, 'raw', 1), ('enc2', '<i', 4, 'raw', 1), ('enc3', '<i', 8, 'raw', 1), ('enc4', '<i', 12, 'raw', 1)],
}
JUDGE = [(0x0A, 'vx'), (0x0A, 'steer_vy'), (0x0B, 'gz'), (0x0E, 'gz')]


def kst_now():
    return datetime.datetime.now(KST).strftime('%Y-%m-%d %H:%M:%S.%f')[:-3] + ' KST'


class Out:
    def __init__(self, path):
        self.f = open(path, 'w', buffering=1) if path else None

    def p(self, s=''):
        print(s, flush=True)
        if self.f:
            self.f.write(s + '\n')


def send_auto_report_enable(ser):
    """The ONLY transmit in this script: set_auto_report_state(True, forever=False)."""
    cmd = [0xFF, 0xFC, 0x05, 0x01, 0x01, 0x00]
    cmd.append(sum(cmd, 257 - 0xFC) & 0xFF)
    ser.write(bytes(cmd))
    ser.flush()
    return cmd


class Parser:
    def __init__(self, out):
        self.out = out
        self.buf = bytearray()
        self.tbuf = []  # per-byte chunk timestamp (monotonic) of read completion
        self.frames = []  # (t_mono, type, payload bytes)
        self.cnt_checksum_err = 0
        self.cnt_bad_len = 0
        self.cnt_resync_bytes = 0
        self.cnt_type_len_mismatch = {}
        self.cnt_unknown = {}
        self.cks_by_type = {}
        self.events = 0

    def event(self, msg):
        self.events += 1
        if self.events <= MAX_EVENT_LINES:
            self.out.p(f'[event {self.events}] {msg}')
        elif self.events == MAX_EVENT_LINES + 1:
            self.out.p(f'[event] further anomaly lines suppressed (limit {MAX_EVENT_LINES}); they are still counted in the summary')

    def feed(self, data, t):
        self.buf += data
        self.tbuf += [t] * len(data)
        i = 0
        n = len(self.buf)
        while True:
            # locate header
            j = self.buf.find(bytes([HEAD1, HEAD2]), i)
            if j < 0:
                # keep a trailing 0xFF that might start a header
                keep = 1 if (n > i and self.buf[-1] == HEAD1) else 0
                skip = (n - keep) - i
                if skip > 0:
                    self.cnt_resync_bytes += skip
                    self.event(f'resync: skipped {skip} byte(s) without header at t={t:.6f}')
                i = n - keep
                break
            if j > i:
                self.cnt_resync_bytes += j - i
                self.event(f'resync: skipped {j - i} byte(s) before header: {bytes(self.buf[i:j]).hex()}')
            i = j
            if n - i < 4:
                break
            ln = self.buf[i + 2]
            if ln < 3 or ln > MAX_LEN:
                self.cnt_bad_len += 1
                self.event(f'bad len byte {ln} (valid 3..{MAX_LEN}) after header at t={self.tbuf[i]:.6f}; dropping 1 byte, rescanning')
                i += 1
                continue
            total = ln + 2
            if n - i < total:
                break
            typ = self.buf[i + 3]
            payload = bytes(self.buf[i + 4:i + total - 1])
            chk = self.buf[i + total - 1]
            calc = (ln + typ + sum(payload)) & 0xFF
            tend = self.tbuf[i + total - 1]
            if calc != chk:
                self.cnt_checksum_err += 1
                self.cks_by_type[typ] = self.cks_by_type.get(typ, 0) + 1
                self.event(f'checksum error: len={ln} type=0x{typ:02X} rx=0x{chk:02X} calc=0x{calc:02X} '
                           f'frame={bytes(self.buf[i:i + total]).hex()}; dropping 1 byte, rescanning')
                i += 1
                continue
            if typ not in EXPECT_PAYLOAD:
                self.cnt_unknown[typ] = self.cnt_unknown.get(typ, 0) + 1
                self.event(f'unknown type 0x{typ:02X} len={ln} payload={payload.hex()}')
            elif len(payload) != EXPECT_PAYLOAD[typ]:
                self.cnt_type_len_mismatch[typ] = self.cnt_type_len_mismatch.get(typ, 0) + 1
                self.event(f'type 0x{typ:02X} payload {len(payload)} B != expected {EXPECT_PAYLOAD[typ]} B (not decoded)')
            else:
                self.frames.append((tend, typ, payload))
            # unknown / mismatched frames still count as seen frames with valid checksum
            if typ not in EXPECT_PAYLOAD or len(payload) != EXPECT_PAYLOAD[typ]:
                self.frames.append((tend, typ, None))
            i += total
        del self.buf[:i]
        del self.tbuf[:i]


def mean(a):
    return sum(a) / len(a) if a else float('nan')


def std(a):
    if len(a) < 2:
        return float('nan')
    m = mean(a)
    return math.sqrt(sum((x - m) ** 2 for x in a) / (len(a) - 1))


def pct(a, q):
    if not a:
        return float('nan')
    s = sorted(a)
    return s[min(len(s) - 1, int(round(q * (len(s) - 1))))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--device', default='/dev/myserial')
    ap.add_argument('--duration', type=float, default=30.0)
    ap.add_argument('--no-packet-timeout', type=float, default=3.0)
    ap.add_argument('--out-dir', default='.')
    ap.add_argument('--label', default='run')
    a = ap.parse_args()

    os.makedirs(a.out_dir, exist_ok=True)
    txt = os.path.join(a.out_dir, f'mcu_rate_{a.label}.txt')
    csvp = os.path.join(a.out_dir, f'mcu_rate_{a.label}_frames.csv')
    out = Out(txt)
    out.p(f'# measure_mcu_report_rate.py label={a.label}')
    out.p(f'# device={a.device} baud=115200 duration={a.duration}s no_packet_timeout={a.no_packet_timeout}s')
    out.p(f'# limits: NO_PACKET_TIMEOUT_S={a.no_packet_timeout} MAX_LEN={MAX_LEN} MAX_EVENT_LINES={MAX_EVENT_LINES}')
    out.p('# transmit policy: receive only; at most one set_auto_report_state(True, forever=False) if no valid frame within the timeout')

    ser = serial.Serial(a.device, 115200, timeout=0.05)
    try:
        ser.reset_input_buffer()
    except Exception as e:
        out.p(f'# reset_input_buffer failed: {e}')
    sent = None
    parser = Parser(out)
    t_open = time.monotonic()
    t_start = t_open
    wall_start = kst_now()
    out.p(f'port opened {wall_start} (mono {t_open:.6f})')
    t_wait_deadline = t_open + a.no_packet_timeout
    measuring_from_open = True
    t_end = t_start + a.duration
    total_bytes = 0
    reads = 0
    while True:
        now = time.monotonic()
        if now >= t_end:
            break
        data = ser.read(max(1, ser.in_waiting))
        t = time.monotonic()
        if data:
            reads += 1
            total_bytes += len(data)
            parser.feed(data, t)
        if sent is None and not parser.frames and t >= t_wait_deadline:
            cmd = send_auto_report_enable(ser)
            sent = (kst_now(), t, bytes(cmd).hex())
            out.p(f'NO valid frame within {a.no_packet_timeout}s -> SENT set_auto_report_state(True, forever=False) '
                  f'bytes={sent[2]} at {sent[0]}; measurement restarts now for the full {a.duration}s')
            # restart measurement window
            parser = Parser(out)
            total_bytes = 0
            reads = 0
            t_start = time.monotonic()
            t_end = t_start + a.duration
            wall_start = kst_now()
            measuring_from_open = False
    wall_end = kst_now()
    ser.close()
    out.p(f'measurement window: start {wall_start} end {wall_end} duration {t_end - t_start:.3f}s '
          f'(window start counted from {"port open" if measuring_from_open else "after the auto-report command"})')
    out.p(f'auto_report_command_sent: {"YES at " + sent[0] + " bytes=" + sent[2] if sent else "NO"}')
    out.p(f'total bytes received: {total_bytes} ({total_bytes / a.duration:.0f} B/s), serial reads: {reads}')
    out.p(f'checksum_errors_total={parser.cnt_checksum_err} bad_len={parser.cnt_bad_len} '
          f'resync_skipped_bytes={parser.cnt_resync_bytes} unknown_types={parser.cnt_unknown or 0} '
          f'type_len_mismatch={parser.cnt_type_len_mismatch or 0}')
    out.p('note: frame timestamp = completion time of the serial read that delivered the last byte; USB-serial (CH340) '
          'buffering can bunch bytes, so single intervals are jittery; mean Hz uses (count-1)/(t_last-t_first).')

    # per type stats
    by = {}
    for t, typ, pl in parser.frames:
        by.setdefault(typ, []).append((t, pl))
    out.p('')
    out.p('== per-type timing ==')
    out.p('type  name      count  mean_Hz  int_mean_ms  int_min_ms  int_p50_ms  int_p99_ms  int_max_ms  int_std_ms  cksum_err')
    for typ in sorted(set(list(by) + list(parser.cks_by_type))):
        ts = [x[0] for x in by.get(typ, [])]
        iv = [(ts[k + 1] - ts[k]) * 1000.0 for k in range(len(ts) - 1)]
        hz = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 and ts[-1] > ts[0] else float('nan')
        out.p(f'0x{typ:02X}  {NAMES.get(typ, "?"):<8}  {len(ts):5d}  {hz:7.3f}  {mean(iv):11.3f}  '
              f'{min(iv) if iv else float("nan"):10.3f}  {pct(iv, .5):10.3f}  {pct(iv, .99):10.3f}  '
              f'{max(iv) if iv else float("nan"):10.3f}  {std(iv):10.3f}  {parser.cks_by_type.get(typ, 0):9d}')

    # value changes
    out.p('')
    out.p('== value changes between consecutive frames of the same type ==')
    out.p('(raw integers compared; "identical run" = consecutive frames with the same raw value)')
    verdict = {}
    for typ in sorted(by):
        if typ not in FIELDS:
            continue
        frs = [pl for _, pl in by[typ] if pl is not None]
        for name, fmt, off, stxt, scale in FIELDS[typ]:
            vals = [struct.unpack_from(fmt, pl, off)[0] for pl in frs]
            if not vals:
                continue
            changes = sum(1 for k in range(1, len(vals)) if vals[k] != vals[k - 1])
            run = best = 1
            for k in range(1, len(vals)):
                run = run + 1 if vals[k] == vals[k - 1] else 1
                best = max(best, run)
            distinct = len(set(vals))
            out.p(f'0x{typ:02X} {name:<9} frames={len(vals):5d} changes={changes:5d} '
                  f'change_ratio={changes / max(1, len(vals) - 1):.3f} longest_identical_run={best:5d} '
                  f'distinct={distinct:4d} first_raw={vals[0]} last_raw={vals[-1]} min_raw={min(vals)} max_raw={max(vals)} '
                  f'scale[{stxt}] first={vals[0] * scale:.5f} last={vals[-1] * scale:.5f}')
            verdict[(typ, name)] = (changes, len(vals), best)
    out.p('')
    out.p('== judgement for update-rate vs report-rate ==')
    for typ, name in JUDGE:
        v = verdict.get((typ, name))
        if v is None:
            out.p(f'0x{typ:02X} {name}: no frames of this type')
        elif v[0] == 0:
            out.p(f'0x{typ:02X} {name}: 정지라 판단 불가 (값이 한 번도 안 바뀜, frames={v[1]})')
        else:
            out.p(f'0x{typ:02X} {name}: 값 변화 {v[0]}회 / {v[1] - 1}쌍, 최장 동일값 연속 {v[2]} frames '
                  f'(값이 바뀌는 센서 노이즈 기준 판단; 정지 중이면 노이즈가 MCU 갱신 주기를 반영하는지는 별도 해석 필요)')

    # encoders
    out.p('')
    out.p('== encoder 0x0D first / last raw values ==')
    enc = [pl for _, pl in by.get(0x0D, []) if pl is not None]
    if enc:
        f0 = struct.unpack('<4i', enc[0])
        f1 = struct.unpack('<4i', enc[-1])
        out.p(f'first: m1={f0[0]} m2={f0[1]} m3={f0[2]} m4={f0[3]}')
        out.p(f'last : m1={f1[0]} m2={f1[1]} m3={f1[2]} m4={f1[3]}')
        out.p(f'delta: {tuple(b - a_ for a_, b in zip(f0, f1))}')
    else:
        out.p('no 0x0D frames')

    # per-second counts
    out.p('')
    out.p('== frames per 1 s bucket (type: min..max over full buckets) ==')
    nb = int((t_end - t_start))
    for typ in sorted(by):
        buckets = [0] * nb
        for t, _ in by[typ]:
            k = int(t - t_start)
            if 0 <= k < nb:
                buckets[k] += 1
        if buckets:
            out.p(f'0x{typ:02X} min={min(buckets)} max={max(buckets)} mean={mean(buckets):.2f}')

    with open(csvp, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_mono_s', 't_rel_s', 'type_hex', 'payload_hex'])
        for t, typ, pl in parser.frames:
            w.writerow([f'{t:.6f}', f'{t - t_start:.6f}', f'0x{typ:02X}', pl.hex() if pl is not None else ''])
    out.p('')
    out.p(f'frames csv: {csvp}')
    out.p(f'raw output: {txt}')


if __name__ == '__main__':
    sys.exit(main())
