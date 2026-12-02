#!/usr/bin/env python3
"""mbp_tune: set up, measure, auto-tune and check the wheel speed controllers of an MBP bridge robot
(MoSH-B firmware v2 / MBP v1: Arduino Nano + L298N, two wheels with quadrature encoders).

Talks to the Nano directly over serial, so ROS must NOT be running (only one program can use the port).
Put the robot on a box, wheels free, motor power on.

  python3 mbp_tune.py bench               # guided: check motor/encoder directions, measure CPR (for config.h)
  python3 mbp_tune.py autotune            # identify + adjust gains until the scorecard passes 3x, save to EEPROM
  python3 mbp_tune.py identify            # open-loop: deadband, feed-forward curve, motor model -> suggested gains
  python3 mbp_tune.py steps               # closed-loop test suite -> PASS/FAIL scorecard + advice
  python3 mbp_tune.py live                # square-wave target, type gains while watching PlotJuggler
  python3 mbp_tune.py show                # gains in the Nano now
  python3 mbp_tune.py set --kp 6 --ki 40  # change gains AND save them in the Nano's EEPROM

Gains given to identify, steps or live (--kp, --ki, --kd, --kff, --min-pwm, --from-identify, --side) apply to that
run only: when the tool exits it puts back the gains the Nano had before. (Over USB the Nano also reboots when the
port opens and reloads its EEPROM gains; over the Raspberry Pi's UART nothing reboots it, so the tool must.)
set, 'save' inside live, and a passing autotune keep them (EEPROM).

The port: the Pi's UART (/dev/mosh_b_arduino, /dev/serial0, /dev/ttyAMA0) if present, else USB
(/dev/serial/by-id/..., /dev/ttyUSB0, /dev/ttyACM0). --port to choose.

Every run writes a folder in the tuning directory (CSV of every frame, PNG report, JSON summary): $MBP_TUNING_DIR if
set, else ~/moshb_ws/tuning if it exists (MoSH-B), else ./tuning next to where you run the command.
Add --udp 127.0.0.1:9870 to stream every frame to PlotJuggler (Streaming -> UDP Server, port 9870, JSON).

The pass/fail criteria are in CRITERIA below and explained in the PID tuning guide (MoSH-B:
~/mobile_ws/src/research/real_robot/pid_tuning_guide.pdf; the MBP bridge kit: docs/mbp_bridge_setup_guide.pdf).
"""
import argparse
import csv
import datetime as dt
import glob
import json
import math
import os
import socket
import sys
import threading
import time

import numpy as np
import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mbp_common as mbp  # noqa: E402

TUNING_DIR = (os.environ.get('MBP_TUNING_DIR')
              or (os.path.expanduser('~/moshb_ws/tuning') if os.path.isdir(os.path.expanduser('~/moshb_ws/tuning'))
                  else os.path.abspath('tuning')))
SIDES = ('left', 'right')

# ---------------------------------------------------------------- what "good enough" means (on blocks)
CRITERIA = {
    'rise_s': 0.30,          # 10% -> 90% of a step, for steps of at least 1 rad/s
    'overshoot_pct': 10.0,   # beyond the target, as % of the step size
    'settle_s': 0.60,        # until the speed stays inside the band
    'band_pct': 5.0,         # settling band: +-5% of the target...
    'band_min': 0.25,        # ...but never narrower than 0.25 rad/s (the measurement is quantised)
    'ss_err_pct': 3.0,       # mean error over the last 0.5 s of a step...
    'ss_err_min': 0.10,      # ...or 0.10 rad/s, whichever is larger
    'ripple_pct': 5.0,       # standard deviation over the last 0.5 s...
    'ripple_min': 0.20,      # ...or 0.20 rad/s, whichever is larger
    'low_err_pct': 10.0,     # at 10% of top speed: mean error
    'stall_s': 0.20,         # at low speed: longest time stopped while it should move
    'stop_s': 0.30,          # after a stop command: time until |speed| < 0.1 rad/s
    'creep_counts': 2,       # after stopping: counts moved in the last second
    'match_pct': 3.0,        # left vs right steady-state speed at the same target
    'sat_pct': 10.0,         # share of steady-state frames at full PWM (in the operating range)
}


# ================================================================ link to the Nano

UART_PORTS = ['/dev/mosh_b_arduino', '/dev/mbp_bridge', '/dev/serial0', '/dev/ttyAMA0']


def find_port():
    """The Nano's serial device. On the robot the Nano is wired to the Raspberry Pi's UART (GPIO14/15 through a level
    shifter): the udev names /dev/mosh_b_arduino or /dev/mbp_bridge, else /dev/serial0 (-> ttyAMA0). On a laptop it
    is on USB: a /dev/serial/by-id path (stable across replugging), else /dev/ttyUSB0 or /dev/ttyACM0."""
    ports = UART_PORTS + sorted(glob.glob('/dev/serial/by-id/*')) + ['/dev/ttyUSB0', '/dev/ttyACM0']
    return next((p for p in ports if os.path.exists(p)), '/dev/ttyUSB0')


class Nano:
    """Owns the serial port. A reader thread turns $S and $D lines into frames; a sender thread repeats the
    current command at 25 Hz so the 300 ms watchdog never fires while we want motion."""

    def __init__(self, port, baud=115200, udp=None):
        self.ser = serial.Serial(port, baud, timeout=0.01)
        self.asm = mbp.LineAssembler()
        self.lock = threading.Lock()
        self.frames = []            # dicts, one per $S, with the matching $D fields merged in
        self.recording = False
        self.replies = []           # $I, $A, $K messages
        self.last = None
        self.cmd = ('M', 0.0, 0.0)  # what the sender thread repeats: ('M', rad/s, rad/s) or ('O', pwm, pwm)
        self.seq = 0
        self.running = True
        self.t0 = None
        self.udp = None
        if udp:
            host, port_s = udp.split(':')
            self.udp = (socket.socket(socket.AF_INET, socket.SOCK_DGRAM), (host, int(port_s)))
        self.bad = 0
        threading.Thread(target=self._reader, daemon=True).start()
        self.info = self._handshake()
        self._send('T', 0)          # a crashed run may have left the tuning stream on (no reboot over a UART)
        # Remember the gains in use now, to put them back at close() unless this run saves new ones.
        self.gains_dirty = False
        try:
            self.gains_at_open = self.get_gains()
        except SystemExit:
            self.gains_at_open = None
        threading.Thread(target=self._sender, daemon=True).start()

    def _send(self, type_, *fields):
        self.ser.write(mbp.encode(type_, *fields).encode())

    def _handshake(self):
        t = time.monotonic()
        while time.monotonic() - t < 4.0:
            self._send('H')
            end = time.monotonic() + 0.25
            while time.monotonic() < end:
                with self.lock:
                    for r in self.replies:
                        if r['type'] == 'I':
                            self.replies.remove(r)
                            return r
                time.sleep(0.01)
        raise SystemExit('No $I from the Nano. Is firmware v2 flashed, the port right, and ROS not using it?')

    def _reader(self):
        while self.running:
            try:
                data = self.ser.read(512)
            except serial.SerialException:
                break
            for raw in self.asm.feed(data):
                if raw is None:
                    continue
                m, err = mbp.parse(raw)
                if err:
                    if err != 'no_start':
                        self.bad += 1
                    continue
                if m['type'] == 'S':
                    if self.t0 is None:
                        self.t0 = m['t_us']
                    f = {'t': mbp.dt_us(self.t0, m['t_us']) / 1e6, 'seq': m['seq'],
                         'enc_l': m['enc_l'], 'enc_r': m['enc_r'],
                         'speed_l': m['vel_l'] / 1000, 'speed_r': m['vel_r'] / 1000, 'flags': m['flags']}
                    with self.lock:
                        self.last = f
                        if self.recording:
                            self.frames.append(f)
                elif m['type'] == 'D':
                    with self.lock:
                        f = self.last
                        if f and f['seq'] == m['seq']:
                            f.update({'tgt_l': m['tgt_l'] / 1000, 'tgt_r': m['tgt_r'] / 1000,
                                      'pwm_l': m['pwm_l'], 'pwm_r': m['pwm_r'],
                                      'i_l': m['i_l'] / 10, 'i_r': m['i_r'] / 10})
                            self._stream(f)
                else:
                    with self.lock:
                        self.replies.append(m)

    def _stream(self, f):
        if not self.udp:
            return
        msg = {'t': f['t']}
        for s, k in (('left', 'l'), ('right', 'r')):
            msg[s] = {'target': f.get('tgt_' + k, 0), 'speed': f['speed_' + k], 'pwm': f.get('pwm_' + k, 0),
                      'iterm': f.get('i_' + k, 0), 'error': f.get('tgt_' + k, 0) - f['speed_' + k]}
        try:
            self.udp[0].sendto(json.dumps(msg).encode(), self.udp[1])
        except OSError:
            pass

    def _sender(self):
        while self.running:
            kind, a, b = self.cmd
            self.seq = (self.seq + 1) % 65536
            if kind == 'M':
                self._send('M', self.seq, int(round(a * 1000)), int(round(b * 1000)))
            else:
                self._send('O', self.seq, int(a), int(b))
            time.sleep(0.04)

    def wait_reply(self, type_, timeout=1.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                for r in self.replies:
                    if r['type'] == type_:
                        self.replies.remove(r)
                        return r
            time.sleep(0.01)
        return None

    # ---- commands
    def speeds(self, left, right):
        self.cmd = ('M', float(left), float(right))

    def pwm(self, left, right):
        self.cmd = ('O', int(left), int(right))

    def stop(self):
        self.cmd = ('M', 0.0, 0.0)

    def tuning(self, on):
        self._send('T', 1 if on else 0)

    def get_gains(self):
        out = {}
        for i, s in enumerate(SIDES):
            self._send('G', i)
            r = self.wait_reply('K')
            if not r:
                raise SystemExit('No $K reply to $G.')
            out[s] = {'kp': r['kp_milli'] / 1000, 'ki': r['ki_milli'] / 1000, 'kd': r['kd_milli'] / 1000,
                      'kff': r['kff_milli'] / 1000, 'kff2': r['kff2_milli'] / 1000, 'min_pwm': r['min_pwm']}
        return out

    def set_gains(self, side, g):
        idx = {'left': 0, 'right': 1, 'both': 2}[side]
        self._send('P', idx, round(g['kp'] * 1000), round(g['ki'] * 1000), round(g['kd'] * 1000),
                   round(g['kff'] * 1000), round(g.get('kff2', 0) * 1000), int(g['min_pwm']))
        self.gains_dirty = True
        if not self.wait_reply('A'):
            raise SystemExit('No $A reply to $P.')

    def save(self):
        self._send('W')
        ok = self.wait_reply('A') is not None
        if ok:
            self.gains_dirty = False      # the EEPROM now holds what is in use: nothing to put back
        return ok

    def start_recording(self):
        with self.lock:
            self.frames = []
            self.recording = True

    def stop_recording(self):
        with self.lock:
            self.recording = False
            return list(self.frames)

    def close(self):
        self.stop()
        time.sleep(0.1)
        if self.gains_dirty and self.gains_at_open:
            try:
                for s in SIDES:
                    self.set_gains(s, self.gains_at_open[s])
                self.gains_dirty = False
                print('Put back the gains the Nano had before this run (this run\'s gains were not saved).')
            except SystemExit:
                print('WARNING: could not put back the previous gains: power-cycle the Nano to reload its EEPROM gains.')
        self.running = False
        self._send('T', 0)
        self._send('X')
        time.sleep(0.05)
        self.ser.close()


def run_profile(nano, profile):
    """profile: list of (seconds, kind, left, right). Returns the recorded frames and the segment boundaries."""
    nano.tuning(True)
    time.sleep(0.2)
    nano.start_recording()
    marks = []
    t_rec = None
    for dur, kind, a, b in profile:
        while nano.last is None:
            time.sleep(0.01)
        marks.append((nano.last['t'], kind, a, b))
        if kind == 'M':
            nano.speeds(a, b)
        elif kind == 'O':
            nano.pwm(a, b)
        elif kind == 'RAMP':                       # a = (from, to), linear over dur, both wheels
            lo, hi = a
            t_start = time.monotonic()
            while time.monotonic() - t_start < dur:
                x = lo + (hi - lo) * (time.monotonic() - t_start) / dur
                nano.speeds(x, x)
                time.sleep(0.02)
            continue
        time.sleep(dur)
    frames = nano.stop_recording()
    nano.stop()
    return frames, marks


def outdir(kind):
    d = os.path.join(TUNING_DIR, dt.datetime.now().strftime('%Y%m%d_%H%M%S') + '_' + kind)
    os.makedirs(d, exist_ok=True)
    return d


def write_csv(path, frames):
    keys = ['t', 'seq', 'enc_l', 'enc_r', 'speed_l', 'speed_r', 'tgt_l', 'tgt_r', 'pwm_l', 'pwm_r', 'i_l', 'i_r', 'flags']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, keys, extrasaction='ignore')
        w.writeheader()
        w.writerows(frames)


def arr(frames, key):
    return np.array([f.get(key, np.nan) for f in frames], dtype=float)


def check_speed_chain(frames, cpr):
    """Compare the speed the firmware reports (what its PID controls) with speed computed here from the raw
    counts and the Nano's timestamps. They must agree: on 1 Dec 2026 a firmware bug made them differ by 4/3,
    so every 'good' step response was really 25% slow. Returns {side: ratio}, and prints a warning."""
    t = arr(frames, 't')
    out = {}
    for s, k, c in (('left', 'l', cpr[0]), ('right', 'r', cpr[1])):
        enc, sp = arr(frames, 'enc_' + k), arr(frames, 'speed_' + k)
        ratios = []
        for i in range(3, len(t) - 3):
            dt = t[i + 3] - t[i - 3]
            if dt <= 0:
                continue
            ref = (enc[i + 3] - enc[i - 3]) * 2 * math.pi / c / dt
            steady = abs(sp[i + 3] - sp[i - 3]) < 0.05 * max(abs(ref), 1e-9)
            if abs(ref) > 1.0 and steady:
                ratios.append(sp[i] / ref)
        out[s] = float(np.median(ratios)) if ratios else float('nan')
    bad = {s: r for s, r in out.items() if r == r and abs(r - 1) > 0.03}
    msg = '  '.join(f'{s} {r:.3f}' for s, r in out.items())
    print(f'Speed measurement check (firmware speed / speed from counts, should be 1.00): {msg}'
          + ('' if not bad else '   <-- MISMATCH: fix the firmware speed calculation before tuning!'))
    return out


# ================================================================ identify

def identify(nano, args):
    """Open loop. (1) PWM staircase up and down, both directions: the steady speed at each PWM gives the
    feed-forward line PWM = min_pwm + kff * speed and the deadband. (2) PWM steps: the speed's response gives a
    first-order-plus-dead-time model (K, tau, theta), from which SIMC rules give starting PI gains."""
    step_s = args.id_hold
    levels = list(range(0, 256, 15)) + [255]
    up = sorted(set(levels))
    profile = []
    for sign in (1, -1):
        for p in up:
            profile.append((step_s, 'O', sign * p, sign * p))
        for p in reversed(up):
            profile.append((step_s, 'O', sign * p, sign * p))
        profile.append((1.0, 'O', 0, 0))
    # open-loop steps around the middle of the range, for the dynamic model
    p_lo, p_hi = 110, 200
    for _ in range(2):
        profile += [(1.5, 'O', p_lo, p_lo), (1.5, 'O', p_hi, p_hi)]
    profile += [(1.5, 'O', p_lo, p_lo), (1.0, 'O', 0, 0)]
    print(f'Open-loop identification: {len(profile)} segments, about {sum(p[0] for p in profile):.0f} s. Wheels will spin both ways.')
    frames, marks = run_profile(nano, profile)
    d = outdir('identify')
    write_csv(os.path.join(d, 'data.csv'), frames)
    chain = check_speed_chain(frames, (nano.info['cpr_l'], nano.info['cpr_r']))
    t = arr(frames, 't')
    result = {}
    for s, k in (('left', 'l'), ('right', 'r')):
        sp = arr(frames, 'speed_' + k)
        # steady speed of each staircase segment: mean over its second half
        pts = []
        for i, (t0, kind, a, b) in enumerate(marks):
            t1 = marks[i + 1][0] if i + 1 < len(marks) else t[-1]
            if kind != 'O' or t1 - t0 < 0.8 * step_s:
                continue
            sel = (t >= t0 + (t1 - t0) / 2) & (t < t1)
            if sel.sum() < 3:
                continue
            pts.append((a if k == 'l' else b, float(np.mean(sp[sel])), i))
        stair = [p for p in pts if marks[p[2]][0] < marks[-(2 * 2 + 2)][0]]   # exclude the dynamic-step segments
        moving = [(p, w) for p, w, _ in stair if abs(w) > 0.3 and abs(p) < 250]
        start_pwm = {}
        stop_pwm = {}
        for sign in (1, -1):
            seq = [(p, w) for p, w, _ in stair if p * sign > 0]
            half = len(seq) // 2
            rising, falling = seq[:half], seq[half:]
            start_pwm[sign] = next((abs(p) for p, w in rising if abs(w) > 0.3), None)
            mv = [abs(p) for p, w in falling if abs(w) > 0.3]
            stop_pwm[sign] = min(mv) if mv else None
        # feed-forward line through the moving points: |PWM| = min_pwm + kff * |speed|
        P = np.array([abs(p) for p, w in moving], dtype=float)
        Wv = np.array([abs(w) for p, w in moving], dtype=float)
        if len(P) >= 4:
            # Static map PWM(speed) = min_pwm + kff*speed + kff2*speed^2: on these motors the curve bends (a straight
            # line was off by up to 25 PWM, the quadratic by about 5). min_pwm is a physical push (static friction),
            # so it is held between 0 and the PWM at which the wheel still turns; kff2 may not be negative.
            stops = [v for v in stop_pwm.values() if v]
            hi = float(min(stops)) if stops else 255.0
            kff2, kff, min_pwm = np.polyfit(Wv, P, 2)
            if not 0 <= min_pwm <= hi or kff2 < 0:
                min_pwm = min(max(min_pwm, 0.0), hi)
                A = np.column_stack([Wv, Wv * Wv])
                kff, kff2 = np.linalg.lstsq(A, P - min_pwm, rcond=None)[0]
                if kff2 < 0:
                    kff2 = 0.0
                    kff = float(np.sum((P - min_pwm) * Wv) / np.sum(Wv * Wv))
            ff_err = float(np.max(np.abs(P - (min_pwm + kff * Wv + kff2 * Wv * Wv))))
        else:
            kff = kff2 = min_pwm = ff_err = float('nan')
        top = max((abs(w) for p, w, _ in stair if abs(p) >= 250), default=float('nan'))
        # dynamic model from the open-loop steps p_lo <-> p_hi
        fits = []
        for i, (t0, kind, a, b) in enumerate(marks):
            if kind != 'O' or i == 0:
                continue
            prev = marks[i - 1]
            pa, pb = (prev[2], a) if k == 'l' else (prev[3], b)
            if {pa, pb} != {p_lo, p_hi}:
                continue
            t1 = marks[i + 1][0] if i + 1 < len(marks) else t[-1]
            sel = (t >= t0) & (t < t1)
            pre = (t >= t0 - 0.5) & (t < t0)
            if sel.sum() < 20 or pre.sum() < 5:
                continue
            ts, ws = t[sel] - t0, sp[sel]
            w0, w1 = float(np.mean(sp[pre])), float(np.mean(ws[-15:]))
            dw = w1 - w0
            if abs(dw) < 0.5:
                continue
            y = (ws - w0) / dw
            t28 = float(np.interp(0.283, np.maximum.accumulate(y), ts))
            t63 = float(np.interp(0.632, np.maximum.accumulate(y), ts))
            tau = 1.5 * (t63 - t28)
            theta = max(0.0, t63 - tau)
            fits.append({'K': dw / (pb - pa), 'tau': tau, 'theta': theta, 'dw': dw})
        K = float(np.median([f['K'] for f in fits])) if fits else float('nan')
        tau = float(np.median([f['tau'] for f in fits])) if fits else float('nan')
        theta = float(np.median([f['theta'] for f in fits])) if fits else float('nan')
        theta_eff = max(theta, 0.04)   # never below the 20 ms frame + 20 ms window lag
        sugg = {}
        for name, tc in (('tight', theta_eff), ('recommended', 2 * theta_eff), ('soft', max(tau, 2 * theta_eff))):
            kc = (1 / K) * tau / (tc + theta_eff) if K == K and K else float('nan')
            ti = min(tau, 4 * (tc + theta_eff)) if tau == tau else float('nan')
            sugg[name] = {'kp': round(kc, 2), 'ki': round(kc / ti, 1) if ti else float('nan'),
                          'kd': 0.0, 'kff': round(float(kff), 3), 'kff2': round(float(kff2), 3),
                          'min_pwm': int(round(float(min_pwm)))}
        result[s] = {'start_pwm': start_pwm, 'stop_pwm': stop_pwm, 'kff': float(kff), 'kff2': float(kff2),
                     'min_pwm': float(min_pwm),
                     'ff_max_err_pwm': ff_err,
                     'top_speed': top, 'K_rad_s_per_pwm': K, 'tau_s': tau, 'theta_s': theta, 'fits': fits,
                     'suggested': sugg, 'stair': [(p, w) for p, w, _ in stair]}
    problems = validate_identify(result)
    summary = {'kind': 'identify', 'when': dt.datetime.now().isoformat(timespec='seconds'), 'result': result,
               'problems': problems,
               'speed_chain_ratio': chain,
               'cpr': [nano.info['cpr_l'], nano.info['cpr_r']], 'pid_rate': nano.info['pid_rate']}
    json.dump(summary, open(os.path.join(d, 'summary.json'), 'w'), indent=1, default=str)
    plot_identify(d, frames, result)
    print(f'\nResults (folder {d}):')
    for s in SIDES:
        r = result[s]
        print(f'  {s:5s}: starts moving at PWM {r["start_pwm"][1]}/{r["start_pwm"][-1]} (fwd/back), keeps moving down to '
              f'{r["stop_pwm"][1]}/{r["stop_pwm"][-1]}; feed-forward PWM = {r["min_pwm"]:.0f} + {r["kff"]:.2f} w + {r["kff2"]:.3f} w^2 '
              f'(off by up to {r["ff_max_err_pwm"]:.0f} PWM somewhere); '
              f'top speed {r["top_speed"]:.2f} rad/s; model K {r["K_rad_s_per_pwm"]:.4f} rad/s per PWM, '
              f'tau {r["tau_s"] * 1000:.0f} ms, dead time {r["theta_s"] * 1000:.0f} ms')
    print('\nSuggested gains (SIMC rules on the fitted model; feed-forward from the staircase):')
    for name in ('tight', 'recommended', 'soft'):
        print(f'  {name:12s} ' + '   '.join(f'{s}: ' + ' '.join(f'{k} {v}' for k, v in result[s]['suggested'][name].items())
                                          for s in SIDES))
    if problems:
        print('\nTHIS MEASUREMENT IS NOT USABLE (do not use its gains):')
        for pr in problems:
            print('  - ' + pr)
        print('Usual cause: a battery running flat during the run, or a wheel rubbing / an encoder slipping. Fix, rerun.')
        return summary
    print('\nNext: run the step suite with these:  python3 mbp_tune.py steps --from-identify recommended')
    print('Keep them (EEPROM) once they pass:     python3 mbp_tune.py set --from-identify recommended')
    return summary


def validate_identify(result):
    """Reasons the identification cannot be trusted (empty list = fine). A flat battery during the run made the
    fit nonsense on 1 Dec 2026 (negative gains, feed-forward off by 159 PWM): never tune from such a result."""
    out = []
    for s in SIDES:
        r = result[s]
        nums = [r['K_rad_s_per_pwm'], r['tau_s'], r['kff'], r['top_speed']]
        if any(not (v == v) for v in nums):
            out.append(f'{s}: the model fit failed (missing values)')
            continue
        if r['K_rad_s_per_pwm'] <= 0 or r['tau_s'] <= 0 or r['kff'] <= 0:
            out.append(f'{s}: impossible motor model (K {r["K_rad_s_per_pwm"]:.4f}, tau {r["tau_s"]:.3f} s, kff {r["kff"]:.2f})')
        if r['top_speed'] < 1.0:
            out.append(f'{s}: top speed only {r["top_speed"]:.2f} rad/s: motor power off, or the encoder not counting?')
        if r.get('ff_max_err_pwm', 0) > 40:
            out.append(f'{s}: the speed-for-PWM curve is inconsistent (feed-forward off by up to {r["ff_max_err_pwm"]:.0f} PWM): '
                       f'the motor changed during the measurement')
        for name, g in r['suggested'].items():
            if not (g['kp'] > 0 and g['ki'] > 0):
                out.append(f'{s}: suggested "{name}" gains are not positive (kp {g["kp"]}, ki {g["ki"]})')
                break
    lt, rt = result['left']['top_speed'], result['right']['top_speed']
    if lt == lt and rt == rt and min(lt, rt) > 0 and abs(lt - rt) / max(lt, rt) > 0.2:
        out.append(f'top speeds differ by more than 20% ({lt:.2f} vs {rt:.2f} rad/s): a wheel rubbing or a weak motor')
    return out


def plot_identify(d, frames, result):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(2, 2, figsize=(11, 7))
    t = arr(frames, 't')
    for j, (s, k) in enumerate((('left', 'l'), ('right', 'r'))):
        ax = axs[0, j]
        ax.plot(t, arr(frames, 'speed_' + k), lw=0.7, label='speed (rad/s)')
        ax2 = ax.twinx()
        ax2.plot(t, arr(frames, 'pwm_' + k), color='#b25e09', lw=0.7, label='PWM')
        ax.set_title(f'{s}: open-loop run'); ax.set_xlabel('time (s)'); ax.set_ylabel('rad/s'); ax2.set_ylabel('PWM')
        ax = axs[1, j]
        r = result[s]
        P = np.array([p for p, w in r['stair']]); Wv = np.array([w for p, w in r['stair']])
        ax.plot(Wv, P, 'o', ms=3, label='steady speed at each PWM')
        ws = np.linspace(0, np.nanmax(np.abs(Wv)) if len(Wv) else 1, 50)
        ff = r['min_pwm'] + r['kff'] * ws + r['kff2'] * ws * ws
        ax.plot(ws, ff, 'g-', lw=1, label=f'PWM = {r["min_pwm"]:.0f} + {r["kff"]:.2f} w + {r["kff2"]:.3f} w$^2$')
        ax.plot(-ws, -ff, 'g-', lw=1)
        ax.axhline(0, color='grey', lw=0.5); ax.axvline(0, color='grey', lw=0.5)
        ax.set_xlabel('steady speed (rad/s)'); ax.set_ylabel('PWM'); ax.set_title(f'{s}: static map (feed-forward line)')
        ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(d, 'report.png'), dpi=110); plt.close(fig)


# ================================================================ steps

OPERATING = 0.70   # the robot is commanded up to 70% of top speed (max_wheel_speed in the xacro): headroom
                   # for the PID. Steps above that test the motor's torque, not the tuning (1 Dec 2026).


def step_profile(top, hold):
    f = [0.2, 0.45, OPERATING, 0.45, -0.45, 0.1, 0.0]
    prof = [(1.0, 'M', 0.0, 0.0)]
    prof += [(hold, 'M', top * x, top * x) for x in f]
    prof += [(2.0, 'RAMP', (0.0, 0.55 * top), None), (1.0, 'M', 0.55 * top, 0.55 * top), (1.5, 'M', 0.0, 0.0)]
    return prof


def analyse_step(t, sp, pwm, enc, t0, t1, w_prev, target, top):
    sel = (t >= t0) & (t < t1)
    ts, ws = t[sel] - t0, sp[sel]
    tail = ts >= (t1 - t0) - 0.5
    out = {'from': round(w_prev, 3), 'target': round(target, 3)}
    final = float(np.mean(ws[tail])) if tail.any() else float('nan')
    out['final'] = round(final, 3)
    step = target - w_prev
    if target == 0:
        below = np.where(np.abs(ws) < 0.1)[0]
        out['stop_s'] = round(float(ts[below[0]]), 3) if len(below) else float('inf')
        e_sel = sel & (t >= t1 - 1.0)
        out['creep_counts'] = int(np.nanmax(enc[e_sel]) - np.nanmin(enc[e_sel])) if e_sel.any() else 0
        return out
    out['ss_err'] = round(abs(final - target), 3)
    out['ss_err_pct'] = round(100 * abs(final - target) / abs(target), 2)
    out['ripple'] = round(float(np.std(ws[tail])), 3)
    out['ripple_pct'] = round(100 * out['ripple'] / abs(target), 2)
    if abs(target) <= 0.15 * top:                                   # low speed
        zero = np.abs(ws) < 0.05
        run, best = 0, 0
        for z in zero:
            run = run + 1 if z else 0
            best = max(best, run)
        out['stall_s'] = round(best * (ts[1] - ts[0] if len(ts) > 1 else 0.02), 3)
        out['low_err_pct'] = out['ss_err_pct']
    if abs(step) >= 1.0:
        y = (ws - w_prev) / step
        ymax = np.maximum.accumulate(y)
        t10 = float(np.interp(0.1, ymax, ts)) if ymax[-1] >= 0.1 else float('nan')
        t90 = float(np.interp(0.9, ymax, ts)) if ymax[-1] >= 0.9 else float('inf')
        out['rise_s'] = round(t90 - t10, 3)
        # Share of the rise spent at full PWM: if the motor was already at its limit, kp cannot make it faster.
        win = (ts >= (t10 if t10 == t10 else 0)) & (ts <= (t90 if t90 < float('inf') else ts[-1]))
        pw_sel = np.abs(pwm[sel][win]) >= 250
        out['rise_sat_pct'] = round(100 * float(np.mean(pw_sel)) if pw_sel.size else 0.0, 1)
        out['overshoot_pct'] = round(max(0.0, 100 * (float(np.max(y)) - 1)), 1)
        band = max(CRITERIA['band_pct'] / 100 * abs(target), CRITERIA['band_min'])
        outside = np.where(np.abs(ws - target) > band)[0]
        out['settle_s'] = round(float(ts[outside[-1]] + (ts[1] - ts[0])) if len(outside) else 0.0, 3)
    if abs(target) <= OPERATING * top + 1e-9:
        p_tail = np.abs(pwm[sel][tail]) >= 255
        out['sat_pct'] = round(100 * float(np.mean(p_tail)) if p_tail.size else 0.0, 1)
    return out


HEADROOM_PWM = 230     # holding the top test speed needs more PWM than this: battery too low to tune on
RISE_SAT_LIMIT = 30.0   # % of the rise at full PWM above which a slow rise is the motor's limit, not the tuning


def check(m):
    """[(name, value, limit text, ok, limit number)] for one step's metrics. Every limit is an upper limit."""
    rows = []
    C = CRITERIA

    def add(name, v, lim, ok, num=None):
        if num is None:
            num = float(str(lim).split()[-1])
        rows.append((name, v, lim, bool(ok), num))
    if 'rise_s' in m:
        limited = m.get('rise_sat_pct', 0) >= RISE_SAT_LIMIT
        # A slow rise with the PWM at full scale most of the time is the motor's limit: reported, not failed.
        add('rise 10-90% (s)', m['rise_s'], f"<= {C['rise_s']}" + (' LIMIT' if limited and m['rise_s'] > C['rise_s'] else ''),
            m['rise_s'] <= C['rise_s'] or limited, C['rise_s'])
        add('overshoot (%)', m['overshoot_pct'], f"<= {C['overshoot_pct']}", m['overshoot_pct'] <= C['overshoot_pct'])
        add('settling (s)', m['settle_s'], f"<= {C['settle_s']}", m['settle_s'] <= C['settle_s'])
    if 'ss_err' in m and 'low_err_pct' not in m:
        lim = max(C['ss_err_pct'] / 100 * abs(m['target']), C['ss_err_min'])
        add('steady error (rad/s)', m['ss_err'], f'<= {lim:.2f}', m['ss_err'] <= lim, lim)
        rlim = max(C['ripple_pct'] / 100 * abs(m['target']), C['ripple_min'])
        add('ripple std (rad/s)', m['ripple'], f'<= {rlim:.2f}', m['ripple'] <= rlim, rlim)
    if 'low_err_pct' in m:
        add('low-speed error (%)', m['low_err_pct'], f"<= {C['low_err_pct']}", m['low_err_pct'] <= C['low_err_pct'])
        add('longest stall (s)', m['stall_s'], f"<= {C['stall_s']}", m['stall_s'] <= C['stall_s'])
    if 'stop_s' in m:
        add('stop time (s)', m['stop_s'], f"<= {C['stop_s']}", m['stop_s'] <= C['stop_s'])
        add('creep (counts/s)', m['creep_counts'], f"<= {C['creep_counts']}", m['creep_counts'] <= C['creep_counts'])
    if 'sat_pct' in m:
        add('PWM saturated (%)', m['sat_pct'], f"<= {C['sat_pct']}", m['sat_pct'] <= C['sat_pct'])
    return rows


def advice(per_side, gains):
    tips = []
    for s in SIDES:
        steps = per_side[s]
        g = gains[s]
        big = [m for m in steps if 'rise_s' in m]
        ovs = [m['overshoot_pct'] for m in big]
        rises = [m['rise_s'] for m in big]
        errs = [m['ss_err_pct'] for m in steps if 'ss_err_pct' in m and 'low_err_pct' not in m]
        ripples = [m['ripple_pct'] for m in steps if 'ripple_pct' in m]
        lows = [m for m in steps if 'low_err_pct' in m]
        stops = [m for m in steps if 'stop_s' in m]
        if ovs and max(ovs) > CRITERIA['overshoot_pct']:
            tips.append(f'{s}: overshoot up to {max(ovs):.0f}%. Lower ki by about 30% first (now {g["ki"]}); if it persists, '
                        f'lower kp by 20% (now {g["kp"]}). If the overshoot comes in the first 0.1 s, kff is too high (now {g["kff"]}).')
        if rises and max(r for r in rises if r == r) > CRITERIA['rise_s']:
            tips.append(f'{s}: slow rise (worst {max(rises):.2f} s). Raise kff by 10% (now {g["kff"]}): the feed-forward '
                        f'should deliver ~90% of the PWM at once. Then raise kp by 20% (now {g["kp"]}).')
        if errs and max(errs) > CRITERIA['ss_err_pct']:
            tips.append(f'{s}: steady-state error up to {max(errs):.1f}%. Raise ki by 30% (now {g["ki"]}); the integral removes '
                        f'what the feed-forward line misses.')
        if ripples and max(ripples) > CRITERIA['ripple_pct']:
            tips.append(f'{s}: ripple up to {max(ripples):.1f}%. Lower kp by 25% (now {g["kp"]}): kp amplifies the measurement '
                        f'noise. If it oscillates at a steady frequency, lower ki too.')
        for m in lows:
            if m['low_err_pct'] > CRITERIA['low_err_pct'] or m['stall_s'] > CRITERIA['stall_s']:
                tips.append(f'{s}: low-speed trouble ({m["low_err_pct"]:.0f}% error, stall {m["stall_s"]:.2f} s). Raise min_pwm '
                            f'by 5 (now {g["min_pwm"]}) if it stalls; lower it by 5 if it surges.')
        for m in stops:
            if m['stop_s'] > CRITERIA['stop_s']:
                tips.append(f'{s}: slow stop ({m["stop_s"]:.2f} s). The firmware cuts PWM at a zero target, so this is coasting '
                            f'inertia: nothing to tune; note it.')
            if m['creep_counts'] > CRITERIA['creep_counts']:
                tips.append(f'{s}: creeps {m["creep_counts"]} counts/s when stopped: check the stop path in firmware.')
    return tips


def steps(nano, args, top=None, quiet=False):
    gains = nano.get_gains()
    top = top or args.top
    if not top:
        ids = sorted(glob.glob(os.path.join(TUNING_DIR, '*_identify', 'summary.json')))
        if ids:
            r = json.load(open(ids[-1]))['result']
            top = min(r['left']['top_speed'], r['right']['top_speed'])
            print(f'Top speed {top:.2f} rad/s from {os.path.dirname(ids[-1])}')
        else:
            raise SystemExit('Run identify first, or pass --top <rad/s> (the slower wheel\'s top speed).')
    prof = step_profile(top, args.hold)
    if not quiet:
        print(f'Closed-loop step suite: {len(prof)} segments, about {sum(p[0] for p in prof):.0f} s. Gains in use:')
        for s in SIDES:
            print(f'  {s:5s} ' + ' '.join(f'{k} {v}' for k, v in gains[s].items()))
    frames, marks = run_profile(nano, prof)
    d = outdir('steps')
    write_csv(os.path.join(d, 'data.csv'), frames)
    chain = check_speed_chain(frames, (nano.info['cpr_l'], nano.info['cpr_r']))
    t = arr(frames, 't')
    per_side = {s: [] for s in SIDES}
    for s, k in (('left', 'l'), ('right', 'r')):
        sp, pwm, enc = arr(frames, 'speed_' + k), arr(frames, 'pwm_' + k), arr(frames, 'enc_' + k)
        prev = 0.0
        for i, (t0, kind, a, b) in enumerate(marks):
            if kind != 'M' or i == 0:
                if kind == 'RAMP':
                    prev = 0.55 * top
                continue
            t1 = marks[i + 1][0] if i + 1 < len(marks) else t[-1]
            target = a if k == 'l' else b
            if target == prev and target != 0:
                continue                                    # the hold after the ramp
            m = analyse_step(t, sp, pwm, enc, t0, t1, prev, target, top)
            m['checks'] = check(m)
            per_side[s].append(m)
            prev = target
    # left/right match at the same target
    match = []
    for ml, mr in zip(per_side['left'], per_side['right']):
        if ml['target'] and 'final' in ml and abs(ml['target']) > 0.15 * top:
            pct = 100 * abs(ml['final'] - mr['final']) / abs(ml['target'])
            match.append((ml['target'], round(pct, 2), pct <= CRITERIA['match_pct']))
    ok = all(c[3] for s in SIDES for m in per_side[s] for c in m['checks']) and all(x[2] for x in match)
    tips = advice(per_side, gains)
    # Headroom: the PWM needed to hold the top test speed. Above ~230 of 255 the controller has little left to
    # accelerate with, so rise times near top speed grow (a sagging battery does this; measured 1 Dec 2026).
    hold_pwm = {}
    for s, k in (('left', 'l'), ('right', 'r')):
        tg, pw = arr(frames, 'tgt_' + k), arr(frames, 'pwm_' + k)
        sel = np.abs(tg - OPERATING * top) < 1e-3
        if sel.sum() > 25:
            hold = float(np.mean(np.abs(pw[sel][-25:])))
            hold_pwm[s] = round(hold, 1)
            if hold > HEADROOM_PWM:
                tips.insert(0, f'{s}: needs PWM {hold:.0f} of 255 to hold {OPERATING:.0%} of top speed: little headroom. Charge the battery '
                               f'(or re-run identify so top speed is current) before judging rise times near top speed.')
    summary = {'kind': 'steps', 'when': dt.datetime.now().isoformat(timespec='seconds'), 'gains': gains, 'top': top,
               'speed_chain_ratio': chain, 'hold_pwm': hold_pwm,
               'criteria': CRITERIA, 'per_side': per_side, 'match': match, 'pass': ok, 'advice': tips}
    json.dump(summary, open(os.path.join(d, 'summary.json'), 'w'), indent=1, default=str)
    plot_steps(d, frames, per_side, top, ok)
    summary['folder'] = d
    if quiet:
        return summary
    print(f'\nScorecard (folder {d}):')
    for s in SIDES:
        for m in per_side[s]:
            fails = [c for c in m['checks'] if not c[3]]
            head = f'  {s:5s} {m["from"]:6.2f} -> {m["target"]:6.2f} rad/s'
            body = '  '.join(f'{n} {v}{"" if c else "!"}' for n, v, _, c, *_ in m['checks'])
            print(f'{head}  {"PASS" if not fails else "FAIL"}  {body}')
    for tgt, pct, good in match:
        print(f'  left vs right at {tgt:.2f} rad/s: {pct:.1f}% apart (limit {CRITERIA["match_pct"]}%) {"PASS" if good else "FAIL"}')
    print(f'\nOVERALL: {"PASS - good enough. Keep these gains with: python3 mbp_tune.py set <the same gains>" if ok else "FAIL"}')
    if tips:
        print('\nAdvice (change one thing, then run steps again):')
        for tip in tips:
            print('  - ' + tip)
    return summary


def plot_steps(d, frames, per_side, top, ok):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t = arr(frames, 't')
    fig, axs = plt.subplots(3, 1, figsize=(12, 8.5), sharex=True)
    for ax, (s, k) in zip(axs[:2], (('left', 'l'), ('right', 'r'))):
        ax.plot(t, arr(frames, 'tgt_' + k), color='#b25e09', lw=1.2, label='target')
        ax.plot(t, arr(frames, 'speed_' + k), color='#1a7f37', lw=0.8, label='measured')
        ax.set_ylabel(f'{s} (rad/s)'); ax.legend(loc='upper right', fontsize=8); ax.grid(alpha=0.3)
    axs[2].plot(t, arr(frames, 'pwm_l'), lw=0.7, label='PWM left')
    axs[2].plot(t, arr(frames, 'pwm_r'), lw=0.7, label='PWM right')
    axs[2].plot(t, arr(frames, 'i_l'), lw=0.7, ls='--', label='integral left')
    axs[2].plot(t, arr(frames, 'i_r'), lw=0.7, ls='--', label='integral right')
    axs[2].set_ylabel('PWM'); axs[2].set_xlabel('time (s)'); axs[2].legend(loc='upper right', fontsize=8, ncol=4)
    axs[2].grid(alpha=0.3)
    fig.suptitle(f'Step suite: {"PASS" if ok else "FAIL"}  (top speed {top:.2f} rad/s)')
    fig.tight_layout(); fig.savefig(os.path.join(d, 'report.png'), dpi=110); plt.close(fig)


# ================================================================ bench (set-up, with a person watching)

def bench(nano, args):
    """Guided set-up: (1) spin each wheel briefly and ask which way it went -> MOTOR_INVERT / ENC_INVERT;
    (2) turn each wheel N times by hand -> CPR. Prints the lines to paste into config.h and the xacro."""
    print('\nBENCH SET-UP. Robot on a box, wheels free, motor power on. Answer the questions in this terminal.\n')
    out = {}
    lines = []

    def counts():
        time.sleep(0.15)
        f = nano.last
        return f['enc_l'], f['enc_r']

    print('1) DIRECTIONS. Each wheel spins on its own at a gentle PWM for 2 seconds.')
    for i, s in enumerate(SIDES):
        input(f'   Watch the {s.upper()} wheel and press Enter...')
        c0 = counts()
        nano.pwm(args.bench_pwm if i == 0 else 0, args.bench_pwm if i == 1 else 0)
        time.sleep(2.0)
        nano.stop()
        time.sleep(0.6)
        c1 = counts()
        moved = c1[i] - c0[i]
        other = c1[1 - i] - c0[1 - i]
        ans = ''
        while ans not in ('y', 'n'):
            ans = input(f'   Did the {s} wheel turn the way that rolls the robot FORWARD? [y/n] ').strip().lower()
        forward = ans == 'y'
        if abs(moved) < 20:
            print(f'   !! The {s} encoder counted only {moved}. Check its wiring, its pins in config.h, and that the '
                  f'motor really turned. Fix that before going on.')
            out[s] = {'error': 'encoder not counting', 'counts': moved}
            continue
        if abs(other) > 0.2 * abs(moved):
            print(f'   !! The OTHER encoder also counted ({other}): the two encoders may be swapped in config.h.')
        motor_inv = not forward                    # PWM + should roll forward
        motion_sign = 1 if forward else -1         # actual motion: + forward, - backward
        enc_inv = (moved > 0) != (motion_sign > 0)  # counts must go up when rolling forward
        out[s] = {'turned_forward': forward, 'counts': moved, 'toggle_motor_invert': motor_inv,
                  'toggle_enc_invert': enc_inv}
        msg = []
        if motor_inv:
            msg.append(f'flip {s.upper()}_MOTOR_INVERT (0 <-> 1)')
        if enc_inv:
            msg.append(f'flip {s.upper()}_ENC_INVERT (0 <-> 1)')
        print('   -> ' + (' and '.join(msg) if msg else f'{s} wheel OK: no change'))
        lines += [f'flip {m.split()[1]}' for m in msg]

    print(f'\n2) COUNTS PER REVOLUTION. Put a tape mark on each tyre (and one on the chassis next to it).')
    cpr = {}
    for i, s in enumerate(SIDES):
        vals = []
        for trial in range(args.trials):
            input(f'   {s.upper()} wheel, trial {trial + 1}/{args.trials}: line up the marks, then press Enter...')
            c0 = counts()
            input(f'   Now turn the {s} wheel by hand exactly {args.turns} full turns, in either direction, '
                  f'back to the mark. Press Enter when done...')
            c1 = counts()
            n = abs(c1[i] - c0[i]) / args.turns
            vals.append(n)
            print(f'      {abs(c1[i] - c0[i])} counts / {args.turns} turns = {n:.1f} counts per turn')
        cpr[s] = vals
        if len(vals) > 1 and (max(vals) - min(vals)) / max(vals) > 0.01:
            print(f'   !! The {s} trials differ by more than 1%: probably a miscounted turn. Repeat bench for this wheel.')
    c_l = int(round(float(np.median(cpr['left'])))) if cpr.get('left') else 0
    c_r = int(round(float(np.median(cpr['right'])))) if cpr.get('right') else 0
    if c_l and c_r and abs(c_l - c_r) / max(c_l, c_r) > 0.02:
        print(f'   Note: left and right differ by more than 2% ({c_l} vs {c_r}). Fine if the motors differ; '
              f'otherwise recheck.')
    print('\n' + '=' * 72)
    print('Paste into config.h (PART 1), then flash again:')
    print(f'  #define LEFT_ENC_CPR    {c_l}')
    print(f'  #define RIGHT_ENC_CPR   {c_r}')
    print(f'  #define CPR_MEASURED    1')
    for l in lines:
        print(f'  {l} in config.h')
    print('In your ros2_control xacro (real branch):')
    print(f'  <param name="cpr_left">{c_l}</param>')
    print(f'  <param name="cpr_right">{c_r}</param>')
    print('Then: python3 mbp_tune.py autotune')
    print('=' * 72)
    d = outdir('bench')
    json.dump({'kind': 'bench', 'when': dt.datetime.now().isoformat(timespec='seconds'), 'directions': out,
               'cpr_trials': cpr, 'cpr': [c_l, c_r]}, open(os.path.join(d, 'summary.json'), 'w'), indent=1)
    if nano.info['cpr_l'] != c_l or nano.info['cpr_r'] != c_r:
        print(f'(The firmware now says CPR {nano.info["cpr_l"]}/{nano.info["cpr_r"]}: reflash with the values above.)')


# ================================================================ autotune

FIXES = {   # check name prefix -> what autotune changes (first matching failure per wheel wins, in this order)
    'overshoot': 'kp x0.9, ki x0.85 (overshoot: push less, store less)',
    'ripple': 'kp x0.8 (ripple: kp amplifies measurement noise)',
    'rise': 'kp x1.15 (slow rise: push harder)',
    'settling': 'kp x1.1 (slow settling)',
    'steady error': 'ki x1.25 (steady error: integrate harder)',
    'low-speed error': 'ki x1.25 (low-speed error)',
    'longest stall': 'min_pwm +3 (stalls at crawl speed)',
}
NOT_FIXABLE = ('stop time', 'creep', 'PWM saturated')


def adjust(g, fails, g0, frozen_kp=False):
    """One rule-based change to one wheel's gains. Returns a description, or None if nothing fixable failed.
    fails: check names that failed. frozen_kp: this wheel's kp oscillated between too slow and overshoot."""
    for key in FIXES:
        if not any(f.startswith(key) for f in fails):
            continue
        if frozen_kp and key in ('rise', 'settling', 'ripple'):
            continue
        if key == 'overshoot':
            if frozen_kp:
                g['ki'] *= 0.85
            else:
                g['kp'] *= 0.9; g['ki'] *= 0.85
        elif key == 'ripple':
            g['kp'] *= 0.8
        elif key == 'rise':
            g['kp'] *= 1.15
        elif key == 'settling':
            g['kp'] *= 1.1
        elif key in ('steady error', 'low-speed error'):
            g['ki'] *= 1.25
        elif key == 'longest stall':
            g['min_pwm'] = min(255, int(g['min_pwm']) + 3)
        g['kp'] = round(min(max(g['kp'], 0.25 * g0['kp']), 3 * g0['kp']), 2)
        g['ki'] = round(min(max(g['ki'], 0.25 * g0['ki']), 3 * g0['ki']), 1)
        return FIXES[key] + (' [kp frozen]' if frozen_kp and key == 'overshoot' else '')
    return None


def run_checks(summ):
    """{(side, step, check name): (value, limit, ok)} for one step-suite run, plus the left/right match checks."""
    out = {}
    for s in SIDES:
        for i, m in enumerate(summ['per_side'][s]):
            for c in m['checks']:
                out[(s, i, c[0])] = (float(c[1]), float(c[4]), bool(c[3]))
    for i, (tgt, pct, good) in enumerate(summ['match']):
        out[('both', i, 'left/right match (%)')] = (float(pct), CRITERIA['match_pct'], bool(good))
    return out


def judge(runs):
    """Judge one gain set from one or more runs: the MEDIAN of each check's value against its limit, so one noisy
    run cannot fail (or pass) a gain set on its own. A check that passed by the motor-limit rule in most runs counts
    as passed. Returns (ok, fails {side: [names]}, severity, worst excess)."""
    per = [run_checks(r) for r in runs]
    keys = per[0].keys()
    fails = {s: [] for s in SIDES + ('both',)}
    severity, worst = 0.0, 0.0
    for k in keys:
        vals = [p[k][0] for p in per if k in p]
        oks = [p[k][2] for p in per if k in p]
        lim = per[0][k][1]
        med = float(np.median(vals))
        ok = med <= lim or sum(oks) > len(oks) / 2
        if not ok:
            fails[k[0]].append(k[2])
            excess = (med - lim) / lim if lim else 1.0
            severity += excess
            worst = max(worst, excess)
    return not any(fails.values()), fails, severity, worst


def autotune(nano, args):
    """identify -> start from the 'recommended' gains -> judge each gain set by the step suite (median of
    `confirm` runs when it is close) -> change one thing per wheel by the rules above -> save the first gain set
    that passes. Rise times the motor cannot beat (PWM saturated) and wheels whose kp oscillates are handled."""
    t_start = time.monotonic()
    print('AUTOTUNE 1/3: measuring the motors (identify, about 80 s)')
    ids = identify(nano, args)
    if ids.get('problems'):
        raise SystemExit('Autotune stopped: the motor measurement is not usable (see above). Nothing was changed.')
    chain = ids.get('speed_chain_ratio', {})
    if any(r == r and abs(r - 1) > 0.03 for r in chain.values()):
        raise SystemExit('The firmware\'s speed does not match the encoder counts (see the check above). Fix that first: '
                         'tuning on a wrong measurement gives wrong gains.')
    res = ids['result']
    top = min(res['left']['top_speed'], res['right']['top_speed'])
    if not top == top or top < 1.0:
        raise SystemExit(f'Top speed {top} rad/s is too low: are the motors powered and the encoders counting?')
    g0 = {s: dict(res[s]['suggested']['recommended']) for s in SIDES}
    gains = {s: dict(g0[s]) for s in SIDES}
    print(f'\nAUTOTUNE 2/3: step suite, each gain set judged on the median of up to {args.confirm} runs '
          f'(at most {args.max_iter} gain sets, ~20 s per run)')
    history, ok, n_runs = [], False, 0
    kp_moves = {s: [] for s in SIDES}       # +1 raised, -1 lowered: to spot oscillation
    for it in range(1, args.max_iter + 1):
        for s in SIDES:
            nano.set_gains(s, gains[s])
        runs = [steps(nano, args, top=top, quiet=True)]
        n_runs += 1
        hold = max(runs[-1].get('hold_pwm', {}).values() or [0])
        if hold > HEADROOM_PWM:
            print(f'  STOP: holding {OPERATING:.0%} of top speed now needs PWM {hold:.0f} of 255 (limit {HEADROOM_PWM}). The battery '
                  f'is too low to tune on: results would only chase the falling voltage. Charge it and run autotune again.')
            history.append({'set': it, 'runs': [os.path.basename(runs[-1]['folder'])], 'pass': False,
                            'gains': {s: dict(gains[s]) for s in SIDES}, 'fails': {'both': ['battery headroom']},
                            'severity': float('inf'), 'change': {}})
            break
        passed, fails, sev, worst = judge(runs)
        # Close (passed, or every failure within 15% of its limit): run it again and judge on the median.
        if passed or worst <= 0.15:
            while len(runs) < args.confirm:
                runs.append(steps(nano, args, top=top, quiet=True))
                n_runs += 1
            passed, fails, sev, worst = judge(runs)
        row = {'set': it, 'runs': [os.path.basename(r['folder']) for r in runs], 'pass': passed,
               'gains': {s: dict(gains[s]) for s in SIDES}, 'fails': fails, 'severity': round(sev, 3), 'change': {}}
        history.append(row)
        desc = '; '.join(f'{k} ' + ', '.join(sorted({f.split(" (")[0] for f in v})) for k, v in fails.items() if v)
        print(f'  set {it:2d} ({len(runs)} run{"s" if len(runs) > 1 else ""})  {"PASS" if passed else "FAIL"}  '
              + '   '.join(f'{s}: kp {gains[s]["kp"]} ki {gains[s]["ki"]} min {gains[s]["min_pwm"]}' for s in SIDES)
              + ('' if passed else f'   fails: {desc}  (excess {sev:.2f})'))
        if passed:
            ok = True
            break
        changed = False
        for s in SIDES:
            m = kp_moves[s]
            frozen = len(m) >= 3 and m[-1] != m[-2] and m[-2] != m[-3]      # +,-,+ or -,+,-
            before = gains[s]['kp']
            what = adjust(gains[s], fails[s], g0[s], frozen_kp=frozen)
            if what:
                row['change'][s] = what
                changed = True
                if gains[s]['kp'] != before:
                    m.append(1 if gains[s]['kp'] > before else -1)
        if fails['both'] and not changed:
            for s in SIDES:
                gains[s]['ki'] = round(gains[s]['ki'] * 1.2, 1)
            row['change']['both'] = 'ki x1.2 (left/right mismatch: the integral removes it)'
            changed = True
        if not changed:
            left = sorted({f.split(' (')[0] for v in fails.values() for f in v})
            print(f'  Only checks that gains cannot fix are failing ({", ".join(left)}). Stopping.')
            break
        for k, v in row['change'].items():
            print(f'           -> {k}: {v}')
    best = min(history, key=lambda r: (not r['pass'], r['severity']))
    final = gains if ok else best['gains']
    d = outdir('autotune')
    report = {'kind': 'autotune', 'when': dt.datetime.now().isoformat(timespec='seconds'), 'passed': ok,
              'confirm': args.confirm, 'identify_top_speed': top, 'start_gains': g0, 'final_gains': final,
              'best_set': best['set'], 'history': history, 'step_runs': n_runs,
              'minutes': round((time.monotonic() - t_start) / 60, 1)}
    json.dump(report, open(os.path.join(d, 'summary.json'), 'w'), indent=1, default=str)
    with open(os.path.join(d, 'report.md'), 'w') as f:
        f.write(f'# Autotune {report["when"]}: {"PASS" if ok else "did not pass"}\n\n')
        f.write(f'Top speed {top:.2f} rad/s; {len(history)} gain sets, {n_runs} step runs; {report["minutes"]} min. '
                f'Each set is judged on the median of its runs.\n\n')
        f.write('| Set | Runs | Result | Left kp / ki / min_pwm | Right kp / ki / min_pwm | Fails (median) | Excess | Change made |\n'
                '|---|---|---|---|---|---|---|---|\n')
        for r in history:
            gl, gr = r['gains']['left'], r['gains']['right']
            fl = '; '.join(f'{k}: ' + ', '.join(sorted({x.split(" (")[0] for x in v})) for k, v in r['fails'].items() if v)
            ch = '; '.join(f'{k}: {v}' for k, v in r['change'].items())
            f.write(f'| {r["set"]} | {len(r["runs"])} | {"PASS" if r["pass"] else "FAIL"} | {gl["kp"]} / {gl["ki"]} / {gl["min_pwm"]} | '
                    f'{gr["kp"]} / {gr["ki"]} / {gr["min_pwm"]} | {fl or "-"} | {r["severity"]} | {ch or "-"} |\n')
    print(f'\nAUTOTUNE 3/3: {"PASSED" if ok else "did not pass"} after {len(history)} gain sets, {n_runs} step runs '
          f'({report["minutes"]} min). Report: {d}/report.md')
    if ok and not args.no_save:
        for s in SIDES:
            nano.set_gains(s, final[s])
        print('Saved to the Nano\'s EEPROM.' if nano.save() else 'WARNING: no reply to $W; NOT saved.')
    elif ok:
        print('Not saved (--no-save). To keep them: python3 mbp_tune.py set ... with the gains below.')
    else:
        print(f'Nothing saved. The least-bad gain set was set {best["set"]} (excess {best["severity"]}). Typical reasons: '
              'a flat battery (charge it), a wheel rubbing, a loose encoder, or limits too strict for these motors '
              '(PID tuning guide, sections 3 and 5). To keep the least-bad set anyway: python3 mbp_tune.py set ...')
    for s in SIDES:
        print(f'  {s:5s} ' + ' '.join(f'{k} {v}' for k, v in final[s].items()))
    print(f'\nFor ROS (ros2_control xacro, real branch): <param name="max_wheel_speed">{OPERATING * top:.1f}</param>  '
          f'({OPERATING:.0%} of the measured top speed {top:.2f} rad/s).')
    print(f'diff_drive_controller limits: linear.x.max_velocity <= {OPERATING * top:.1f} x wheel_radius (m/s); '
          f'angular.z.max_velocity <= that / (wheel_separation / 2).')
    return report


# ================================================================ live

def live(nano, args):
    gains = nano.get_gains()
    state = {'lo': args.lo, 'hi': args.hi, 'period': args.period, 'side': 'both', 'run': True}
    nano.tuning(True)

    def wave():
        t0 = time.monotonic()
        while state['run']:
            phase = ((time.monotonic() - t0) % state['period']) < state['period'] / 2
            v = state['hi'] if phase else state['lo']
            nano.speeds(v, v)
            time.sleep(0.02)
    threading.Thread(target=wave, daemon=True).start()
    print(__doc__.split('\n')[0])
    print(f'Square wave {state["lo"]} <-> {state["hi"]} rad/s every {state["period"] / 2:g} s. Commands:')
    print('  kp 6 | ki 40 | kd 0 | kff 18 | kff2 1.5 | min 15   set a gain (on the selected side)')
    print('  side left|right|both   lo 2   hi 6   period 3   show   save   quit')
    if not nano.udp:
        print('  (start with --udp 127.0.0.1:9870 to watch it in PlotJuggler)')
    names = {'kp': 'kp', 'ki': 'ki', 'kd': 'kd', 'kff': 'kff', 'kff2': 'kff2', 'min': 'min_pwm'}
    try:
        while True:
            line = input('> ').strip().split()
            if not line:
                continue
            c = line[0]
            if c in ('quit', 'q', 'exit'):
                break
            if c == 'show':
                gains = nano.get_gains()
                for s in SIDES:
                    print(f'  {s:5s} ' + ' '.join(f'{k} {v}' for k, v in gains[s].items()))
                f = nano.last
                print(f'  now: speed {f["speed_l"]:.2f} / {f["speed_r"]:.2f} rad/s, PWM {f.get("pwm_l")} / {f.get("pwm_r")}')
            elif c == 'save':
                print('  saved to EEPROM' if nano.save() else '  no reply to $W')
            elif c == 'side' and len(line) > 1 and line[1] in ('left', 'right', 'both'):
                state['side'] = line[1]
            elif c in ('lo', 'hi', 'period') and len(line) > 1:
                state[c] = float(line[1])
            elif c in names and len(line) > 1:
                v = float(line[1])
                for s in (SIDES if state['side'] == 'both' else (state['side'],)):
                    gains[s][names[c]] = int(v) if c == 'min' else v
                    nano.set_gains(s, gains[s])
                print('  ' + '   '.join(f'{s}: ' + ' '.join(f'{k} {v}' for k, v in gains[s].items()) for s in SIDES))
            else:
                print('  ?')
    except (EOFError, KeyboardInterrupt):
        pass
    state['run'] = False
    time.sleep(0.05)


# ================================================================ main

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('command', choices=['bench', 'autotune', 'identify', 'steps', 'live', 'show', 'set'])
    ap.add_argument('--port', default=None, help='serial device (default: the Pi UART /dev/mosh_b_arduino or /dev/serial0 if present, '
                    'else the first /dev/serial/by-id path, else /dev/ttyUSB0)')
    ap.add_argument('--turns', type=int, default=10, help='bench: hand turns per CPR trial')
    ap.add_argument('--trials', type=int, default=2, help='bench: CPR trials per wheel')
    ap.add_argument('--bench-pwm', type=int, default=100, help='bench: PWM for the direction check')
    ap.add_argument('--max-iter', type=int, default=8, help='autotune: most gain sets to try')
    ap.add_argument('--confirm', type=int, default=3, help='autotune: runs per gain set when it is close (median of these)')
    ap.add_argument('--no-save', action='store_true', help='autotune: do not write the result to EEPROM')
    ap.add_argument('--udp', default=None, help='host:port for PlotJuggler, e.g. 127.0.0.1:9870')
    ap.add_argument('--yes', action='store_true', help='skip the "wheels off the ground?" question')
    ap.add_argument('--hold', type=float, default=1.5, help='steps: seconds per step')
    ap.add_argument('--id-hold', type=float, default=1.0, help='identify: seconds per PWM level of the staircase')
    ap.add_argument('--top', type=float, default=None, help='top speed for the step suite, rad/s (default: from identify)')
    ap.add_argument('--side', default='both', choices=['left', 'right', 'both'])
    for g in ('kp', 'ki', 'kd', 'kff', 'kff2'):
        ap.add_argument('--' + g, type=float)
    ap.add_argument('--min-pwm', type=int)
    ap.add_argument('--from-identify', choices=['tight', 'recommended', 'soft'], default=None,
                    help='apply each wheel\'s suggested gains from the latest identify run (then --kp etc. on top)')
    ap.add_argument('--lo', type=float, default=2.0, help='live: low target, rad/s')
    ap.add_argument('--hi', type=float, default=6.0, help='live: high target, rad/s')
    ap.add_argument('--period', type=float, default=3.0, help='live: square wave period, s')
    a = ap.parse_args()
    moves = a.command in ('identify', 'steps', 'live', 'autotune', 'bench')
    if moves and not a.yes:
        if input('The wheels will spin. Is the robot on a box with both wheels off the ground? [y/N] ').strip().lower() != 'y':
            return 1
    nano = Nano(a.port or find_port(), udp=a.udp)
    print(f'Nano: proto {nano.info["proto"]}, CPR {nano.info["cpr_l"]}/{nano.info["cpr_r"]}, {nano.info["pid_rate"]} Hz')
    try:
        given = any(getattr(a, k) is not None for k in ('kp', 'ki', 'kd', 'kff', 'kff2', 'min_pwm')) or a.from_identify
        if given:
            g = nano.get_gains()
            if a.from_identify:
                ids = sorted(glob.glob(os.path.join(TUNING_DIR, '*_identify', 'summary.json')))
                if not ids:
                    raise SystemExit('No identify run found in ' + TUNING_DIR)
                res = json.load(open(ids[-1]))['result']
                for s in SIDES:
                    g[s].update(res[s]['suggested'][a.from_identify])
                    nano.set_gains(s, g[s])
            for s in (SIDES if a.side == 'both' else (a.side,)):
                for k in ('kp', 'ki', 'kd', 'kff', 'kff2'):
                    if getattr(a, k) is not None:
                        g[s][k] = getattr(a, k)
                if a.min_pwm is not None:
                    g[s]['min_pwm'] = a.min_pwm
                nano.set_gains(s, g[s])
            if a.command != 'set':
                print('Gains for this run (not saved): ' + '   '.join(
                    f'{s}: ' + ' '.join(f'{k} {v}' for k, v in g[s].items()) for s in SIDES))
        if a.command == 'bench':
            bench(nano, a)
        elif a.command == 'autotune':
            autotune(nano, a)
        elif a.command == 'identify':
            identify(nano, a)
        elif a.command == 'steps':
            steps(nano, a)
        elif a.command == 'live':
            live(nano, a)
        elif a.command == 'show':
            g = nano.get_gains()
            for s in SIDES:
                print(f'  {s:5s} ' + ' '.join(f'{k} {v}' for k, v in g[s].items()))
        elif a.command == 'set':
            if not given:
                raise SystemExit('Give --from-identify or at least one of --kp --ki --kd --kff --min-pwm.')
            print('Saved to EEPROM:' if nano.save() else 'WARNING: no reply to $W; not saved:')
            g = nano.get_gains()
            for s in SIDES:
                print(f'  {s:5s} ' + ' '.join(f'{k} {v}' for k, v in g[s].items()))
    finally:
        nano.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
