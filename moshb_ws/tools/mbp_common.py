# Copy of ~/mobile_ws/src/research/real_robot/tools/mbp_common.py (keep the two identical).
"""MBP v1 (MoSH-B link protocol): the reference definitions used by the TOOLS in this folder.

This is test tooling, not the robot's code. The firmware (Arduino) and the hardware interface
(C++) are written from the specification in the Real Robot Implementation Handbook, section 3;
this module, the emulator and the checker follow the same specification so they can test them.

Line:   '$' BODY '*' HH '\\n'     BODY = TYPE [',' FIELD]*      HH = XOR of BODY bytes, 2 uppercase hex
        '\\r' anywhere is ignored. Lines longer than MAX_LINE bytes (including '$' and '\\n') are errors.
"""

MAX_LINE = 80
PROTO_VERSION = 1

# type: (field names, which fields may be negative)
TYPES = {
    'S': ['seq', 't_us', 'enc_l', 'enc_r', 'vel_l', 'vel_r', 'ack', 'flags'],   # Arduino -> PC, every frame
    'I': ['proto', 'cpr_l', 'cpr_r', 'pid_rate'],                              # Arduino -> PC, reply to H
    'A': ['what', 'arg'],                                                      # Arduino -> PC, ack of P / R / W
    'D': ['seq', 't_us', 'tgt_l', 'tgt_r', 'pwm_l', 'pwm_r', 'i_l', 'i_r'],    # Arduino -> PC, tuning stream (after $T,1)
    'K': ['side', 'kp_milli', 'ki_milli', 'kd_milli', 'kff_milli', 'kff2_milli', 'min_pwm'],  # reply to $G
    'M': ['seq', 'w_l', 'w_r'],                                                # PC -> Arduino, mrad/s targets
    'P': ['side', 'kp_milli', 'ki_milli', 'kd_milli', 'kff_milli', 'kff2_milli', 'min_pwm'],  # PC -> Arduino, x1000
    'O': ['seq', 'pwm_l', 'pwm_r'],                                            # PC -> Arduino, open-loop PWM (identification)
    'T': ['on'],                                                               # PC -> Arduino, tuning stream $D on/off
    'G': ['side'],                                                             # PC -> Arduino, get gains -> $K
    'W': [],                                                                   # PC -> Arduino, save gains to EEPROM -> $A,W,0
    'R': [],                                                                   # PC -> Arduino, reset encoders
    'H': [],                                                                   # PC -> Arduino, hello / start stream
    'X': [],                                                                   # PC -> Arduino, stop stream
}
TEXT_FIELDS = {('A', 'what')}       # the only non-integer field: a one-letter tag (P or R)

# Ranges: (min, max) per field. Integers outside them are errors.
U16, U32, I32 = (0, 65535), (0, 2**32 - 1), (-2**31, 2**31 - 1)
RANGES = {
    ('S', 'seq'): U16, ('S', 't_us'): U32, ('S', 'enc_l'): I32, ('S', 'enc_r'): I32,
    ('S', 'vel_l'): I32, ('S', 'vel_r'): I32, ('S', 'ack'): U16, ('S', 'flags'): (0, 255),
    ('I', 'proto'): (0, 255), ('I', 'cpr_l'): (1, 2**31 - 1), ('I', 'cpr_r'): (1, 2**31 - 1), ('I', 'pid_rate'): (1, 1000),
    ('A', 'arg'): (0, 255),
    ('M', 'seq'): U16, ('M', 'w_l'): I32, ('M', 'w_r'): I32,
    ('P', 'side'): (0, 2), ('P', 'kp_milli'): I32, ('P', 'ki_milli'): I32, ('P', 'kd_milli'): I32,
    ('P', 'kff_milli'): I32, ('P', 'kff2_milli'): I32, ('P', 'min_pwm'): (0, 255),
    ('K', 'side'): (0, 1), ('K', 'kp_milli'): I32, ('K', 'ki_milli'): I32, ('K', 'kd_milli'): I32,
    ('K', 'kff_milli'): I32, ('K', 'kff2_milli'): I32, ('K', 'min_pwm'): (0, 255),
    ('O', 'seq'): U16, ('O', 'pwm_l'): (-255, 255), ('O', 'pwm_r'): (-255, 255),
    ('T', 'on'): (0, 1), ('G', 'side'): (0, 1),
    ('D', 'seq'): U16, ('D', 't_us'): U32, ('D', 'tgt_l'): I32, ('D', 'tgt_r'): I32,
    ('D', 'pwm_l'): (-255, 255), ('D', 'pwm_r'): (-255, 255), ('D', 'i_l'): I32, ('D', 'i_r'): I32,
}

# Flag bits in $S
F_ENABLED = 1    # bit0: PID is driving the motors (a non-zero target is active)
F_WATCHDOG = 2   # bit1: motors were stopped by the watchdog; cleared by the next valid $M
F_BOOT = 4       # bit2: no valid $M since power-up/reset (counts started from 0); cleared by the first valid $M
F_RXERR = 8      # bit3: a command line was rejected since the previous $S
F_SAT = 16       # bit4: a wheel's PWM is saturated at MAX_PWM
FLAG_NAMES = {F_ENABLED: 'ENABLED', F_WATCHDOG: 'WATCHDOG', F_BOOT: 'BOOT', F_RXERR: 'RXERR', F_SAT: 'SAT'}

# Error codes a parser must report (the test vectors use these names)
ERRORS = ['no_start', 'no_star', 'bad_checksum_format', 'bad_checksum', 'unknown_type',
          'bad_field_count', 'bad_number', 'out_of_range', 'too_long']


def checksum(body: str) -> int:
    c = 0
    for ch in body.encode('ascii'):
        c ^= ch
    return c


def encode(type_: str, *fields) -> str:
    """'$S,1,2*HH\\n' from ('S', 1, 2)."""
    body = ','.join([type_] + [str(f) for f in fields])
    return f'${body}*{checksum(body):02X}\n'


def parse(line: str):
    """Parse one line (with or without the trailing newline). Returns (dict, None) or (None, error code).
    The dict has 'type' plus the named fields."""
    raw = line
    if len(raw.encode('ascii', 'replace')) > MAX_LINE:
        return None, 'too_long'
    s = raw.replace('\r', '').rstrip('\n')
    if not s.startswith('$'):
        return None, 'no_start'
    star = s.rfind('*')
    if star < 0:
        return None, 'no_star'
    body, hh = s[1:star], s[star + 1:]
    if len(hh) != 2 or any(c not in '0123456789ABCDEFabcdef' for c in hh):
        return None, 'bad_checksum_format'
    try:
        if int(hh, 16) != checksum(body):
            return None, 'bad_checksum'
    except UnicodeEncodeError:
        return None, 'bad_checksum'
    parts = body.split(',')
    t = parts[0]
    if t not in TYPES:
        return None, 'unknown_type'
    names = TYPES[t]
    if len(parts) - 1 != len(names):
        return None, 'bad_field_count'
    out = {'type': t}
    for name, txt in zip(names, parts[1:]):
        if (t, name) in TEXT_FIELDS:
            if len(txt) != 1 or not txt.isalpha():
                return None, 'bad_number'
            out[name] = txt
            continue
        if not txt or not (txt.isdigit() or (txt[0] == '-' and txt[1:].isdigit())):
            return None, 'bad_number'
        v = int(txt)
        lo, hi = RANGES.get((t, name), I32)
        if not lo <= v <= hi:
            return None, 'out_of_range'
        out[name] = v
    return out, None


class LineAssembler:
    """Turns arbitrary byte chunks into complete lines.
    - '\n' ends a line.
    - '$' always starts a new line: anything buffered before it is junk (noise, a half line from before a
      reset) and is dropped and counted in .junk. '$' never appears inside a valid line, so this resyncs.
    - Text lines without '$' (legacy replies such as 'OK') are passed through; the parser rejects them
      with no_start and the host ignores them.
    - A line that reaches MAX_LINE bytes without '\n' is dropped (returned as None)."""

    def __init__(self):
        self.buf = bytearray()
        self.overflow = False
        self.junk = 0

    def feed(self, data: bytes):
        lines = []
        for b in data:
            if b == 0x24:                      # '$' starts a fresh line
                if self.buf or self.overflow:
                    self.junk += 1
                self.buf.clear()
                self.overflow = False
                self.buf.append(b)
            elif b == 0x0A:                    # '\n' ends a line
                if self.overflow:
                    lines.append(None)         # None = a line that was too long and was dropped
                elif self.buf:
                    lines.append(self.buf.decode('ascii', 'replace'))
                self.buf.clear()
                self.overflow = False
            elif not self.overflow:
                self.buf.append(b)
                if len(self.buf) >= MAX_LINE:  # longest legal line is MAX_LINE bytes including '\n'
                    self.overflow = True
                    self.buf.clear()
        return lines


def seq_gap(prev: int, cur: int) -> int:
    """Lines lost between two consecutive received seq numbers (uint16, wraps)."""
    return (cur - prev - 1) % 65536


def dt_us(prev: int, cur: int) -> int:
    """Microseconds between two t_us stamps (uint32, wraps every 71.6 minutes)."""
    return (cur - prev) % 2**32


def flags_str(f: int) -> str:
    return '|'.join(n for b, n in FLAG_NAMES.items() if f & b) or '-'
