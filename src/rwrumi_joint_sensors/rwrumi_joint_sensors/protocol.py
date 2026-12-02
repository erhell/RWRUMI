"""Serial line protocol of the glove sensor hub (firmware/xiao_sensor_hub_multi_select, fw 1.1+).

Lines, 115200 baud, each ending in "*XX" = XOR of every character between '$' and '*':
  $DAT,<seq>,<t_us>,<rot_mask>,<n_frc>,<rot...>,<frc...>*XX
  $INFO,<board>,<adc_bits>,<rot_mask>,<n_frc>,<avg>,<hz>,<presc>,<samp>,<settle_us>,<streaming>,<fw>*XX
  $OK,<command>*XX    $ERR,<message>*XX
<rot_mask> is 4 hex digits, bit n set = mux channel Cn is in the line; the rotary values follow
in channel order, then <n_frc> force values. All values are raw 12-bit ADC readings.
"""
from dataclasses import dataclass, field

NUM_CHANNELS = 16
ADC_MAX = 4095


@dataclass
class DataLine:
    seq: int
    t_us: int
    rotary: dict = field(default_factory=dict)   # mux channel -> raw reading
    force: list = field(default_factory=list)    # raw readings, FORCE_PINS order


@dataclass
class InfoLine:
    fields: list

    @property
    def firmware(self):
        return self.fields[10] if len(self.fields) > 10 else None

    @property
    def rate_hz(self):
        try:
            return int(self.fields[5])
        except (IndexError, ValueError):
            return None


@dataclass
class ReplyLine:
    ok: bool
    text: str


def checksum(body: str) -> int:
    value = 0
    for ch in body:
        value ^= ord(ch)
    return value


def parse_line(line: str):
    """Returns a DataLine, InfoLine or ReplyLine, or None for anything malformed."""
    line = line.strip()
    if not line.startswith("$") or len(line) < 4 or line[-3] != "*":
        return None
    body = line[1:-3]
    try:
        if int(line[-2:], 16) != checksum(body):
            return None
    except ValueError:
        return None
    f = body.split(",")
    try:
        if f[0] == "DAT" and len(f) >= 5:
            mask, n_frc = int(f[3], 16), int(f[4])
            channels = [c for c in range(NUM_CHANNELS) if mask & (1 << c)]
            values = [int(v) for v in f[5:]]
            if len(values) != len(channels) + n_frc:
                return None
            return DataLine(int(f[1]), int(f[2]), dict(zip(channels, values)), values[len(channels):])
        if f[0] == "INFO":
            return InfoLine(f[1:])
        if f[0] in ("OK", "ERR"):
            return ReplyLine(f[0] == "OK", ",".join(f[1:]))
    except ValueError:
        return None
    return None


def make_line(kind: str, *values) -> str:
    """Builds a checksummed line, e.g. make_line("DAT", 1, 2, "FFFF", 5, ...). Used by tests and demo."""
    body = ",".join([kind] + [str(v) for v in values])
    return f"${body}*{checksum(body):02X}"
