"""Connection to the glove sensor hub: the real XIAO over USB serial, or a demo source."""
import math
import time

from rwrumi_joint_sensors.protocol import ADC_MAX, NUM_CHANNELS, DataLine, parse_line

SEEED_USB_VID = 0x2886   # Seeed Studio (XIAO)
BAUD = 115200


class HubError(Exception):
    pass


def find_port() -> str:
    import serial.tools.list_ports

    ports = list(serial.tools.list_ports.comports())
    xiao = [p.device for p in ports if p.vid == SEEED_USB_VID]
    if len(xiao) == 1:
        return xiao[0]
    names = ", ".join(f"{p.device} (vid {p.vid:#06x})" if p.vid else p.device for p in ports) or "none"
    if not xiao:
        raise HubError(f"no XIAO (USB vendor {SEEED_USB_VID:#06x}) found; ports: {names}")
    raise HubError(f"several XIAOs found ({', '.join(xiao)}); set the 'port' parameter")


class SerialHub:
    """Reads parsed lines from the XIAO. It is told to read every sensor and to stream."""

    def __init__(self, port: str | None = None):
        import serial

        self.port = port or find_port()
        try:
            # pyserial raises DTR on open, which the XIAO needs before it streams.
            self.ser = serial.Serial(self.port, BAUD, timeout=0.05)
        except serial.SerialException as e:
            raise HubError(f"cannot open {self.port}: {e}") from e
        self._buf = b""
        for cmd in ("CH ALL", "FRC 5", "START", "INFO"):
            self.send(cmd)

    def send(self, cmd: str) -> None:
        self.ser.write((cmd + "\n").encode())

    def read(self) -> list:
        """Parsed lines that arrived since the last call (waits at most the 50 ms timeout)."""
        self._buf += self.ser.read(max(1, self.ser.in_waiting))
        out = []
        while b"\n" in self._buf:
            raw, self._buf = self._buf.split(b"\n", 1)
            msg = parse_line(raw.decode(errors="replace"))
            if msg is not None:
                out.append(msg)
        return out

    def close(self) -> None:
        try:
            self.ser.close()
        except Exception:
            pass


class DemoHub:
    """Synthetic glove: rests in the zero pose for `rest_s`, then opens and closes the hand.
    Produces raw readings through the same conversion the real glove uses (inverse of
    GloveModel.angles), so the whole pipeline runs without hardware."""

    port = "demo"

    def __init__(self, model, rate_hz: float = 100.0, rest_s: float = 3.0):
        self.model = model
        self.period = 1.0 / rate_hz
        self.rest_s = rest_s
        self.start = time.monotonic()
        self.next_t = self.start
        self.seq = 0
        self.raw_zero = 2048.0

    def pose(self, t: float) -> dict:
        fixed = {j.name: j.fixed for j in self.model.joints if j.fixed is not None}   # no sensor there
        if t < self.rest_s:
            return fixed
        s = 0.5 - 0.5 * math.cos(2 * math.pi * (t - self.rest_s) / 4.0)   # 0 -> 1 -> 0 every 4 s
        spread = math.sin(2 * math.pi * (t - self.rest_s) / 8.0)
        q = {}
        for f, flex in (("index", 1.0), ("middle", 1.05), ("ring", 1.1), ("pinky", 1.15)):
            q[f + "_mcp"] = 60 * s * flex
            q[f + "_pip"] = 70 * s * flex
        q.update(index_abd=-8 * spread, middle_abd=-2 * spread, ring_abd=6 * spread, pinky_abd=12 * spread)
        q.update(thumb_cmc=-10 * s, thumb_abd=35 * s, thumb_mcp=30 * s, thumb_dip=35 * s)
        q.update(fixed)
        return q

    def read(self) -> list:
        now = time.monotonic()
        if now < self.next_t:
            time.sleep(min(self.next_t - now, 0.05))
            return []
        self.next_t += self.period
        q = self.pose(now - self.start)
        rotary = {}
        for j in self.model.joints:
            if j.fixed is not None:
                continue   # no sensor: the channel reads like an open input (mid-range)
            angle = q.get(j.name, 0.0) - j.zero_angle
            raw = self.raw_zero + j.direction * angle * j.gear_ratio / self.model.deg_per_count
            rotary[j.channel] = int(round(min(max(raw, 0), ADC_MAX)))
        for ch in range(NUM_CHANNELS):
            rotary.setdefault(ch, 2048)
        force = [int(15 + 300 * max(0.0, (sum(q.values()) / 600.0) - 0.3))] * 5
        self.seq += 1
        return [DataLine(self.seq, int((now - self.start) * 1e6) & 0xFFFFFFFF, rotary, force)]

    def send(self, cmd: str) -> None:
        pass

    def close(self) -> None:
        pass
