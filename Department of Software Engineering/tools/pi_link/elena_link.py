#!/usr/bin/env python3
"""
ELENA Mk1 - Pi 5 side test tool for the SPI link (firmware L4).

Wiring (Pi 5 40-pin header -> HAT):
  SPI0 MOSI GPIO10 (pin 19), MISO GPIO9 (pin 21), SCLK GPIO11 (pin 23), CE0 GPIO8 (pin 24)
  DRDY  GPIO7 (pin 26) <- H562 PC4  (CE1 is not used: dtoverlay=spi0-1cs frees GPIO7)

/boot/firmware/config.txt:
  dtparam=spi=on
  dtoverlay=spi0-1cs

Install: sudo apt install python3-spidev python3-libgpiod

Every transaction is 64 bytes each way. The reply clocked out during a transfer was prepared
after the PREVIOUS transfer, so the answer to a command arrives in the next transaction.

Examples:
  python3 elena_link.py selftest              # no hardware: frame/CRC check against the spec examples
  python3 elena_link.py status                # one decoded TELEMETRY
  python3 elena_link.py raw                   # link diagnosis: raw bytes and DRDY level
  python3 elena_link.py poll -n 5000 -r 500   # POLL at 500 Hz, error statistics
  python3 elena_link.py watch                 # live telemetry, 5 Hz
  python3 elena_link.py list | get 1 | set 1 450 | save
  python3 elena_link.py estop | clear [hexmask] | arm | disarm
  python3 elena_link.py drive 300 0 -t 3 --arm  # arm, drive 300 mm/s for 3 s at 20 Hz, disarm
  python3 elena_link.py wheels 60 60 60 60 -t 2 --arm   # wheel speeds in rpm, bypasses kinematics
  python3 elena_link.py teleop                # keyboard: w/s speed, a/d turn, space stop, q quit
  python3 elena_link.py badcrc | badlen | short | reboot
Options: --hz SPI clock (default 4 MHz), --no-drdy (fixed 1 ms wait instead of the DRDY pin),
         --drdy-gpio N, --chip /dev/gpiochipX
"""
import argparse
import struct
import sys
import time

SOF, VER, FRAME = 0xA5, 0x01, 64
T = dict(POLL=0x00, DRIVE_TWIST=0x01, WHEEL_SPEED=0x02, WHEEL_DUTY=0x03, ARM=0x10, ESTOP=0x11,
         CLEAR_FAULTS=0x12, SET_PARAM=0x20, GET_PARAM=0x21, SAVE_PARAMS=0x22, REBOOT=0x7F,
         TELEMETRY=0x80, PARAM_REPLY=0x81)
TNAME = {v: k for k, v in T.items()}
KEY_ARM, KEY_SAVE, KEY_REBOOT = 0x4D52, 0x5356, 0x5242
ACK = ["OK", "BAD_CRC", "UNKNOWN_TYPE", "BAD_LEN", "REFUSED", "BAD_KEY", "SHORT"]
STATE = ["BOOT", "DISARMED", "ARMED", "ESTOP", "FAULT"]
PSTAT = ["OK", "UNKNOWN", "RANGE", "READONLY", "ARMED", "CONFLICT"]
FAULTS = {3: "IMU_FAIL", 4: "DRV1_OFFLINE", 5: "DRV2_OFFLINE", 6: "DRV3_OFFLINE", 7: "DRV4_OFFLINE",
          8: "DRV1_FAULT", 9: "DRV2_FAULT", 10: "DRV3_FAULT", 11: "DRV4_FAULT", 12: "CAN_BUS_OFF",
          13: "CAN_ERR_PASSIVE", 18: "WDT_RESET", 19: "PARAM_INVALID",
          20: "OVERCURRENT", 21: "DRV_OVERTEMP", 22: "MOTOR_OVERTEMP"}
PARAM_NAMES = ["table_version", "track_width", "wheel_diam", "enc_cpr", "max_wheel_rpm", "accel_max",
               "cmd_stale", "host_timeout", "drv_offline", "uvlo", "ovp", "tilt_max",
               "tilt_time", "imu_accel_fs", "imu_gyro_fs", "wheel_invert",
               "drv_fitted", "ocp", "ocp_time", "otp_drv", "otp_mot"]


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no xorout."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build(ftype: int, seq: int, payload: bytes = b"", flags: int = 0, length=None) -> bytes:
    f = bytearray(FRAME)
    f[0:6] = bytes([SOF, VER, ftype, seq & 0xFF, len(payload) if length is None else length, flags])
    f[6:6 + len(payload)] = payload
    f[62:64] = struct.pack("<H", crc16(f[:62]))
    return bytes(f)


def decode(f: bytes):
    """Return a dict, or None if the frame fails SOF/VER/CRC."""
    if len(f) != FRAME or f[0] != SOF or f[1] != VER:
        return None
    if crc16(f[:62]) != struct.unpack_from("<H", f, 62)[0]:
        return None
    d = dict(type=f[2], seq=f[3], len=f[4], flags=f[5])
    p = f[6:62]
    if f[2] == T["TELEMETRY"]:
        (d["ack_seq"], d["ack"], d["state"], d["drv_online"], d["faults"], d["time_us"]) = struct.unpack_from("<BBBBII", p, 0)
        d["acc"] = struct.unpack_from("<3h", p, 12)
        d["gyr"] = struct.unpack_from("<3h", p, 18)
        d["imu_temp"] = struct.unpack_from("<h", p, 24)[0] / 100.0
        d["wheel_spd"] = [v / 10.0 for v in struct.unpack_from("<4h", p, 26)]
        d["wheel_pos"] = list(struct.unpack_from("<4i", p, 34))
        d["motor_i"] = [v / 10.0 for v in p[50:54]]
        d["vbus"] = struct.unpack_from("<H", p, 54)[0] / 100.0
    elif f[2] == T["PARAM_REPLY"]:
        d["id"], d["status"], d["value"] = struct.unpack_from("<HBf", p, 0)
    return d


def fault_str(m: int) -> str:
    return " ".join(FAULTS.get(b, f"bit{b}") for b in range(32) if m >> b & 1) or "none"


def fmt_tel(d) -> str:
    st = STATE[d["state"]] if d["state"] < len(STATE) else d["state"]
    ack = ACK[d["ack"]] if d["ack"] < len(ACK) else d["ack"]
    return (f"seq {d['seq']:3d} ack_seq {d['ack_seq']:3d} {ack:<12} state {st} drv 0x{d['drv_online']:X} "
            f"faults 0x{d['faults']:08X} ({fault_str(d['faults'])})\n"
            f"   t {d['time_us'] / 1e6:10.3f} s  acc {d['acc']} gyr {d['gyr']} temp {d['imu_temp']:.2f} C\n"
            f"   wheels rpm {d['wheel_spd']} pos {d['wheel_pos']} |I| A {d['motor_i']} vbus {d['vbus']:.2f} V")


class Drdy:
    """DRDY input via libgpiod (v2 API, v1 fallback). None = no pin, use a fixed wait."""

    def __init__(self, chip, line):
        self.req = self.v1 = None
        import gpiod
        if hasattr(gpiod, "request_lines"):                     # libgpiod v2
            from gpiod.line import Direction
            self.req = gpiod.request_lines(chip, consumer="elena-drdy",
                                           config={line: gpiod.LineSettings(direction=Direction.INPUT)})
            self.line = line
        else:                                                   # libgpiod v1
            c = gpiod.Chip(chip)
            self.v1 = c.get_line(line)
            self.v1.request(consumer="elena-drdy", type=gpiod.LINE_REQ_DIR_IN)

    def high(self) -> bool:
        if self.req is not None:
            return self.req.get_value(self.line).value == 1
        return self.v1.get_value() == 1


class Link:
    def __init__(self, a):
        import spidev
        self.spi = spidev.SpiDev()
        self.spi.open(0, 0)
        self.spi.mode = 0
        self.spi.bits_per_word = 8
        self.spi.max_speed_hz = a.hz
        self.seq = 0
        self.drdy = None
        self.drdy_timeouts = 0
        if not a.no_drdy:
            chip = a.chip or self._find_chip()
            self.drdy = Drdy(chip, a.drdy_gpio)

    @staticmethod
    def _find_chip():
        # Pi 5: the 40-pin header is "pinctrl-rp1": gpiochip0 on kernel 6.6.45+, gpiochip4 before.
        import glob
        for p in sorted(glob.glob("/dev/gpiochip*")):
            try:
                with open(f"/sys/bus/gpio/devices/{p.split('/')[-1]}/label") as fh:
                    if "rp1" in fh.read():
                        return p
            except OSError:
                pass
        return "/dev/gpiochip0"

    def wait_ready(self, timeout=0.05):
        if self.drdy is None:
            time.sleep(0.001)
            return True
        t0 = time.monotonic()
        while not self.drdy.high():
            if time.monotonic() - t0 > timeout:
                self.drdy_timeouts += 1
                return False
        return True

    def xfer_raw(self, tx: bytes) -> bytes:
        self.wait_ready()
        rx = bytes(self.spi.xfer2(list(tx)))
        self.last_rx = rx
        return rx

    def xfer(self, name, payload=b"", **kw):
        """Send one command; return the decoded frame that came back in the same transaction."""
        self.seq = (self.seq + 1) & 0xFF
        rx = self.xfer_raw(build(T[name], self.seq, payload, **kw))
        return self.seq, decode(rx)

    def command(self, name, payload=b"", **kw):
        """Send a command and a POLL behind it; return (ack name, the POLL's reply)."""
        seq, _ = self.xfer(name, payload, **kw)
        _, r = self.xfer("POLL")
        if r is None:
            return "no valid reply (CRC)", r
        if r["type"] == T["TELEMETRY"]:
            if r["ack_seq"] != seq:
                return f"ack_seq {r['ack_seq']} != sent seq {seq}", r
            return ACK[r["ack"]], r
        return "PARAM_REPLY", r

    def param_reply(self, name, payload):
        """GET/SET: the PARAM_REPLY comes in the transaction after the command."""
        self.xfer(name, payload)
        for _ in range(3):
            _, r = self.xfer("POLL")
            if r and r["type"] == T["PARAM_REPLY"]:
                return r
        return None


def pid(s: str) -> int:
    return PARAM_NAMES.index(s) if s in PARAM_NAMES else int(s, 0)


def print_param(r):
    if r is None:
        print("no PARAM_REPLY")
        return
    name = PARAM_NAMES[r["id"]] if r["id"] < len(PARAM_NAMES) else "?"
    print(f"  {r['id']:2d} {name:<15} {r['value']:g}  [{PSTAT[r['status']] if r['status'] < len(PSTAT) else r['status']}]")


def selftest():
    ok = True
    drive = build(T["DRIVE_TWIST"], 0x2A, struct.pack("<hhhH", 500, 0, -200, 0))
    ok &= drive[62:64] == bytes([0xD3, 0x2E])
    print("DRIVE_TWIST spec example CRC D3 2E:", "ok" if drive[62:64] == bytes([0xD3, 0x2E]) else "FAIL")
    ok &= crc16(b"123456789") == 0x29B1
    print("CRC-16/CCITT-FALSE check value 0x29B1:", "ok" if crc16(b"123456789") == 0x29B1 else "FAIL")
    p = struct.pack("<BBBBII3h3hh4h4i4BH", 0x2A, 0, 2, 0x0F, 0, 12345678, 120, -35, 8190, 12, -4, 66, 2650,
                    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    tel = build(T["TELEMETRY"], 0, p)
    d = decode(tel)
    good = d is not None and d["acc"] == (120, -35, 8190) and d["imu_temp"] == 26.5
    ok &= good
    print("TELEMETRY pack/decode round trip:", "ok" if good else "FAIL")
    print("ALL PASS" if ok else "FAILED")
    return 0 if ok else 1


def teleop(L, a):
    """Keyboard driving: w/s change speed by 100 mm/s, a/d turn rate by 300 mrad/s, space stops, q quits.
    Arms on start and disarms on exit. Sends DRIVE_TWIST at 20 Hz."""
    import curses

    def loop(scr):
        scr.nodelay(True)
        vx = wz = 0
        res = L.command("ARM", struct.pack("<HB", KEY_ARM, 1))[0]
        if res != "OK":
            return f"ARM refused ({res}); run 'status' and 'clear' first"
        nxt = time.monotonic()
        try:
            while True:
                k = scr.getch()
                if k in (ord("q"), 27):
                    break
                if k == ord("w"): vx = min(vx + 100, 1500)
                if k == ord("s"): vx = max(vx - 100, -1500)
                if k == ord("a"): wz = min(wz + 300, 3000)
                if k == ord("d"): wz = max(wz - 300, -3000)
                if k == ord(" "): vx = wz = 0
                seq, _ = L.xfer("DRIVE_TWIST", struct.pack("<hhhH", vx, 0, wz, 0))
                _, r = L.xfer("POLL")
                scr.erase()
                scr.addstr(0, 0, "ELENA teleop   w/s speed  a/d turn  space stop  q quit")
                scr.addstr(2, 0, f"command: vx {vx:5d} mm/s   wz {wz:5d} mrad/s")
                if r and r["type"] == T["TELEMETRY"]:
                    scr.addstr(3, 0, f"state {STATE[r['state']]}  ack {ACK[r['ack']] if r['ack'] < len(ACK) else r['ack']}")
                    scr.addstr(4, 0, f"wheel rpm {r['wheel_spd']}")
                    scr.addstr(5, 0, f"faults {fault_str(r['faults'])}")
                scr.refresh()
                nxt += 0.05
                time.sleep(max(0.0, nxt - time.monotonic()))
        finally:
            L.command("ARM", struct.pack("<HB", KEY_ARM, 0))
        return "disarmed"

    print(curses.wrapper(loop))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd")
    ap.add_argument("args", nargs="*")
    ap.add_argument("--hz", type=int, default=4_000_000)
    ap.add_argument("--no-drdy", action="store_true")
    ap.add_argument("--drdy-gpio", type=int, default=7)
    ap.add_argument("--chip", default=None)
    ap.add_argument("-n", type=int, default=1000, help="poll: number of frames")
    ap.add_argument("-r", "--rate", type=float, default=200.0, help="poll: frames per second (0 = flat out)")
    ap.add_argument("-t", type=float, default=2.0, help="drive / wheels: seconds")
    ap.add_argument("--arm", action="store_true", help="drive / wheels: ARM first and DISARM after")
    a = ap.parse_args()

    if a.cmd == "selftest":
        return selftest()

    L = Link(a)
    c = a.cmd
    if c == "status":
        L.xfer("POLL")
        _, r = L.xfer("POLL")
        if r and r["type"] == T["TELEMETRY"]:
            print(fmt_tel(r))
        else:
            print("bad reply (SOF/VER/CRC check failed), raw bytes:")
            print("  " + L.last_rx.hex(" "))
            print(f"  DRDY timeouts {L.drdy_timeouts}" + ("" if L.drdy is None else
                  f", DRDY now {'high' if L.drdy.high() else 'low'}") + ". Try: python3 elena_link.py raw")
    elif c == "raw":
        # Link diagnosis: DRDY level, then 4 POLLs with the raw reply of each.
        if L.drdy is not None:
            print("DRDY before first transfer:", "high (H562 has a frame ready)" if L.drdy.high() else "LOW")
        for i in range(4):
            seq, r = L.xfer("POLL")
            print(f"POLL seq {seq}: " + L.last_rx.hex(" "))
            if r is None:
                rx = L.last_rx
                hint = ("all 00: MISO not driven (wire, or H562 SPI not armed)" if rx == bytes(64) else
                        "all FF: MISO floating/high (wire, CE0 not reaching PA4)" if rx == b"\xff" * 64 else
                        f"A5 found at offset {rx.find(0xA5)}: bytes shifted" if 0 < rx.find(0xA5) < 64 else
                        "SOF/CRC wrong")
                print("   -> invalid:", hint)
            else:
                print(f"   -> valid {TNAME.get(r['type'], hex(r['type']))}, H562 seq {r['seq']}")
            if L.drdy is not None:
                print("   DRDY after:", "high" if L.drdy.high() else "low")
        print(f"DRDY timeouts {L.drdy_timeouts}")
    elif c == "watch":
        try:
            while True:
                _, r = L.xfer("POLL")
                if r and r["type"] == T["TELEMETRY"]:
                    print(fmt_tel(r))
                else:
                    print("bad reply")
                time.sleep(0.2)
        except KeyboardInterrupt:
            pass
    elif c == "poll":
        bad_crc = bad_ack = not_ok = gaps = 0
        last_hseq = None
        prev_seq = None
        t0 = time.monotonic()
        period = 1.0 / a.rate if a.rate > 0 else 0
        for i in range(a.n):
            seq, r = L.xfer("POLL")
            if r is None:
                bad_crc += 1
            elif r["type"] == T["TELEMETRY"]:
                if prev_seq is not None and r["ack_seq"] != prev_seq:
                    bad_ack += 1
                if prev_seq is not None and r["ack"] != 0:
                    not_ok += 1
                if last_hseq is not None and r["seq"] != (last_hseq + 1) & 0xFF:
                    gaps += 1
                last_hseq = r["seq"]
            prev_seq = seq
            if period:
                nxt = t0 + (i + 1) * period
                while time.monotonic() < nxt:
                    pass
        dt = time.monotonic() - t0
        print(f"{a.n} frames in {dt:.2f} s ({a.n / dt:.0f}/s) at {a.hz / 1e6:g} MHz")
        print(f"  reply CRC errors {bad_crc}, ack_seq mismatches {bad_ack}, ack not OK {not_ok}, "
              f"H562 seq gaps {gaps}, DRDY timeouts {L.drdy_timeouts}")
        print("PASS" if bad_crc + bad_ack + not_ok + gaps + L.drdy_timeouts == 0 else "ERRORS")
    elif c == "list":
        for i in range(len(PARAM_NAMES)):
            print_param(L.param_reply("GET_PARAM", struct.pack("<H", i)))
    elif c == "get":
        print_param(L.param_reply("GET_PARAM", struct.pack("<H", pid(a.args[0]))))
    elif c == "set":
        print_param(L.param_reply("SET_PARAM", struct.pack("<Hf", pid(a.args[0]), float(a.args[1]))))
    elif c == "save":
        seq, _ = L.xfer("SAVE_PARAMS", struct.pack("<H", KEY_SAVE))
        time.sleep(0.1)                      # flash erase + write; DRDY comes back when it is done
        _, r = L.xfer("POLL")
        print("SAVE_PARAMS:", ACK[r["ack"]] if r and r.get("ack_seq") == seq else f"unexpected {r}")
    elif c == "estop":
        print("ESTOP:", L.command("ESTOP")[0])
    elif c == "clear":
        mask = int(a.args[0], 16) if a.args else 0xFFFFFFFF
        print("CLEAR_FAULTS:", L.command("CLEAR_FAULTS", struct.pack("<I", mask))[0])
    elif c == "arm":
        print("ARM:", L.command("ARM", struct.pack("<HB", KEY_ARM, 1))[0])
    elif c == "disarm":
        print("DISARM:", L.command("ARM", struct.pack("<HB", KEY_ARM, 0))[0])
    elif c in ("drive", "wheels"):
        if c == "drive":
            vx, wz = int(a.args[0]), (int(a.args[1]) if len(a.args) > 1 else 0)
            name, payload = "DRIVE_TWIST", struct.pack("<hhhH", vx, 0, wz, 0)
        else:
            w = [int(round(float(v) * 10)) for v in (a.args + ["0"] * 4)[:4]]
            name, payload = "WHEEL_SPEED", struct.pack("<4h", *w)
        if a.arm:
            res = L.command("ARM", struct.pack("<HB", KEY_ARM, 1))[0]
            print("ARM:", res)
            if res != "OK":
                return 1
        refused = 0
        t_end = time.monotonic() + a.t
        nxt = time.monotonic()
        last_print = 0.0
        try:
            while time.monotonic() < t_end:
                seq, _ = L.xfer(name, payload)
                _, r = L.xfer("POLL")
                if r and r["type"] == T["TELEMETRY"] and r["ack_seq"] == seq and r["ack"] != 0:
                    refused += 1
                if r and r["type"] == T["TELEMETRY"] and time.monotonic() - last_print > 0.5:
                    last_print = time.monotonic()
                    print(f"  {STATE[r['state']]:<8} rpm {r['wheel_spd']} faults {fault_str(r['faults'])}")
                nxt += 0.05                              # 20 Hz, well inside the 200 ms CMD_STALE
                time.sleep(max(0.0, nxt - time.monotonic()))
        except KeyboardInterrupt:
            pass
        print(f"{name} sent for {a.t:g} s, refused {refused}")
        if a.arm:
            print("DISARM:", L.command("ARM", struct.pack("<HB", KEY_ARM, 0))[0])
    elif c == "teleop":
        return teleop(L, a)
    elif c == "badcrc":
        f = bytearray(build(T["POLL"], 0x55))
        f[63] ^= 0xFF
        L.xfer_raw(bytes(f))
        _, r = L.xfer("POLL")
        print("corrupted POLL ->", ACK[r["ack"]], "(expect BAD_CRC)")
    elif c == "badlen":
        print("POLL with LEN 3 ->", L.command("POLL", length=3)[0], "(expect BAD_LEN)")
    elif c == "badkey":
        print("SAVE_PARAMS wrong key ->", L.command("SAVE_PARAMS", struct.pack("<H", 0x1234))[0], "(expect BAD_KEY)")
    elif c == "unknown":
        seq = L.seq = (L.seq + 1) & 0xFF
        L.xfer_raw(build(0x55, seq))
        _, r = L.xfer("POLL")
        print("TYPE 0x55 ->", ACK[r["ack"]], "(expect UNKNOWN_TYPE)")
    elif c == "short":
        L.wait_ready()
        L.spi.xfer2([0xA5] * 10)              # only 10 bytes: NSS rises early
        _, r = L.xfer("POLL")
        print("10-byte transfer ->", ACK[r["ack"]] if r else "no valid reply", "(expect SHORT)")
        _, r = L.xfer("POLL")
        print("next POLL ->", ACK[r["ack"]] if r else "no valid reply", "(expect OK: link realigned)")
    elif c == "reboot":
        print("REBOOT:", L.command("REBOOT", struct.pack("<HB", KEY_REBOOT, 0))[0])
    else:
        print("unknown command, see --help")
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
