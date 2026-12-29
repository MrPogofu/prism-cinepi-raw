#!/usr/bin/env python3
"""Keep the cooling fan quiet while Cinemate is recording.

The Pi 5 fan is driven by the kernel's thermal governor, which steps it up
at fixed trip temperatures (config.txt fan_tempN). On the PR-585R the step
from PWM 120 to 190 happens at 64 C, about 45 s into a 4K take, and that
step is what makes the fan audible on the built-in mics (+16 dB at
500 Hz-2 kHz).

While `is_recording` is 1 in Redis, this service raises the trip points at
or above `from_temp_c` so the first of them sits at `override_temp_c`,
keeping their spacing. When the take ends it puts them back. The kernel
stays in charge the whole time: if the CPU does reach the override
temperature mid-take, the fan steps up exactly as it normally would.
Nothing else is touched (the critical trip and the firmware's own
throttling at 80-85 C stay as they are).

The original trip temperatures are kept in /run, so if this service is
restarted mid-take it still restores the real values; a reboot resets
them anyway.

Settings (src/settings.json, optional):
    "quiet_fan_while_recording": {
        "enabled": true,
        "override_temp_c": 75,
        "from_temp_c": 60
    }
"""

import json
import logging
import os
import signal
import socket
import sys
import time

ZONE = "/sys/class/thermal/thermal_zone0"
SETTINGS = "/home/pi/cinemate/src/settings.json"
STATE_DIR = "/run/fan-quiet"
ORIGINAL = os.path.join(STATE_DIR, "original_trips.json")
POLL_S = 0.5

log = logging.getLogger("fan-quiet")


# ── settings ─────────────────────────────────────────────────────────────
def load_settings():
    cfg = {"enabled": True, "override_temp_c": 75.0, "from_temp_c": 60.0}
    try:
        with open(SETTINGS, encoding="utf-8") as f:
            cfg.update(json.load(f).get("quiet_fan_while_recording", {}) or {})
    except (OSError, ValueError) as exc:
        log.warning("Couldn't read %s (%s); using defaults", SETTINGS, exc)
    return cfg


# ── Redis (just enough RESP for GET) ─────────────────────────────────────
def redis_get(key, host="127.0.0.1", port=6379):
    with socket.create_connection((host, port), timeout=1.0) as s:
        s.sendall(f"*2\r\n$3\r\nGET\r\n${len(key)}\r\n{key}\r\n".encode())
        data = b""
        while b"\r\n" not in data:
            chunk = s.recv(256)
            if not chunk:
                raise ConnectionError("redis closed the connection")
            data += chunk
        header, _, rest = data.partition(b"\r\n")
        if header == b"$-1":
            return None
        if not header.startswith(b"$"):
            raise ValueError(f"unexpected reply {header!r}")
        length = int(header[1:])
        while len(rest) < length:
            rest += s.recv(256)
        return rest[:length].decode()


# ── trip points ──────────────────────────────────────────────────────────
def read_trips():
    trips = {}
    for name in sorted(os.listdir(ZONE)):
        if name.startswith("trip_point_") and name.endswith("_type"):
            idx = int(name[len("trip_point_"):-len("_type")])
            with open(os.path.join(ZONE, name)) as f:
                kind = f.read().strip()
            with open(os.path.join(ZONE, f"trip_point_{idx}_temp")) as f:
                temp = int(f.read().strip())
            trips[idx] = (kind, temp)
    return trips


def write_trip(idx, millideg):
    with open(os.path.join(ZONE, f"trip_point_{idx}_temp"), "w") as f:
        f.write(str(int(millideg)))


def original_trips():
    """Trip temperatures before we touched them, remembered across restarts."""
    if os.path.exists(ORIGINAL):
        with open(ORIGINAL) as f:
            return {int(k): v for k, v in json.load(f).items()}
    trips = {i: t for i, (kind, t) in read_trips().items() if kind == "active"}
    os.makedirs(STATE_DIR, exist_ok=True)
    with open(ORIGINAL, "w") as f:
        json.dump(trips, f)
    return trips


def quiet_targets(original, cfg):
    """New temperatures for the trips we raise, keeping their spacing."""
    from_mc = float(cfg["from_temp_c"]) * 1000
    override_mc = float(cfg["override_temp_c"]) * 1000
    raised = {i: t for i, t in original.items() if t >= from_mc}
    if not raised:
        return {}
    shift = max(0, override_mc - min(raised.values()))
    return {i: t + shift for i, t in raised.items()}


def apply(targets):
    # Keep the trips in ascending order at every step: raise from the top
    # down, lower from the bottom up.
    current = {i: t for i, (_, t) in read_trips().items()}
    up = sorted((i for i in targets if targets[i] > current[i]), key=lambda i: -current[i])
    down = sorted((i for i in targets if targets[i] < current[i]), key=lambda i: current[i])
    for i in up + down:
        write_trip(i, targets[i])


def zone_temp_c():
    with open(os.path.join(ZONE, "temp")) as f:
        return int(f.read().strip()) / 1000


# ── main loop ────────────────────────────────────────────────────────────
def restore(original):
    try:
        apply(original)
        log.info("Fan trips restored: %s", {i: t / 1000 for i, t in sorted(original.items())})
    except OSError as exc:
        log.error("Couldn't restore fan trips: %s", exc)


def main():
    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    original = original_trips()

    if "--restore" in sys.argv:
        restore(original)
        return

    stop = {"now": False}
    signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True))
    signal.signal(signal.SIGINT, lambda *_: stop.update(now=True))

    restore(original)   # start from the real values, whatever happened before
    quiet = False
    override_logged = False
    redis_down_logged = False

    try:
        while not stop["now"]:
            try:
                recording = (redis_get("is_recording") or "0").strip() == "1"
                redis_down_logged = False
            except (OSError, ValueError) as exc:
                if not redis_down_logged:
                    log.warning("Redis unavailable (%s); fan on its normal curve", exc)
                    redis_down_logged = True
                recording = False

            if recording and not quiet:
                cfg = load_settings()
                if cfg.get("enabled", True):
                    targets = quiet_targets(original, cfg)
                    if targets:
                        apply(targets)
                        quiet = True
                        override_logged = False
                        log.info("Recording: fan steps above %.0f C held off until %.0f C (at %.1f C now)",
                                 float(cfg["from_temp_c"]), float(cfg["override_temp_c"]), zone_temp_c())
            elif not recording and quiet:
                restore(original)
                quiet = False
            elif quiet and not override_logged:
                cfg = load_settings()
                if zone_temp_c() >= float(cfg["override_temp_c"]):
                    log.warning("Reached %.1f C during the take; the fan is speeding up as normal",
                                zone_temp_c())
                    override_logged = True

            time.sleep(POLL_S)
    finally:
        if quiet:
            restore(original)


if __name__ == "__main__":
    main()
