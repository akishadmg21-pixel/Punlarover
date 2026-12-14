"""
GPS reader for the u-blox NEO-M8U over I2C (DDC).

Wiring (Raspberry Pi header):
    GPIO 2 (pin 3)  -> SDA
    GPIO 3 (pin 5)  -> SCL
    3V3 / GND       -> VCC / GND

Setup on the Pi:
    sudo raspi-config        # Interface Options -> I2C -> Enable
    pip install smbus2
    sudo i2cdetect -y 1      # the module should show up at address 42

The NEO-M8U streams NMEA over DDC by default. We read the byte-count
registers (0xFD/0xFE), then the data stream register (0xFF).
"""

import threading
import time

try:
    from smbus2 import SMBus, i2c_msg
except ImportError:           # keep the website alive even without the GPS library
    SMBus = None
    i2c_msg = None

I2C_BUS = 1
GPS_ADDR = 0x42
REG_BYTES_AVAILABLE = 0xFD
REG_STREAM = 0xFF

POLL_INTERVAL = 0.1      # seconds between polls when the module is idle
CHUNK = 32               # smbus-safe read size
MAX_READ_PER_LOOP = 1024
KNOTS_TO_MS = 0.514444

_lock = threading.Lock()
_state = {
    "latitude": None,
    "longitude": None,
    "fix_time": 0.0,      # last time we had a valid position
    "quality": 0,         # GGA fix quality (0 = none)
    "sats": None,
    "hdop": None,
    "speed": 0.0,         # m/s (RMC)
    "course": None,       # degrees true (RMC) - only meaningful while moving
    "course_time": 0.0,   # when the last RMC with valid status arrived
}


# ---------------------------------------------------------------- NMEA

def parse_coordinate(value, direction):
    if not value or not direction:
        return None

    degrees_digits = 2 if direction in ("N", "S") else 3
    degrees = int(value[:degrees_digits])
    minutes = float(value[degrees_digits:])
    coordinate = degrees + minutes / 60

    if direction in ("S", "W"):
        coordinate = -coordinate

    return coordinate


def checksum_ok(sentence):
    """Validate '$....*HH'. I2C reads can occasionally corrupt a byte."""
    body, star, given = sentence[1:].partition("*")
    if not star or len(given) < 2:
        return False
    calculated = 0
    for char in body:
        calculated ^= ord(char)
    try:
        return calculated == int(given[:2], 16)
    except ValueError:
        return False


def _to_float(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return None


def handle_sentence(sentence):
    fields = sentence.split("*")[0].split(",")
    kind = fields[0][-3:]
    now = time.time()

    if kind == "GGA" and len(fields) > 8:
        quality = int(fields[6]) if fields[6].isdigit() else 0
        with _lock:
            _state["quality"] = quality
            _state["sats"] = int(fields[7]) if fields[7].isdigit() else None
            _state["hdop"] = _to_float(fields[8])
        if quality == 0:
            return
        lat = parse_coordinate(fields[2], fields[3])
        lon = parse_coordinate(fields[4], fields[5])
        if lat is not None and lon is not None:
            with _lock:
                _state["latitude"] = lat
                _state["longitude"] = lon
                _state["fix_time"] = now

    elif kind == "RMC" and len(fields) > 8:
        if fields[2] != "A":          # A = valid, V = warning
            return
        lat = parse_coordinate(fields[3], fields[4])
        lon = parse_coordinate(fields[5], fields[6])
        speed_knots = _to_float(fields[7])
        course = _to_float(fields[8])
        with _lock:
            if lat is not None and lon is not None:
                _state["latitude"] = lat
                _state["longitude"] = lon
                _state["fix_time"] = now
            _state["speed"] = (speed_knots or 0.0) * KNOTS_TO_MS
            _state["course"] = course
            _state["course_time"] = now


def process_line(raw):
    line = raw.decode("ascii", errors="ignore").strip()
    start = line.rfind("$")        # drop any UBX binary junk before the '$'
    if start < 0:
        return
    line = line[start:]
    if not checksum_ok(line):
        return
    try:
        handle_sentence(line)
    except (ValueError, IndexError):
        pass                        # a garbled sentence must never kill the thread


# ---------------------------------------------------------------- I2C

def _bytes_available(bus):
    write = i2c_msg.write(GPS_ADDR, [REG_BYTES_AVAILABLE])
    read = i2c_msg.read(GPS_ADDR, 2)
    bus.i2c_rdwr(write, read)
    high, low = list(read)
    return (high << 8) | low


def _read_stream(bus, count):
    data = bytearray()
    while count > 0:
        size = min(count, CHUNK)
        write = i2c_msg.write(GPS_ADDR, [REG_STREAM])
        read = i2c_msg.read(GPS_ADDR, size)
        bus.i2c_rdwr(write, read)
        data.extend(bytes(read))
        count -= size
    return bytes(data)


def gps_worker():
    buffer = bytearray()
    last_error = None

    while True:
        try:
            with SMBus(I2C_BUS) as bus:
                while True:
                    available = _bytes_available(bus)

                    if available == 0 or available == 0xFFFF:
                        time.sleep(POLL_INTERVAL)
                        continue

                    buffer.extend(
                        _read_stream(bus, min(available, MAX_READ_PER_LOOP))
                    )

                    while b"\n" in buffer:
                        raw, _, rest = buffer.partition(b"\n")
                        buffer = bytearray(rest)
                        process_line(bytes(raw))

                    if len(buffer) > 4096:      # no newline for ages: junk
                        buffer.clear()

        except (OSError, ValueError) as exc:
            buffer.clear()
            if str(exc) != last_error:      # log each new problem once, not every 2 s
                last_error = str(exc)
                print(f"GPS I2C problem: {exc} "
                      "(is I2C enabled, and is the module at address 0x42?)")
            time.sleep(2)           # I2C hiccup or bus missing: reopen


# ---------------------------------------------------------------- API

def get_gps_fix():
    """Same shape as before; used when saving soil samples."""
    with _lock:
        if (
            _state["latitude"] is None
            or time.time() - _state["fix_time"] > 10
        ):
            return {
                "latitude": None,
                "longitude": None,
                "gps_status": "NO FIX",
            }

        return {
            "latitude": _state["latitude"],
            "longitude": _state["longitude"],
            "gps_status": "FIX",
        }


def get_nav_state():
    """Richer snapshot for autonomous navigation."""
    with _lock:
        now = time.time()
        has_fix = _state["latitude"] is not None
        return {
            "has_fix": has_fix,
            "latitude": _state["latitude"],
            "longitude": _state["longitude"],
            "fix_age": now - _state["fix_time"] if has_fix else None,
            "sats": _state["sats"],
            "hdop": _state["hdop"],
            "speed": _state["speed"],
            "course": _state["course"],
            "course_time": _state["course_time"],
        }


def start_gps():
    if SMBus is None:
        print("WARNING: python package 'smbus2' is not installed, so GPS is "
              "disabled. Install it with: pip install smbus2")
        return
    thread = threading.Thread(
        target=gps_worker,
        daemon=True,
    )
    thread.start()
