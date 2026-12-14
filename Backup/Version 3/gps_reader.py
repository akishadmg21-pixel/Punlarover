"""
GPS reader for the u-blox NEO-M8U over UART.

Wiring (Raspberry Pi header), TX and RX are crossed:
    pin 8  (GPIO 14, TXD)  -> module RX
    pin 10 (GPIO 15, RXD)  <- module TX
    3V3 / GND              -> VCC / GND

Setup on the Pi:
    sudo raspi-config
        Interface Options -> Serial Port
            "login shell over serial?"  -> NO
            "serial port hardware?"     -> YES
    reboot, then:  pip install pyserial
    sudo usermod -aG dialout $USER      # if you get a permission error

The module's default is 9600 baud. If that gives nothing but garbage the
reader automatically tries a few other common rates.
"""

import threading
import time

import serial

GPS_PORT = "/dev/serial0"
GPS_BAUD = 9600
BAUD_CANDIDATES = [GPS_BAUD, 38400, 115200, 4800]
BAUD_PATIENCE_S = 12      # no valid sentence this long while bytes arrive: try next rate
KNOTS_TO_MS = 0.514444

# On start, ask the module to output GGA + RMC sentences once a second.
# RAM-only change: a power cycle restores the module's defaults.
CONFIGURE_MODULE = True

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


_diag = {
    "port_open": False,       # serial port opened
    "baud": GPS_BAUD,
    "last_error": None,
    "last_error_time": 0.0,
    "bytes": 0,               # bytes read from the module
    "last_byte_time": 0.0,
    "sentences": 0,           # NMEA sentences with a valid checksum
    "bad_checksum": 0,
    "types": {},              # e.g. {"GGA": 12, "RMC": 12}
    "last_gga": None,
    "started": time.time(),
}


def _note_error(exc):
    with _lock:
        _diag["port_open"] = False
        _diag["last_error"] = f"{type(exc).__name__}: {exc}"
        _diag["last_error_time"] = time.time()


# ---------------------------------------------------------------- UBX config

def _ubx(msg_class, msg_id, payload=b""):
    body = bytes([msg_class, msg_id]) + len(payload).to_bytes(2, "little") + payload
    a = b = 0
    for value in body:
        a = (a + value) & 0xFF
        b = (b + a) & 0xFF
    return b"\xb5\x62" + body + bytes([a, b])


def configure_module(port):
    """Make sure GGA and RMC come out every second on this port."""
    for message_id in (0x00, 0x04):               # GGA, RMC
        port.write(_ubx(0x06, 0x01, bytes([0xF0, message_id, 1])))
        port.flush()
        time.sleep(0.1)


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
    """Validate '$....*HH'. A noisy line can corrupt a byte."""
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
        with _lock:
            _diag["bad_checksum"] += 1
        return
    kind = line.split(",")[0][-3:]
    with _lock:
        _diag["sentences"] += 1
        _diag["types"][kind] = _diag["types"].get(kind, 0) + 1
        if kind == "GGA":
            _diag["last_gga"] = line
    try:
        handle_sentence(line)
    except (ValueError, IndexError):
        pass                        # a garbled sentence must never kill the thread


# ---------------------------------------------------------------- UART

def gps_worker():
    baud_index = 0

    while True:
        baud = BAUD_CANDIDATES[baud_index % len(BAUD_CANDIDATES)]
        try:
            with serial.Serial(GPS_PORT, baud, timeout=1) as port:
                with _lock:
                    _diag["port_open"] = True
                    _diag["baud"] = baud
                    _diag["last_error"] = None

                if CONFIGURE_MODULE:
                    try:
                        configure_module(port)
                    except (serial.SerialException, OSError):
                        pass                       # config is a bonus, reading still works

                started = time.time()
                with _lock:
                    sentences_at_start = _diag["sentences"]
                    bytes_at_start = _diag["bytes"]

                while True:
                    raw = port.readline()
                    if raw:
                        with _lock:
                            _diag["bytes"] += len(raw)
                            _diag["last_byte_time"] = time.time()
                        process_line(raw)

                    # Bytes are arriving but none of it is valid NMEA: wrong baud rate?
                    with _lock:
                        got_bytes = _diag["bytes"] > bytes_at_start
                        got_nmea = _diag["sentences"] > sentences_at_start
                    if got_bytes and not got_nmea and time.time() - started > BAUD_PATIENCE_S:
                        baud_index += 1
                        break

        except Exception as exc:        # missing port, busy port, anything: retry
            _note_error(exc)
            time.sleep(2)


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


def get_gps_diagnostics():
    """Plain-English reason for the current GPS state, plus raw counters."""
    now = time.time()
    with _lock:
        d = dict(_diag)
        d["types"] = dict(_diag["types"])
        quality, sats, hdop = _state["quality"], _state["sats"], _state["hdop"]
        have_pos = _state["latitude"] is not None
        fix_age = now - _state["fix_time"] if have_pos else None

    error = d["last_error"] or ""
    if not d["port_open"]:
        if "No such file" in error or "FileNotFound" in error:
            text = (f"{GPS_PORT} not found. Enable the serial port: sudo raspi-config → "
                    "Interface Options → Serial Port → login shell NO, hardware YES, then reboot.")
        elif "Permission" in error:
            text = "No permission to use the serial port. Run: sudo usermod -aG dialout $USER, then log in again."
        elif "busy" in error.lower() or "Resource temporarily" in error:
            text = (f"{GPS_PORT} is in use by something else (usually the serial login console, "
                    "or another copy of this program).")
        elif error:
            text = f"Serial error: {error}"
        else:
            text = "Starting up…"
        code = "port"
    elif d["bytes"] == 0 or now - d["last_byte_time"] > 5:
        code, text = "silent", ("Port opens but the module sends nothing. Check that TX and RX "
                                "are crossed (module TX → pin 10, module RX → pin 8), "
                                "and that it has 3.3V and ground.")
    elif d["sentences"] == 0:
        code, text = "no_nmea", (f"Receiving data but no valid NMEA sentences at {d['baud']} baud. "
                                 "Wrong baud rate or a loose connection; trying other rates.")
    elif not have_pos or (fix_age is not None and fix_age > 10):
        code = "searching"
        text = (f"Module is working but has no position yet ({sats if sats is not None else 0} "
                "satellites). It needs a clear view of the sky; a cold start can take "
                "several minutes and it will not fix indoors.")
    elif quality == 0:
        code, text = "searching", "Searching for satellites…"
    else:
        code, text = "ok", f"GPS fix OK ({sats} satellites, HDOP {hdop})."

    d["code"] = code
    d["text"] = text
    d["fix_age"] = fix_age
    d["sats"] = sats
    d["hdop"] = hdop
    d["quality"] = quality
    d["uptime"] = now - d["started"]
    return d


def start_gps():
    thread = threading.Thread(
        target=gps_worker,
        daemon=True,
    )
    thread.start()
