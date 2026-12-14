import threading
import time
import serial

GPS_PORT = "/dev/serial0"
GPS_BAUD = 9600

_latest_fix = None
_last_fix_time = 0
_lock = threading.Lock()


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


def gps_worker():
    global _latest_fix, _last_fix_time

    while True:
        try:
            with serial.Serial(
                GPS_PORT, GPS_BAUD, timeout=1
            ) as gps:
                while True:
                    line = gps.readline().decode(
                        "ascii", errors="ignore"
                    ).strip()

                    if not line.startswith("$"):
                        continue

                    fields = line.split(",")

                    if fields[0].endswith("GGA") and len(fields) > 6:
                        if fields[6] == "0":
                            continue

                        # A garbled sentence must never kill this thread.
                        try:
                            lat = parse_coordinate(
                                fields[2], fields[3]
                            )
                            lon = parse_coordinate(
                                fields[4], fields[5]
                            )
                        except (ValueError, IndexError):
                            continue

                        if lat is not None and lon is not None:
                            with _lock:
                                _latest_fix = {
                                    "latitude": lat,
                                    "longitude": lon,
                                }
                                _last_fix_time = time.time()

        except (serial.SerialException, OSError):
            time.sleep(2)


def get_gps_fix():
    with _lock:
        if (
            _latest_fix is None
            or time.time() - _last_fix_time > 10
        ):
            return {
                "latitude": None,
                "longitude": None,
                "gps_status": "NO FIX",
            }

        return {
            **_latest_fix,
            "gps_status": "FIX",
        }


def start_gps():
    thread = threading.Thread(
        target=gps_worker,
        daemon=True,
    )
    thread.start()
