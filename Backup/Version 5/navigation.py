"""
GPS waypoint navigation for PunlaRover.

How it works (no compass / encoders, GPS only):
  * The rover's heading is taken from the GPS course-over-ground, which is
    only valid while it is actually moving. So it drives forward a few
    seconds to learn which way it faces, compares that with the bearing to
    the waypoint, turns in place by a timed pulse if it's off, then drives
    forward again to re-measure. It repeats until it is within
    ARRIVE_RADIUS_M of the target.
  * Every motor command is re-sent every LOOP_DT seconds so the existing
    0.3 s motor watchdog in app.py keeps working.
  * Anything unexpected (GPS lost, not moving, timeout, actuator error)
    stops the motors and aborts the route.

Tune the values in the TUNING block after testing with the wheels lifted.
"""

import math
import threading
import time

from gps_reader import get_nav_state, get_gps_diagnostics

# ------------------------------------------------------------------ TUNING
ARRIVE_RADIUS_M = 2.5        # GPS is only good to ~2-3 m, don't go much lower
NAV_SPEED = 45               # % PWM while driving straight; enough for COG acquisition
TURN_SPEED = 55              # % PWM while turning in place; higher torque for pivoting
TURN_DEADBAND_DEG = 20       # heading error below this: just keep driving
TURN_DEG_PER_SEC = 60.0      # CALIBRATE: measured pivot rate at TURN_SPEED
TURN_DAMPING = 0.8           # turn a bit less than computed to avoid overshoot
MAX_TURN_PULSE_S = 1.5
SETTLE_S = 0.4               # pause after stopping / turning

MIN_COG_SPEED = 0.15         # m/s; GPS COG is unreliable below rover-scale speed
COURSE_SETTLE_S = 2.5        # straight-driving time before trusting a course
COG_MAX_AGE_S = 3.0
HEADING_ACQUIRE_TIMEOUT_S = 15.0

FIX_MAX_AGE_S = 2.5
MAX_HDOP = 4.0
MIN_SATS = 4
GPS_LOSS_ABORT_S = 15.0

WAYPOINT_TIMEOUT_S = 300
MAX_WAYPOINT_DISTANCE_M = 2000   # typo protection (swapped lat/lon etc.)
MAX_QUEUE = 30
LOOP_DT = 0.1

# Navigation intentionally delegates these names to app.py's drive() function.
# This preserves the exact manual-control wiring even if the motor drivers use
# unusual polarity. If the app.py RIGHT control reduces heading in practice,
# swap the two values here; do not duplicate/re-map GPIO logic in this module.
TURN_CW_MOTION = "RIGHT"     # app.py manual-control command for increasing heading
TURN_CCW_MOTION = "LEFT"
# -------------------------------------------------------------------------


def distance_m(lat1, lon1, lat2, lon2):
    radius = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    a = max(0.0, min(1.0, a))
    return 2 * radius * math.asin(math.sqrt(a))


def bearing_deg(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360) % 360


def wrap180(angle):
    return (angle + 180) % 360 - 180


class NavAbort(Exception):
    pass


class Navigator:
    def __init__(self, drive_fn, take_sample_fn):
        """
        drive_fn(motion, speed)         -> moves / stops the rover
        take_sample_fn(stop_event)      -> (ok: bool, message: str); blocks
                                           until the actuator cycle finishes
        """
        self._drive = drive_fn
        self._take_sample = take_sample_fn
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread = None
        self._active = False
        self._queue = []
        self._state = "idle"
        self._message = "Add waypoints, then start the route."
        self._current = None
        self._telemetry = {}

    # ---------------------------------------------------------- queue
    def is_active(self):
        with self._lock:
            return self._active

    def add(self, lat, lon, sample=False, label=None):
        with self._lock:
            if self._active:
                return False, "Stop the route before editing the queue"
            try:
                lat, lon = float(lat), float(lon)
            except (TypeError, ValueError):
                return False, "Latitude and longitude must be numbers"
            if not (math.isfinite(lat) and math.isfinite(lon)) \
                    or abs(lat) > 90 or abs(lon) > 180:
                return False, "Coordinates out of range"
            if len(self._queue) >= MAX_QUEUE:
                return False, f"Queue is full ({MAX_QUEUE} waypoints)"

            fix = get_nav_state()
            if fix["has_fix"]:
                d = distance_m(fix["latitude"], fix["longitude"], lat, lon)
                if d > MAX_WAYPOINT_DISTANCE_M:
                    return False, (
                        f"That point is {d / 1000:.1f} km away. "
                        "Check the coordinates (latitude first, then longitude)."
                    )

            label = (str(label).strip()[:40] if label else "") or f"WP{len(self._queue) + 1}"
            self._queue.append({
                "label": label,
                "latitude": lat,
                "longitude": lon,
                "sample": bool(sample),
                "status": "pending",
            })
            return True, f"Added {label}"

    def remove(self, index):
        with self._lock:
            if self._active:
                return False, "Stop the route before editing the queue"
            if not isinstance(index, int) or not 0 <= index < len(self._queue):
                return False, "No such waypoint"
            removed = self._queue.pop(index)
            return True, f"Removed {removed['label']}"

    def clear(self):
        with self._lock:
            if self._active:
                return False, "Stop the route before editing the queue"
            self._queue.clear()
            self._state = "idle"
            self._message = "Queue cleared."
            self._current = None
            self._telemetry = {}
            return True, "Queue cleared"

    # ---------------------------------------------------------- control
    @staticmethod
    def _fix_usable(fix):
        if not fix["has_fix"] or fix["fix_age"] is None:
            return False
        if fix["fix_age"] > FIX_MAX_AGE_S:
            return False
        if fix["hdop"] is not None and fix["hdop"] > MAX_HDOP:
            return False
        if fix["sats"] is not None and fix["sats"] < MIN_SATS:
            return False
        return True

    def start(self):
        with self._lock:
            if self._active:
                return False, "A route is already running"
            if not self._queue:
                return False, "Add at least one waypoint first"
            if not self._fix_usable(get_nav_state()):
                return False, "No good GPS fix yet. Wait for a fix, then try again."

            if all(wp["status"] == "done" for wp in self._queue):
                for wp in self._queue:
                    wp["status"] = "pending"

            self._stop.clear()
            self._active = True
            self._state = "running"
            self._message = "Starting route…"
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()
            return True, "Route started"

    def stop(self, reason="Stopped by user"):
        self._stop.set()
        with self._lock:
            if self._active:
                self._message = reason
        # Make sure the wheels stop right now, don't wait for the thread.
        try:
            self._drive("STOP", 0)
        except Exception:
            pass

    # ---------------------------------------------------------- status
    def status(self):
        fix = get_nav_state()
        usable = self._fix_usable(fix)
        diag = get_gps_diagnostics()

        with self._lock:
            queue = []
            for index, wp in enumerate(self._queue):
                item = dict(wp)
                item["index"] = index
                item["distance_m"] = (
                    distance_m(fix["latitude"], fix["longitude"],
                               wp["latitude"], wp["longitude"])
                    if usable else None
                )
                queue.append(item)

            heading = None
            if (fix["course"] is not None
                    and fix["speed"] >= MIN_COG_SPEED
                    and time.time() - fix["course_time"] <= 5):
                heading = fix["course"]

            return {
                "state": self._state,
                "active": self._active,
                "message": self._message,
                "current": self._current,
                "queue": queue,
                "telemetry": dict(self._telemetry),
                "gps": {
                    "diagnosis": {k: diag[k] for k in ("code", "text")},
                    "usable": usable,
                    "has_fix": fix["has_fix"],
                    "latitude": fix["latitude"],
                    "longitude": fix["longitude"],
                    "fix_age": fix["fix_age"],
                    "sats": fix["sats"],
                    "hdop": fix["hdop"],
                    "speed": fix["speed"],
                    "heading": heading,
                },
            }

    def _set(self, state=None, message=None):
        with self._lock:
            if state:
                self._state = state
            if message:
                self._message = message

    # ---------------------------------------------------------- worker
    def _halt(self):
        self._drive("STOP", 0)

    def _pause(self, seconds):
        """Interruptible sleep. Returns True if a stop was requested."""
        return self._stop.wait(seconds)

    def _timed_move(self, motion, speed, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self._stop.is_set():
                break
            self._drive(motion, speed)
            self._stop.wait(LOOP_DT)
        self._halt()

    def _run(self):
        try:
            for index, wp in enumerate(self._queue):
                if wp["status"] == "done":
                    continue
                if self._stop.is_set():
                    break

                with self._lock:
                    self._current = index
                    wp["status"] = "current"

                self._go_to(wp)

                if self._stop.is_set():
                    with self._lock:
                        wp["status"] = "pending"
                    break

                if wp["sample"]:
                    self._set("sampling", f"Arrived at {wp['label']}. Taking soil sample…")
                    ok, msg = self._take_sample(self._stop)
                    if not ok:
                        raise NavAbort(f"Sampling failed at {wp['label']}: {msg}")

                with self._lock:
                    wp["status"] = "done"
                self._set("running", f"Reached {wp['label']}.")

            if self._stop.is_set():
                self._set("stopped", self._message or "Stopped")
            else:
                self._set("done", "Route complete.")

        except NavAbort as exc:
            self._set("error", str(exc))
        except Exception as exc:                      # never leave motors running
            self._set("error", f"Navigation error: {exc}")
        finally:
            try:
                self._halt()
            except Exception:
                pass
            with self._lock:
                for wp in self._queue:
                    if wp["status"] == "current":
                        wp["status"] = "pending"
                self._active = False
                self._current = None

    def _heading(self, fix, forward_since):
        """GPS course, but only if we've been driving straight long enough."""
        if forward_since is None or fix["course"] is None:
            return None
        if fix["speed"] < MIN_COG_SPEED:
            return None
        if fix["course_time"] < forward_since + COURSE_SETTLE_S:
            return None
        if time.time() - fix["course_time"] > COG_MAX_AGE_S:
            return None
        return fix["course"]

    def _go_to(self, wp):
        started = time.monotonic()
        forward_since = None
        acquire_since = None
        gps_lost_since = None

        while not self._stop.is_set():
            fix = get_nav_state()

            # ---- GPS health
            if not self._fix_usable(fix):
                self._halt()
                forward_since = None
                acquire_since = None
                if gps_lost_since is None:
                    gps_lost_since = time.monotonic()
                if time.monotonic() - gps_lost_since > GPS_LOSS_ABORT_S:
                    raise NavAbort("GPS fix lost for too long. Route aborted.")
                self._set("waiting_gps", "Waiting for a good GPS fix…")
                self._pause(0.5)
                continue
            gps_lost_since = None

            # ---- geometry
            dist = distance_m(fix["latitude"], fix["longitude"],
                              wp["latitude"], wp["longitude"])
            target = bearing_deg(fix["latitude"], fix["longitude"],
                                 wp["latitude"], wp["longitude"])

            if dist > MAX_WAYPOINT_DISTANCE_M:
                raise NavAbort(f"{wp['label']} is {dist / 1000:.1f} km away. Check the coordinates.")
            if time.monotonic() - started > WAYPOINT_TIMEOUT_S:
                raise NavAbort(f"Timed out heading to {wp['label']}.")

            if dist <= ARRIVE_RADIUS_M:
                self._halt()
                with self._lock:
                    self._telemetry = {"distance_m": dist, "bearing_deg": target}
                return

            heading = self._heading(fix, forward_since)
            error = wrap180(target - heading) if heading is not None else None

            with self._lock:
                self._telemetry = {
                    "distance_m": dist,
                    "bearing_deg": target,
                    "heading_deg": heading,
                    "error_deg": error,
                }

            # ---- don't know which way we face yet: drive straight to find out
            if heading is None:
                if acquire_since is None:
                    acquire_since = time.monotonic()
                elif time.monotonic() - acquire_since > HEADING_ACQUIRE_TIMEOUT_S:
                    raise NavAbort(
                        "Can't work out which way the rover is facing. "
                        f"Is it actually moving? (needs about {MIN_COG_SPEED:.2f} m/s)"
                    )
                if forward_since is None:
                    forward_since = time.time()
                self._set("running", f"Heading to {wp['label']}: finding direction…")
                self._drive("FORWARD", NAV_SPEED)
                self._pause(LOOP_DT)
                continue
            acquire_since = None

            # ---- facing the wrong way: stop, turn in place, then re-measure
            if abs(error) > TURN_DEADBAND_DEG:
                self._halt()
                self._set("running", f"Turning {abs(error):.0f}° toward {wp['label']}…")
                if self._pause(SETTLE_S):
                    break
                pulse = min(abs(error) * TURN_DAMPING / TURN_DEG_PER_SEC, MAX_TURN_PULSE_S)
                motion = TURN_CW_MOTION if error > 0 else TURN_CCW_MOTION
                self._timed_move(motion, TURN_SPEED, pulse)
                forward_since = None          # heading is stale after turning
                if self._pause(SETTLE_S):
                    break
                continue

            # ---- on course: keep going
            self._set("running", f"Heading to {wp['label']}: {dist:.1f} m to go")
            self._drive("FORWARD", NAV_SPEED)
            self._pause(LOOP_DT)

        self._halt()
