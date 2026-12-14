import json
import time
import threading
from gps_reader import start_gps, get_gps_fix, get_gps_diagnostics
from navigation import Navigator
from datetime import datetime
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from tree_recommender import RecommendationInputError, recommend_tree, recommend_trees

import lgpio
from pymodbus.client import ModbusSerialClient

HOST = "0.0.0.0"
PORT = 8080
PWM_FREQ = 1000
DEFAULT_SPEED = 30
MAX_DRIVE_SPEED = 100  # hard cap on drive PWM %; also the slider maximum in index.html
COMMAND_TIMEOUT = 0.3
WATCHDOG_INTERVAL = 0.05

# BCM GPIO numbering
LEFT_RPWM = 16
LEFT_LPWM = 20
LEFT_REN = 21
LEFT_LEN = 24

RIGHT_RPWM = 12
RIGHT_LPWM = 13
RIGHT_REN = 5
RIGHT_LEN = 6


# Linear actuator: BTS7960 / IBT-2
ACTUATOR_RPWM = 17
ACTUATOR_LPWM = 4
ACTUATOR_REN = 27
ACTUATOR_LEN = 26

ACTUATOR_DUTY = 45  # 45% PWM; supervise all motion.
ACTUATOR_EXTEND_SECONDS = 20
ACTUATOR_PAUSE_SECONDS = 5
ACTUATOR_RETRACT_MAX_SECONDS = 20

ACTUATOR_PINS = [
    ACTUATOR_RPWM,
    ACTUATOR_LPWM,
    ACTUATOR_REN,
    ACTUATOR_LEN,
]

actuator_lock = threading.Lock()
actuator_state_lock = threading.Lock()
actuator_state = {
    "state": "idle",
    "message": "Ready",
    "sample": None,
    "error": None,
}


# Original physical mounting orientation:
# left RPWM = forward; right RPWM = backward
PINS = [
    LEFT_RPWM, LEFT_LPWM, LEFT_REN, LEFT_LEN,
    RIGHT_RPWM, RIGHT_LPWM, RIGHT_REN, RIGHT_LEN
]

chip = lgpio.gpiochip_open(0)
lock = threading.RLock()
last_command = 0.0
current_motion = "STOP"
current_speed = DEFAULT_SPEED

SAMPLE_FILE = Path("/home/pi/rover/soil_readings.jsonl")
FOLDER_FILE = Path("/home/pi/rover/soil_folders.json")
start_gps()

# Guards every read/write of SAMPLE_FILE and folder organization metadata.
samples_lock = threading.RLock()


def read_folders():
    with samples_lock:
        if not FOLDER_FILE.exists():
            return []
        with FOLDER_FILE.open("r", encoding="utf-8") as file:
            data = json.load(file)
        if not isinstance(data, list):
            raise ValueError("Invalid folder data")
        return data


def write_folders(folders):
    with samples_lock:
        temp_file = FOLDER_FILE.with_suffix(".json.tmp")
        with temp_file.open("w", encoding="utf-8") as file:
            json.dump(folders, file, ensure_ascii=False, indent=2)
            file.write("\n")
        temp_file.replace(FOLDER_FILE)


def clean_folder_name(value):
    if not isinstance(value, str):
        raise ValueError("Folder name is required")
    name = " ".join(value.split()).strip()
    if not name:
        raise ValueError("Folder name is required")
    if len(name) > 48:
        raise ValueError("Folder name must be 48 characters or fewer")
    return name


def find_folder(folders, folder_id):
    return next((folder for folder in folders if folder.get("id") == folder_id), None)


def next_folder_id(folders):
    highest_id = 0
    for folder in folders:
        value = str(folder.get("id", ""))
        if value.startswith("F-") and value[2:].isdigit():
            highest_id = max(highest_id, int(value[2:]))
    return f"F-{highest_id + 1:04d}"


def ec_from_raw(raw):
    """Same conversion used when a sample is taken."""
    return (float(raw) / 10) / 1000


def read_samples():
    samples = []
    with samples_lock:
        if SAMPLE_FILE.exists():
            with SAMPLE_FILE.open("r", encoding="utf-8") as file:
                for line in file:
                    if line.strip():
                        try:
                            samples.append(json.loads(line))
                        except json.JSONDecodeError:
                            continue
    return samples


def write_samples(samples):
    with samples_lock:
        temp_file = SAMPLE_FILE.with_suffix(".jsonl.tmp")
        with temp_file.open("w", encoding="utf-8") as file:
            for sample in samples:
                file.write(json.dumps(sample) + "\n")
        temp_file.replace(SAMPLE_FILE)


def next_sample_id():
    highest_id = 0

    if SAMPLE_FILE.exists():
        with SAMPLE_FILE.open("r", encoding="utf-8") as file:
            for line in file:
                if not line.strip():
                    continue

                try:
                    sample = json.loads(line)
                    sample_id = str(sample.get("sample_id", ""))
                    if sample_id.startswith("PR-"):
                        number = sample_id[3:]
                        if number.isdigit():
                            highest_id = max(highest_id, int(number))
                except json.JSONDecodeError:
                    continue

    return f"PR-{highest_id + 1:04d}"


def read_soil_sensor():
    client = ModbusSerialClient(
        port="/dev/ttyUSB0",
        baudrate=4800,
        bytesize=8,
        parity="N",
        stopbits=1,
        timeout=2,
    )

    try:
        if not client.connect():
            raise RuntimeError("Could not connect to soil sensor")

        result = client.read_holding_registers(
            address=0,
            count=4,
            device_id=1,
        )

        if result.isError():
            raise RuntimeError(f"Modbus read failed: {result}")

        values = result.registers

        return {
            "moisture": values[0] / 10,
            "temperature": values[1] / 10,
            "ec_raw": values[2],
            "ec": (values[2] / 10) / 1000,
            "ph": values[3] / 10,
        }
    finally:
        client.close()

def take_soil_sample():
    """Read and persist one soil sample.

    Probe movement is handled by the actuator cycle; manual sensor tests call
    this function directly and therefore do not move the probe.
    """
    readings = read_soil_sensor()

    # Hold the lock across ID creation and the write so IDs never collide.
    with samples_lock:
        sample = {
            "sample_id": next_sample_id(),
            "timestamp": datetime.now().astimezone().isoformat(
                timespec="seconds"
            ),
            **readings,
            **get_gps_fix(),
        }

        with SAMPLE_FILE.open("a", encoding="utf-8") as file:
            file.write(json.dumps(sample) + "\n")

    return sample


def setup_gpio():
    for pin in PINS + ACTUATOR_PINS:
        lgpio.gpio_claim_output(chip, pin, 0)

    for pin in (LEFT_REN, LEFT_LEN, RIGHT_REN, RIGHT_LEN):
        lgpio.gpio_write(chip, pin, 1)

    actuator_stop()
    stop_motors()


def pwm_off(pin):
    """Stop PWM safely across lgpio builds with different zero-frequency behavior."""
    try:
        lgpio.tx_pwm(chip, pin, PWM_FREQ, 0)
    except Exception:
        # Some lgpio environments reject frequency=0; the GPIO low write is
        # still attempted in all cases.
        try:
            lgpio.tx_pwm(chip, pin, 0, 0)
        except Exception:
            pass
    try:
        lgpio.gpio_write(chip, pin, 0)
    except Exception as exc:
        print(f"GPIO {pin} stop warning: {exc}")


def set_actuator_state(state=None, message=None, sample=None, error=None,
                       update_sample=False):
    with actuator_state_lock:
        if state is not None:
            actuator_state["state"] = state
        if message is not None:
            actuator_state["message"] = message
        if error is not None or state in ("idle", "extending", "sampling", "waiting", "retracting", "done"):
            actuator_state["error"] = error
        if update_sample:
            actuator_state["sample"] = sample


def get_actuator_state():
    with actuator_state_lock:
        return dict(actuator_state)


def actuator_stop():
    # Stop both direction outputs before disabling the BTS7960 driver.
    pwm_off(ACTUATOR_RPWM)
    pwm_off(ACTUATOR_LPWM)
    try:
        lgpio.gpio_write(chip, ACTUATOR_REN, 0)
        lgpio.gpio_write(chip, ACTUATOR_LEN, 0)
    except Exception as exc:
        print(f"Actuator enable-pin stop warning: {exc}")


def actuator_move(direction, seconds):
    if direction == "EXTEND":
        active_pin = ACTUATOR_RPWM
        inactive_pin = ACTUATOR_LPWM
    elif direction == "RETRACT":
        active_pin = ACTUATOR_LPWM
        inactive_pin = ACTUATOR_RPWM
    else:
        raise ValueError("Unknown actuator direction")

    # Clear the opposite direction before enabling the bridge.
    pwm_off(inactive_pin)
    lgpio.gpio_write(chip, ACTUATOR_REN, 1)
    lgpio.gpio_write(chip, ACTUATOR_LEN, 1)
    try:
        lgpio.tx_pwm(chip, active_pin, PWM_FREQ, ACTUATOR_DUTY)
        time.sleep(max(0, seconds))
    finally:
        pwm_off(active_pin)


def actuator_cycle_worker():
    extension_attempted = False
    cycle_error = None
    set_actuator_state("extending", "Extending probe…", update_sample=True, sample=None)
    try:
        print("Actuator: extending")
        extension_attempted = True
        actuator_move("EXTEND", ACTUATOR_EXTEND_SECONDS)

        pause_started = time.monotonic()
        set_actuator_state("sampling", "Taking soil reading…")
        print("Actuator: taking automatic soil sample")
        try:
            sample = take_soil_sample()
            set_actuator_state("waiting", f"Soil sample {sample['sample_id']} saved. Waiting…",
                               sample=sample, update_sample=True)
            print(f"Soil sample saved: {sample['sample_id']}")
        except Exception as exc:
            cycle_error = f"Soil sampling failed: {exc}"
            set_actuator_state("waiting", cycle_error, error=cycle_error)
            print(cycle_error)

        remaining = ACTUATOR_PAUSE_SECONDS - (time.monotonic() - pause_started)
        if remaining > 0:
            print("Actuator: waiting")
            time.sleep(remaining)
    except Exception as exc:
        cycle_error = f"Actuator cycle error: {exc}"
        set_actuator_state(message=cycle_error, error=cycle_error)
        print(cycle_error)
    finally:
        try:
            if extension_attempted:
                set_actuator_state("retracting", "Retracting probe…", error=cycle_error)
                print("Actuator: retracting")
                actuator_move("RETRACT", ACTUATOR_RETRACT_MAX_SECONDS)
        except Exception as exc:
            cycle_error = f"Actuator retract failed: {exc}"
            set_actuator_state(message=cycle_error, error=cycle_error)
            print(cycle_error)
        finally:
            actuator_stop()
            set_actuator_state(
                "error" if cycle_error else "done",
                cycle_error if cycle_error else "Cycle complete. Probe retracted.",
                error=cycle_error,
            )
            actuator_lock.release()
            print("Actuator cycle finished")

def side_stop(rpwm, lpwm):
    lgpio.tx_pwm(chip, rpwm, PWM_FREQ, 0)
    lgpio.tx_pwm(chip, lpwm, PWM_FREQ, 0)


def side_drive(rpwm, lpwm, direction, speed):
    duty = max(0, min(100, int(speed)))
    if direction == "RPWM":
        lgpio.tx_pwm(chip, lpwm, PWM_FREQ, 0)
        lgpio.tx_pwm(chip, rpwm, PWM_FREQ, duty)
    elif direction == "LPWM":
        lgpio.tx_pwm(chip, rpwm, PWM_FREQ, 0)
        lgpio.tx_pwm(chip, lpwm, PWM_FREQ, duty)
    else:
        side_stop(rpwm, lpwm)


def stop_motors():
    global current_motion
    side_stop(LEFT_RPWM, LEFT_LPWM)
    side_stop(RIGHT_RPWM, RIGHT_LPWM)
    current_motion = "STOP"


def drive(motion, speed):
    global current_motion, current_speed, last_command

    speed = max(0, min(MAX_DRIVE_SPEED, int(speed)))
    directions = {
        "FORWARD": ("RPWM", "LPWM"),
        "BACKWARD": ("LPWM", "RPWM"),
        "LEFT": ("RPWM", "RPWM"),
        "RIGHT": ("LPWM", "LPWM"),
        "STOP": (None, None),
    }

    if motion not in directions:
        raise ValueError("Unknown motion")

    with lock:
        left, right = directions[motion]
        if motion == "STOP" or speed == 0:
            stop_motors()
        else:
            side_drive(LEFT_RPWM, LEFT_LPWM, left, speed)
            side_drive(RIGHT_RPWM, RIGHT_LPWM, right, speed)
            current_motion = motion
            current_speed = speed
        last_command = time.monotonic()


def watchdog():
    while True:
        time.sleep(WATCHDOG_INTERVAL)
        with lock:
            if current_motion != "STOP" and (
                time.monotonic() - last_command > COMMAND_TIMEOUT
            ):
                stop_motors()


def nav_take_sample(stop_event):
    """Run one full actuator cycle for the navigator and wait for it to end.

    A stop request does NOT interrupt the cycle: the probe always finishes
    its own retract before anything else happens.
    """
    if not actuator_lock.acquire(blocking=False):
        return False, "Actuator is busy"

    try:
        set_actuator_state("starting", "Starting actuator cycle…",
                           update_sample=True, sample=None)
        worker = threading.Thread(target=actuator_cycle_worker, daemon=True)
        worker.start()
    except Exception as exc:
        actuator_stop()
        set_actuator_state("error", f"Could not start actuator: {exc}", error=str(exc))
        actuator_lock.release()
        return False, str(exc)

    while worker.is_alive():
        worker.join(0.25)

    state = get_actuator_state()
    if state.get("state") == "error":
        return False, state.get("message") or "Actuator error"
    return True, "Sample taken"


# Navigation uses this exact drive callback, so its LEFT/RIGHT commands inherit
# the same unusual driver polarity as the manual Control-page buttons.
navigator = Navigator(drive, nav_take_sample)


class Handler(BaseHTTPRequestHandler):
    def send_json(self, status, data):
        payload = json.dumps(data).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            page = Path("/home/pi/rover/static/index.html").read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(page)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(page)

        elif self.path == "/map.html":
            page = Path("/home/pi/rover/static/map.html").read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(page)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(page)

        elif self.path == "/history.html":
            page = Path("/home/pi/rover/static/history.html").read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(page)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(page)

        elif self.path == "/history":
            try:
                with samples_lock:
                    samples = read_samples()

                    # Give older records permanent IDs before allowing deletion.
                    changed = False
                    for index, sample in enumerate(samples, start=1):
                        if not sample.get("sample_id"):
                            sample["sample_id"] = f"LEGACY-{index:04d}"
                            changed = True

                    # Save assigned IDs so they remain stable after deletions.
                    if changed:
                        write_samples(samples)

                # Older samples may not have converted EC saved yet.
                for sample in samples:
                    if sample.get("ec") is None and sample.get("ec_raw") is not None:
                        try:
                            sample["ec"] = ec_from_raw(sample["ec_raw"])
                        except (TypeError, ValueError):
                            sample["ec"] = None

                samples.reverse()

                self.send_json(200, {
                    "status": "ok",
                    "count": len(samples),
                    "samples": samples,
                    "folders": read_folders(),
                })
            except OSError as exc:
                self.send_json(500, {
                    "status": "error",
                    "error": str(exc),
                })

        elif self.path == "/gps-status":
            self.send_json(200, {"status": "ok", **get_gps_diagnostics()})
        elif self.path == "/nav-status":
            self.send_json(200, {"status": "ok", **navigator.status()})
        elif self.path == "/actuator-status":
            self.send_json(200, {"status": "ok", **get_actuator_state()})
        elif self.path == "/health":
            self.send_json(200, {
                "status": "ok",
                "motion": current_motion,
                "speed": current_speed,
            })
        elif self.path == "/soil":
            try:
                readings = read_soil_sensor()
                self.send_json(200, {
                    "status": "ok",
                    "readings": readings,
                })
            except Exception as exc:
                self.send_json(503, {
                    "status": "error",
                    "error": str(exc),
                })
        else:
            self.send_json(404, {"status": "error", "error": "not found"})

    def do_OPTIONS(self):
        self.send_response(204)
        self.end_headers()

    def handle_nav_post(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length < 0 or length > 4096:
                raise ValueError("Invalid request size")
            data = json.loads(self.rfile.read(length)) if length else {}
            if not isinstance(data, dict):
                raise ValueError("Expected a JSON object")
        except (ValueError, json.JSONDecodeError) as exc:
            self.send_json(400, {"status": "error", "error": str(exc)})
            return

        if self.path == "/nav-queue":
            action = data.get("action")
            if action == "add":
                ok, msg = navigator.add(
                    data.get("latitude"), data.get("longitude"),
                    data.get("sample", False), data.get("label"),
                )
            elif action == "remove":
                ok, msg = navigator.remove(data.get("index"))
            elif action == "clear":
                ok, msg = navigator.clear()
            else:
                ok, msg = False, "Unknown queue action"
        elif self.path == "/nav-start":
            with lock:
                moving = current_motion != "STOP"
            if moving:
                ok, msg = False, "Stop the rover before starting a route"
            elif actuator_lock.locked():
                ok, msg = False, "Actuator cycle in progress"
            else:
                ok, msg = navigator.start()
        elif self.path == "/nav-stop":
            navigator.stop("Stopped by user")
            ok, msg = True, "Stopped"
        else:
            self.send_json(404, {"status": "error", "error": "not found"})
            return

        if ok:
            self.send_json(200, {"status": "ok", "message": msg})
        else:
            self.send_json(400, {"status": "error", "error": msg})

    def do_POST(self):

        if self.path.startswith("/nav-"):
            self.handle_nav_post()
            return

        if self.path == "/actuator-cycle":
            if navigator.is_active():
                self.send_json(409, {
                    "status": "error",
                    "error": "Autonomous route running. Press STOP first.",
                })
                return

            if not actuator_lock.acquire(blocking=False):
                self.send_json(409, {
                    "status": "error",
                    "error": "Actuator cycle already running",
                })
                return

            with lock:
                if current_motion != "STOP":
                    actuator_lock.release()
                    self.send_json(409, {
                        "status": "error",
                        "error": "Stop the rover before using the actuator",
                    })
                    return

            try:
                set_actuator_state("starting", "Starting actuator cycle…", update_sample=True, sample=None)
                threading.Thread(
                    target=actuator_cycle_worker,
                    daemon=True,
                ).start()

                self.send_json(202, {
                    "status": "ok",
                    "message": "Actuator cycle started",
                })
            except Exception as exc:
                actuator_stop()
                set_actuator_state("error", f"Could not start actuator: {exc}", error=str(exc))
                actuator_lock.release()
                self.send_json(500, {
                    "status": "error",
                    "error": str(exc),
                })
            return

        if self.path == "/recommend":
            try:
                length = int(self.headers.get("Content-Length", "0"))

                if length <= 0 or length > 4096:
                    self.send_json(400, {
                        "status": "error",
                        "error": "Invalid request size",
                    })
                    return

                data = json.loads(self.rfile.read(length))
                sample_id = data.get("sample_id")

                if not isinstance(sample_id, str) or not sample_id:
                    self.send_json(400, {
                        "status": "error",
                        "error": "A valid sample_id is required",
                    })
                    return

                samples = read_samples()

                sample = next(
                    (s for s in samples
                     if s.get("sample_id") == sample_id),
                    None,
                )

                if sample is None:
                    self.send_json(404, {
                        "status": "error",
                        "error": "Sample not found",
                    })
                    return

                # Support older samples that don't have converted EC yet.
                if sample.get("ec") is None and sample.get("ec_raw") is not None:
                    sample["ec"] = ec_from_raw(sample["ec_raw"])

                result = recommend_trees(sample, top_n=5)
                recommendation = recommend_tree(sample)

                self.send_json(200, {
                    "status": "ok",
                    "sample_id": sample_id,
                    "recommendation": recommendation,
                    "recommendations": result["recommendations"],
                    "metadata": result["metadata"],
                    "disclaimer": result["disclaimer"],
                })

            except (RecommendationInputError, ValueError, TypeError, json.JSONDecodeError) as exc:
                self.send_json(400, {
                    "status": "error",
                    "error": str(exc),
                })
            except OSError as exc:
                self.send_json(500, {
                    "status": "error",
                    "error": str(exc),
                })
            return

        if self.path == "/manage-folders":
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if length <= 0 or length > 4096:
                    raise ValueError("Invalid request size")
                data = json.loads(self.rfile.read(length))
                if not isinstance(data, dict):
                    raise ValueError("Expected a JSON object")

                action = data.get("action")
                with samples_lock:
                    folders = read_folders()

                    if action == "create":
                        name = clean_folder_name(data.get("name"))
                        if any(folder.get("name", "").casefold() == name.casefold()
                               for folder in folders):
                            raise ValueError("A folder with that name already exists")
                        folder = {
                            "id": next_folder_id(folders),
                            "name": name,
                            "created_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                        }
                        folders.append(folder)
                    elif action == "rename":
                        folder_id = data.get("folder_id")
                        folder = find_folder(folders, folder_id)
                        if folder is None:
                            self.send_json(404, {
                                "status": "error", "error": "Folder not found"
                            })
                            return
                        name = clean_folder_name(data.get("name"))
                        if any(other.get("id") != folder_id and
                               other.get("name", "").casefold() == name.casefold()
                               for other in folders):
                            raise ValueError("A folder with that name already exists")
                        folder["name"] = name
                    elif action == "assign":
                        sample_ids = data.get("sample_ids")
                        if sample_ids is None:
                            sample_id = data.get("sample_id")
                            sample_ids = [sample_id] if sample_id else []
                        folder_id = data.get("folder_id")
                        if not isinstance(sample_ids, list) or not sample_ids or \
                           any(not isinstance(item, str) or not item for item in sample_ids):
                            raise ValueError("At least one valid sample_id is required")
                        if len(set(sample_ids)) != len(sample_ids):
                            raise ValueError("Duplicate sample IDs are not allowed")
                        if folder_id and find_folder(folders, folder_id) is None:
                            raise ValueError("Folder not found")
                        samples = read_samples()
                        matches = [item for item in samples
                                   if item.get("sample_id") in sample_ids]
                        if len(matches) != len(sample_ids):
                            self.send_json(404, {
                                "status": "error", "error": "One or more samples were not found"
                            })
                            return
                        for sample in matches:
                            if folder_id:
                                sample["folder_id"] = folder_id
                            else:
                                sample.pop("folder_id", None)
                        write_samples(samples)
                        self.send_json(200, {
                            "status": "ok", "updated": len(matches)
                        })
                        return
                    else:
                        raise ValueError("Unknown folder action")

                    write_folders(folders)

                self.send_json(200, {"status": "ok", "folders": folders})
            except (OSError, TypeError, ValueError, json.JSONDecodeError) as exc:
                self.send_json(400, {
                    "status": "error",
                    "error": str(exc),
                })
            return

        if self.path == "/sample":
            try:
                sample = take_soil_sample()
                self.send_json(200, {
                    "status": "ok",
                    "sample": sample,
                })
            except Exception as exc:
                self.send_json(503, {
                    "status": "error",
                    "error": str(exc),
                })
            return


        if self.path in ("/delete-sample", "/clear-history"):
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if length <= 0 or length > 4096:
                    self.send_json(400, {
                        "status": "error",
                        "error": "Invalid request size",
                    })
                    return

                data = json.loads(self.rfile.read(length))

                if self.path == "/clear-history":
                    if data.get("confirm") is not True:
                        self.send_json(400, {
                            "status": "error",
                            "error": "Confirmation required",
                        })
                        return
                    with samples_lock:
                        removed_count = len(read_samples())
                        SAMPLE_FILE.write_text("", encoding="utf-8")
                    self.send_json(200, {
                        "status": "ok",
                        "deleted": removed_count,
                    })
                    return

                sample_ids = data.get("sample_ids")
                if sample_ids is None:
                    sample_id = data.get("sample_id")
                    sample_ids = [sample_id] if sample_id else []
                if not isinstance(sample_ids, list) or not sample_ids or \
                   any(not isinstance(item, str) or not item for item in sample_ids):
                    raise ValueError("At least one valid sample_id is required")
                requested_ids = set(sample_ids)
                if len(requested_ids) != len(sample_ids):
                    raise ValueError("Duplicate sample IDs are not allowed")

                with samples_lock:
                    samples = read_samples()
                    found_ids = {sample.get("sample_id") for sample in samples}
                    if not requested_ids.issubset(found_ids):
                        self.send_json(404, {
                            "status": "error",
                            "error": "One or more samples were not found",
                        })
                        return
                    remaining = [
                        sample for sample in samples
                        if sample.get("sample_id") not in requested_ids
                    ]
                    matched_count = len(samples) - len(remaining)
                    write_samples(remaining)

                self.send_json(200, {
                    "status": "ok",
                    "deleted": matched_count,
                    "sample_ids": sample_ids,
                })
            except (OSError, json.JSONDecodeError, ValueError) as exc:
                self.send_json(500, {
                    "status": "error",
                    "error": str(exc),
                })
            return

        if self.path == "/shutdown":
            navigator.stop("Rover shutting down")
            stop_motors()
            self.send_json(200, {"status": "shutting down"})
            threading.Thread(
                target=lambda: __import__("subprocess").run(
                    ["sudo", "/usr/sbin/shutdown", "-h", "now"]
                ),
                daemon=True,
            ).start()
            return

        if self.path != "/command":
            self.send_json(404, {"status": "error", "error": "not found"})
            return

        if navigator.is_active():
            # While a route runs only STOP is accepted, and it cancels the route.
            try:
                length = int(self.headers.get("Content-Length", "0"))
                data = json.loads(self.rfile.read(length)) if 0 < length <= 4096 else {}
            except (ValueError, json.JSONDecodeError):
                data = {}

            if isinstance(data, dict) and str(data.get("motion", "")).upper() == "STOP":
                navigator.stop("Stopped by user")
                self.send_json(200, {
                    "status": "ok",
                    "motion": current_motion,
                    "speed": current_speed,
                })
            else:
                self.send_json(409, {
                    "status": "error",
                    "error": "Autonomous route running. Press STOP first.",
                })
            return

        if actuator_lock.locked():
            self.send_json(409, {
                "status": "error",
                "error": "Actuator cycle in progress",
            })
            return

        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0 or length > 4096:
                raise ValueError("Invalid request size")
            data = json.loads(self.rfile.read(length))
            motion = str(data.get("motion", "STOP")).upper()
            speed = int(data.get("speed", DEFAULT_SPEED))
            drive(motion, speed)
            self.send_json(200, {
                "status": "ok",
                "motion": current_motion,
                "speed": current_speed,
            })
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            stop_motors()
            self.send_json(400, {"status": "error", "error": str(exc)})
        except Exception as exc:
            try:
                stop_motors()
            except Exception:
                pass
            print(f"Motor command error: {exc}")
            self.send_json(500, {"status": "error", "error": "Motor command failed; check server log"})

    def log_message(self, fmt, *args):
        print("%s - %s" % (self.address_string(), fmt % args))


if __name__ == "__main__":
    setup_gpio()
    threading.Thread(target=watchdog, daemon=True).start()
    print(f"PunlaRover server starting on port {PORT}")
    try:
        ThreadingHTTPServer((HOST, PORT), Handler).serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        navigator.stop("Server stopping")
        stop_motors()
        lgpio.gpiochip_close(chip)