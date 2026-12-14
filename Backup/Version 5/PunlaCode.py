"""Compatibility launcher for the rover application.

Historically this file duplicated app.py. Keep app.py as the single source of
truth and run this file only when an older command still references PunlaCode.py.
"""

from app import *  # noqa: F401,F403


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
