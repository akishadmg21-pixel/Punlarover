"""Retract the PunlaRover linear actuator for 5 seconds at 40% PWM.

Run on the Raspberry Pi only after confirming the mechanism is clear.
The script always disables actuator outputs when it exits or is interrupted.
"""

import time

import lgpio


RPWM = 17
LPWM = 4
R_EN = 27
L_EN = 26
PWM_FREQ = 1000
RETRACT_DUTY = 40
RETRACT_SECONDS = 5


def stop_actuator(chip):
    """Stop PWM before disabling the motor bridge."""
    for pin in (RPWM, LPWM):
        try:
            lgpio.tx_pwm(chip, pin, PWM_FREQ, 0)
        except Exception:
            try:
                lgpio.tx_pwm(chip, pin, 0, 0)
            except Exception:
                pass
        try:
            lgpio.gpio_write(chip, pin, 0)
        except Exception:
            pass

    for pin in (R_EN, L_EN):
        try:
            lgpio.gpio_write(chip, pin, 0)
        except Exception:
            pass


def main():
    chip = None
    try:
        chip = lgpio.gpiochip_open(0)
        for pin in (RPWM, LPWM, R_EN, L_EN):
            lgpio.gpio_claim_output(chip, pin, 0)

        input("Press Enter to retract for 5 seconds. Keep clear of moving parts...")
        stop_actuator(chip)
        lgpio.gpio_write(chip, R_EN, 1)
        lgpio.gpio_write(chip, L_EN, 1)
        lgpio.tx_pwm(chip, LPWM, PWM_FREQ, RETRACT_DUTY)

        print("Retracting at 40% for 5 seconds. Press Ctrl+C to stop immediately.")
        time.sleep(RETRACT_SECONDS)
    finally:
        if chip is not None:
            stop_actuator(chip)
            try:
                lgpio.gpiochip_close(chip)
            except Exception:
                pass
        print("Actuator stopped.")


if __name__ == "__main__":
    main()
