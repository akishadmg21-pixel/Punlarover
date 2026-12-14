
import time
import lgpio

RPWM = 17
LPWM = 4
R_EN = 27
L_EN = 26

PWM_FREQ = 1000
DUTY = 10
MAX_SECONDS = 20

chip = None

try:
    chip = lgpio.gpiochip_open(0)

    for pin in (RPWM, LPWM, R_EN, L_EN):
        lgpio.gpio_claim_output(chip, pin, 0)

    input("Press Enter to retract. Keep clear of moving parts...")

    lgpio.gpio_write(chip, R_EN, 1)
    lgpio.gpio_write(chip, L_EN, 1)

    lgpio.tx_pwm(chip, RPWM, PWM_FREQ, 0)
    lgpio.tx_pwm(chip, LPWM, PWM_FREQ, DUTY)

    time.sleep(MAX_SECONDS)

finally:
    if chip is not None:
        for pin in (RPWM, LPWM):
            try:
                lgpio.tx_pwm(chip, pin, PWM_FREQ, 0)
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

        lgpio.gpiochip_close(chip)

    print("Retract script stopped.")

