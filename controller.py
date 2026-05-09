import pygame
import serial
import time
import sys


# =========================
# Innstillinger
# =========================
SERIAL_PORT = "COM10"      # Windows eksempel: "COM5"
# SERIAL_PORT = "/dev/ttyACM0"  # Linux eksempel
# SERIAL_PORT = "/dev/tty.usbmodemXXXX"  # Mac eksempel

BAUD_RATE = 115200

SEND_INTERVAL = 0.05  # 0.05 s = 20 Hz. Mye raskere enn 400 ms.

DEADZONE = 0.08

MAX_GEAR = 100
MIN_GEAR = 20

# Juster disse etter hvordan Cepter-kontrolleren mapper aksene dine
AXIS_LEFT_X = 0
AXIS_LEFT_Y = 1
AXIS_RIGHT_X = 2
AXIS_RIGHT_Y = 3

# Noen kontrollere har triggere som akser, andre som knapper.
# Dette scriptet bruker knapper til gear.
BUTTON_GEAR_UP = 5
BUTTON_GEAR_DOWN = 4
BUTTON_ESTOP = 1      # Eksempel: B / sirkel / høyre knapp, avhengig av kontroller
BUTTON_ARM = 0        # Eksempel: A / kryss


# =========================
# Hjelpefunksjoner
# =========================
def apply_deadzone(value: float, deadzone: float = DEADZONE) -> float:
    if abs(value) < deadzone:
        return 0.0
    return value


def clamp(value: int, low: int, high: int) -> int:
    return max(low, min(high, value))


def axis_to_percent(value: float, invert: bool = False) -> int:
    if invert:
        value = -value

    value = apply_deadzone(value)
    return clamp(int(value * 100), -100, 100)


def mix_tank_drive(throttle: int, steer: int, gear: int) -> tuple[int, int]:
    """
    Lager motorA og motorB fra throttle og steer.

    throttle: -100 til 100
    steer:    -100 til 100
    gear:      0 til 100

    Gear skalerer maks motorpådrag.
    """
    scale = gear / 100.0

    left = throttle + steer
    right = throttle - steer

    left = int(left * scale)
    right = int(right * scale)

    left = clamp(left, -100, 100)
    right = clamp(right, -100, 100)

    return left, right


# =========================
# Start pygame/kontroller
# =========================
pygame.init()
pygame.joystick.init()

if pygame.joystick.get_count() == 0:
    print("Fant ingen kontroller. Koble til Cepter-kontrolleren og prøv igjen.")
    sys.exit(1)

controller = pygame.joystick.Joystick(0)
controller.init()

print("Kontroller funnet:")
print(f"Navn: {controller.get_name()}")
print(f"Akser: {controller.get_numaxes()}")
print(f"Knapper: {controller.get_numbuttons()}")
print()


# =========================
# Start serial
# =========================
try:
    arduino = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.01)
    time.sleep(2.0)  # Arduino resetter ofte når serial åpnes
except serial.SerialException as e:
    print(f"Klarte ikke åpne serial-port {SERIAL_PORT}: {e}")
    sys.exit(1)

print(f"Koblet til Arduino på {SERIAL_PORT} @ {BAUD_RATE}")
print("Trykk CTRL + C for å avslutte.")
print()


gear = 40
last_send = 0
last_gear_button_time = 0
GEAR_STEP = 20
GEAR_BUTTON_DELAY = 0.25


try:
    while True:
        pygame.event.pump()
        now = time.time()

        # =========================
        # Les joystick
        # =========================
        left_x = controller.get_axis(AXIS_LEFT_X)
        left_y = controller.get_axis(AXIS_LEFT_Y)
        right_x = controller.get_axis(AXIS_RIGHT_X)
        right_y = controller.get_axis(AXIS_RIGHT_Y)

        # Vanlig joystick: opp gir ofte -1, derfor invert=True
        throttle = axis_to_percent(left_y, invert=True)
        steer = axis_to_percent(right_x, invert=False)

        sx = axis_to_percent(left_x, invert=False)
        sy = axis_to_percent(right_y, invert=True)

        # =========================
        # Gear opp/ned
        # =========================
        gear_up = controller.get_button(BUTTON_GEAR_UP) if BUTTON_GEAR_UP < controller.get_numbuttons() else 0
        gear_down = controller.get_button(BUTTON_GEAR_DOWN) if BUTTON_GEAR_DOWN < controller.get_numbuttons() else 0

        if now - last_gear_button_time > GEAR_BUTTON_DELAY:
            if gear_up:
                gear = clamp(gear + GEAR_STEP, MIN_GEAR, MAX_GEAR)
                last_gear_button_time = now
            elif gear_down:
                gear = clamp(gear - GEAR_STEP, MIN_GEAR, MAX_GEAR)
                last_gear_button_time = now

        # =========================
        # Emergency stop
        # =========================
        estop = controller.get_button(BUTTON_ESTOP) if BUTTON_ESTOP < controller.get_numbuttons() else 0

        if estop:
            motor_a = 0
            motor_b = 0
            steer = 0
            sx = 0
            sy = 0
            send_gear = 0
        else:
            motor_a, motor_b = mix_tank_drive(throttle, steer, gear)
            send_gear = gear

        # =========================
        # Send til Arduino
        # Formatet matcher Arduino-koden:
        # mA,mB,steer,sx,sy,gear
        # =========================
        if now - last_send >= SEND_INTERVAL:
            last_send = now

            line = f"{motor_a},{motor_b},{steer},{sx},{sy},{send_gear}\n"
            arduino.write(line.encode("ascii"))

            print(
                f"\rSEND: {line.strip():>28}   "
                f"throttle={throttle:4d} steer={steer:4d} gear={send_gear:3d}",
                end="",
                flush=True
            )

        # Les eventuelle meldinger fra Arduino uten å blokkere
        try:
            while arduino.in_waiting:
                msg = arduino.readline().decode("utf-8", errors="ignore").strip()
                if msg:
                    print(f"\nARDUINO: {msg}")
        except serial.SerialException:
            print("\nMistet serial-forbindelse.")
            break

        time.sleep(0.005)

except KeyboardInterrupt:
    print("\nAvslutter...")

finally:
    arduino.close()
    pygame.quit()