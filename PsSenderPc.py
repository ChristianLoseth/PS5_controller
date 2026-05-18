import math
import time
import json
import socket
import pygame

RPI_IP = "192.168.252.66"   # Raspberry Pi IP
RPI_PORT = 5005
SEND_HZ = 20

DEADZONE = 0.08
MAX_THRUST = 1.0
MAX_YAW = 0.45

# Pygame controller mapping du kan justere på PC-en
AXIS_LEFT_X = 0
AXIS_LEFT_Y = 1
AXIS_RIGHT_X = 2
AXIS_RIGHT_Y = 3
AXIS_L2 = 4
AXIS_R2 = 5

BTN_X = 0
BTN_OPTIONS = 6
BTN_L1 = 9
BTN_R1 = 10

def clamp(x, lo, hi):
    return max(lo, min(hi, x))

def apply_deadzone(value, deadzone=0.08):
    if abs(value) < deadzone:
        return 0.0
    sign = 1.0 if value >= 0 else -1.0
    value = abs(value)
    scaled = (value - deadzone) / (1.0 - deadzone)
    return sign * scaled

def normalize_trigger(value):
    if value < -0.01:
        return clamp((value + 1.0) / 2.0, 0.0, 1.0)
    return clamp(value, 0.0, 1.0)

def wrap_angle_deg(angle):
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle

def stick_to_angle_deg(x, y):
    x = apply_deadzone(x, DEADZONE)
    y = apply_deadzone(y, DEADZONE)

    mag = math.hypot(x, y)
    if mag < 0.05:
        return 0.0

    angle = math.degrees(math.atan2(x, y))
    return wrap_angle_deg(angle)

def main():
    pygame.init()
    pygame.joystick.init()
    pygame.display.init()
    pygame.display.set_mode((200, 100))
    pygame.display.set_caption("PS5 sender")

    if pygame.joystick.get_count() == 0:
        raise RuntimeError("No controller detected)")

    js = pygame.joystick.Joystick(0)
    js.init()
    print("Connected to:", js.get_name())

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    armed = False
    last_x_pressed = False
    last_options_pressed = False

    dt = 1.0 / SEND_HZ
    running = True

    try:
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False

            pygame.event.pump()

            x_pressed = js.get_button(BTN_X)
            options_pressed = js.get_button(BTN_OPTIONS)
            l1_pressed = js.get_button(BTN_L1)
            r1_pressed = js.get_button(BTN_R1)

            estop = False

            if x_pressed and not last_x_pressed:
                armed = False
                estop = True
                print("\nE-STOP")

            if options_pressed and not last_options_pressed:
                armed = True
                print("\nARMED")

            last_x_pressed = x_pressed
            last_options_pressed = options_pressed

            lx = js.get_axis(AXIS_LEFT_X)
            ly = -js.get_axis(AXIS_LEFT_Y)
            rx = js.get_axis(AXIS_RIGHT_X)
            ry = -js.get_axis(AXIS_RIGHT_Y)

            front_angle = stick_to_angle_deg(lx, ly)
            rear_angle = stick_to_angle_deg(rx, ry)

            l2 = normalize_trigger(js.get_axis(AXIS_L2))
            r2 = normalize_trigger(js.get_axis(AXIS_R2))
            throttle = clamp(r2 - l2, -MAX_THRUST, MAX_THRUST)

            yaw = 0.0
            if l1_pressed and not r1_pressed:
                yaw = -MAX_YAW
            elif r1_pressed and not l1_pressed:
                yaw = MAX_YAW

            packet = {
                "front_angle": front_angle,
                "rear_angle": rear_angle,
                "throttle": throttle,
                "yaw": yaw,
                "arm": armed,
                "estop": estop,
                "ts": time.time(),
            }

            data = json.dumps(packet).encode("utf-8")
            sock.sendto(data, (RPI_IP, RPI_PORT))

            line = (
                f"\rARM={armed} "
                f"front={front_angle:+06.1f} "
                f"rear={rear_angle:+06.1f} "
                f"throttle={throttle:+.2f} "
                f"yaw={yaw:+.2f}"
            )
            print(line, end="", flush=True)

            time.sleep(dt)

    except KeyboardInterrupt:
        print("\nQuitting...")
    finally:
        pygame.quit()

if __name__ == "__main__":
    main()