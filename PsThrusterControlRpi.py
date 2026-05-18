import math
import time
import json
import socket
import smbus2


# NETWORK

LISTEN_IP = "0.0.0.0"
LISTEN_PORT = 5005
PACKET_TIMEOUT_SEC = 0.5


# SETTINGS

MAX_THRUST = 1.0
SERVO_MAX_DPS = 180.0
THRUST_RAMP_PER_SEC = 1.5
LOOP_HZ = 50

REFERENCE_CLOCK_HZ = 28_000_000
PCA9685_FREQUENCY = 50

SERVO_MIN_US = 500
SERVO_MAX_US = 2500

THRUSTER_MIN_US = 1100
THRUSTER_NEUTRAL_US = 1500
THRUSTER_MAX_US = 1900

ESC_BOOT_NEUTRAL_SEC = 2.0

SERVO_CHANNEL   = {1: 0, 2: 1, 3: 2, 4: 3}
THRUSTER_CHANNEL = {1: 4, 2: 5, 3: 6, 4: 7}

THRUSTER_DIR = {1: -1, 2: -1, 3: -1, 4: -1}
SERVO_DIR    = {1: 1, 2: 1, 3: 1, 4: 1}
SERVO_OFFSET_DEG = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}


# I2C / PCA9685
I2C_BUS      = 1
PCA9685_ADDR = 0x40

# PCA9685 registers
_MODE1    = 0x00
_PRESCALE = 0xFE
_LED0_ON_L = 0x06


def _pca_write(bus, reg, value):
    bus.write_byte_data(PCA9685_ADDR, reg, value)


def _pca_read(bus, reg):
    return bus.read_byte_data(PCA9685_ADDR, reg)


def init_pca9685():
    bus = smbus2.SMBus(I2C_BUS)

    # Software reset
    _pca_write(bus, _MODE1, 0x00)
    time.sleep(0.01)

    # Calculate and set PWM frequency
    prescale = round(REFERENCE_CLOCK_HZ / (4096 * PCA9685_FREQUENCY)) - 1
    old_mode = _pca_read(bus, _MODE1)
    sleep_mode = (old_mode & 0x7F) | 0x10   # set SLEEP bit
    _pca_write(bus, _MODE1, sleep_mode)
    _pca_write(bus, _PRESCALE, prescale)
    _pca_write(bus, _MODE1, old_mode)
    time.sleep(0.005)
    # Enable auto-increment and restart
    _pca_write(bus, _MODE1, old_mode | 0xA1)
    time.sleep(0.005)

    return bus



# HELPERS

def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap_angle_deg(angle):
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


def move_towards(current, target, max_step):
    if target > current:
        return min(current + max_step, target)
    return max(current - max_step, target)


def mix_thrust(throttle, yaw):
    t1 = clamp(throttle + yaw, -MAX_THRUST, MAX_THRUST)
    t3 = clamp(throttle + yaw, -MAX_THRUST, MAX_THRUST)
    t2 = clamp(throttle - yaw, -MAX_THRUST, MAX_THRUST)
    t4 = clamp(throttle - yaw, -MAX_THRUST, MAX_THRUST)
    return t1, t2, t3, t4


def servo_deg_to_us(angle_deg):
    angle_deg = clamp(angle_deg, -180.0, 180.0)
    return int(round(
        (angle_deg + 180.0) * (SERVO_MAX_US - SERVO_MIN_US) / 360.0 + SERVO_MIN_US
    ))


def thrust_to_us(thrust):
    thrust = clamp(thrust, -1.0, 1.0)
    return int(round(
        (thrust + 1.0) * (THRUSTER_MAX_US - THRUSTER_MIN_US) / 2.0 + THRUSTER_MIN_US
    ))



# PCA9685 OUTPUT

def set_channel_us(bus, channel, pulse_us):
    """Write a pulse width (microseconds) to one PCA9685 channel."""
    period_us = 1_000_000.0 / PCA9685_FREQUENCY
    ticks = int(pulse_us / period_us * 4096)
    ticks = clamp(ticks, 0, 4095)
    reg = _LED0_ON_L + 4 * channel
    # ON time = 0, OFF time = ticks
    bus.write_i2c_block_data(
        PCA9685_ADDR, reg,
        [0x00, 0x00, ticks & 0xFF, (ticks >> 8) & 0x0F]
    )


def safe_outputs(bus):
    for i in (1, 2, 3, 4):
        set_channel_us(bus, SERVO_CHANNEL[i],    servo_deg_to_us(0.0))
        set_channel_us(bus, THRUSTER_CHANNEL[i], THRUSTER_NEUTRAL_US)


def write_outputs(bus, servo_cmd_deg, thrust_cmd):
    for i in (1, 2, 3, 4):
        set_channel_us(bus, SERVO_CHANNEL[i], servo_deg_to_us(servo_cmd_deg[i]))

        corrected_thrust = thrust_cmd[i] * THRUSTER_DIR[i]
        corrected_thrust = clamp(corrected_thrust, -1.0, 1.0)

        set_channel_us(bus, THRUSTER_CHANNEL[i], thrust_to_us(corrected_thrust))


def main():
    bus = init_pca9685()
    safe_outputs(bus)
    print(f"Sender neutral i {ESC_BOOT_NEUTRAL_SEC:.1f} sek...")
    time.sleep(ESC_BOOT_NEUTRAL_SEC)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((LISTEN_IP, LISTEN_PORT))
    sock.setblocking(False)

    print(f"Lytter på UDP {LISTEN_IP}:{LISTEN_PORT}")

    armed = False
    last_packet_time = 0.0

    front_target_angle = 0.0
    rear_target_angle  = 0.0
    front_actual_angle = 0.0
    rear_actual_angle  = 0.0

    thr1_actual = thr2_actual = thr3_actual = thr4_actual = 0.0
    throttle_cmd = yaw_cmd = 0.0

    prev_time = time.monotonic()

    try:
        while True:
            now = time.monotonic()
            dt = clamp(now - prev_time, 0.0, 0.05)
            prev_time = now

            # --- Read UDP packet ---
            try:
                data, addr = sock.recvfrom(4096)
                msg = json.loads(data.decode("utf-8"))
                last_packet_time = now

                if msg.get("estop", False):
                    armed = False
                    thr1_actual = thr2_actual = thr3_actual = thr4_actual = 0.0

                if msg.get("arm", False):
                    armed = True

                front_target_angle = float(msg.get("front_angle", 0.0))
                rear_target_angle  = float(msg.get("rear_angle",  0.0))
                throttle_cmd       = float(msg.get("throttle",    0.0))
                yaw_cmd            = float(msg.get("yaw",         0.0))

            except BlockingIOError:
                pass

            # --- Timeout check ---
            timed_out = (now - last_packet_time) > PACKET_TIMEOUT_SEC
            if timed_out:
                armed = False
                throttle_cmd = 0.0
                yaw_cmd      = 0.0
                front_target_angle = 0.0
                rear_target_angle  = 0.0
            else:
                throttle_cmd = clamp(throttle_cmd, -1.0, 1.0)
                yaw_cmd      = clamp(yaw_cmd,      -1.0, 1.0)

            # --- Servo ramp ---
            servo_step = SERVO_MAX_DPS * dt
            front_actual_angle = move_towards(front_actual_angle, front_target_angle, servo_step)
            rear_actual_angle  = move_towards(rear_actual_angle,  rear_target_angle,  servo_step)

            # --- Thrust ramp ---
            if armed:
                thr1_target, thr2_target, thr3_target, thr4_target = mix_thrust(throttle_cmd, yaw_cmd)
                thrust_step = THRUST_RAMP_PER_SEC * dt
                thr1_actual = move_towards(thr1_actual, thr1_target, thrust_step)
                thr2_actual = move_towards(thr2_actual, thr2_target, thrust_step)
                thr3_actual = move_towards(thr3_actual, thr3_target, thrust_step)
                thr4_actual = move_towards(thr4_actual, thr4_target, thrust_step)
            else:
                thr1_actual = thr2_actual = thr3_actual = thr4_actual = 0.0

            # --- Build output dicts ---
            servo_cmd_deg = {
                1: wrap_angle_deg(front_actual_angle * SERVO_DIR[1] + SERVO_OFFSET_DEG[1]),
                2: wrap_angle_deg(front_actual_angle * SERVO_DIR[2] + SERVO_OFFSET_DEG[2]),
                3: wrap_angle_deg(rear_actual_angle  * SERVO_DIR[3] + SERVO_OFFSET_DEG[3]),
                4: wrap_angle_deg(rear_actual_angle  * SERVO_DIR[4] + SERVO_OFFSET_DEG[4]),
            }

            thrust_cmd = {
                1: thr1_actual,
                2: thr2_actual,
                3: thr3_actual,
                4: thr4_actual,
            }

            write_outputs(bus, servo_cmd_deg, thrust_cmd)

            # --- Status line ---
            line = (
                f"\rARM={armed} "
                f"front={front_actual_angle:+06.1f} "
                f"rear={rear_actual_angle:+06.1f} "
                f"T1={thrust_to_us(thr1_actual * THRUSTER_DIR[1])} " 
                f"T2={thrust_to_us(thr2_actual * THRUSTER_DIR[2])} "
                f"T3={thrust_to_us(thr3_actual * THRUSTER_DIR[3])} "
                f"T4={thrust_to_us(thr4_actual * THRUSTER_DIR[4])} "
                f"timeout={timed_out}"
            )
            print(line, end="", flush=True)

            time.sleep(1.0 / LOOP_HZ)

    except KeyboardInterrupt:
        print("\nAvslutter...")
    finally:
        safe_outputs(bus)
        time.sleep(0.2)
        bus.close()


if __name__ == "__main__":
    main()