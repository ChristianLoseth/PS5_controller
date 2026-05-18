# PS5 Controller Thruster Control

This folder contains the Python scripts used to test manual control of the USV thrusters with a PS5 controller.

## Files

- `PsSenderPc.py`  
  Runs on the operator PC. It reads input from the PS5 controller using `pygame` and sends the control values over the network.

- `PsThrusterControlRpi.py`  
  Runs on the Raspberry Pi. It receives the control values and converts them to PWM signals for the azimuth servos and thrusters.

## Purpose

The scripts were used for testing direct manual control of the USV without using the full CAF communication setup. This made it possible to verify joystick mapping, thruster direction, azimuth control and PWM output during development.

## Usage

Start the receiver script on the Raspberry Pi:

```bash
cd /data/Ps5Control
PYTHONPATH=/data/pydeps python3 PsThrusterControlRpi.py
