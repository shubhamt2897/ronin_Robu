# Control program

One program for all Ronin robots. It runs on the Jetson, in the chest or on the desk by USB cable, and finds out which modules are plugged in. A laptop in the network only sends wishes.
Why it is built like this: [control and power](../docs/control_and_power.md).

    python ronin_control.py sim --robot humanoid      # or biped, desk_bimanual, desk_companion
    python ronin_control.py send --forward 8          # second terminal, Ctrl+C stops the robot
    python ronin_control.py test                      # automatic check

What it does:
- **Finds the robot** by the servos that answer, and names any missing servo.
- **Keeps walking to itself.** Messages from the network can't move the leg joints, only ask for a velocity, at most 12 cm/s.
- **Stops when it's silent:** 0.3 s without a message, and the robot stands still and holds its arms.
- **Ignores** broken, old or wrongly signed messages. For the network, set the same `RONIN_KEY` on both computers.

## State

Tested in simulation with all four robots. On the real robot only `scan` exists: it reads voltage and temperature and moves nothing, and it hasn't been tried
on real servos yet (`pip install feetech-servo-sdk`). Moving real servos comes after calibration, walking after the motion sensor (IMU) is chosen.
