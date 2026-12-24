# Line following robot

A small robot that follows a black line on a light floor. Four of us built it for the Actuators and Sensors course at UEH and finished it in October 2025.

![One lap of the test track](images/lap.gif)

## Hardware

- Arduino Nano (ATmega328P)
- QTR-8A line sensor, 8 channels on A0 to A7
- TB6612FNG driver and two GA12-N20 motors (1:100, with encoder)
- 7.4 V 2200 mAh LiPo battery
- XL6009 boost to 12 V for the motors, LM2596 buck to 5 V for the rest
- Two-layer PCB, 110 x 63 mm, drawn in EasyEDA
- 3D-printed front, rear and battery holder

![PCB](pcb/pcb_top.png)

## How it runs

- PD control on the line position: Kp = 0.06, Kd = 4.8, Ki is left at 0. It slows down when the error gets large.
- The sensor calibration is saved in EEPROM, so it does not have to be repeated every time.
- It keeps going over gaps up to 30 mm, handles junctions, and stops at the checkered finish line.

It averaged about 0.5 m/s in our tests.

## Upload and use

Open `firmware/main/main.ino` in the Arduino IDE, install the QTRSensors library (Pololu), choose Arduino Nano and upload.

1. Press D13 and push the robot across the line by hand.
2. Press D13 again. It drives forward and back five times, then saves the calibration.
3. Press D6 to run. Hold D6 for 3 seconds to erase the calibration.

## Known problems

- On the PCB, the battery terminal TB1 goes to the 5 V net instead of V+. Do not connect the battery there. Connect battery + to the IN+ pad of the LM2596 or XL6009.
- The D6 button is not on the PCB and has to be wired by hand. Both buttons connect to GND and need a pull-up resistor.
- The encoders are wired to D2 to D5, but the firmware does not read them yet.

## Folders

- `firmware/`: robot code
- `pcb/`: schematic, layout and Gerber files
- `3d/`: STL files (`dau_xe` is the front, `duoi_xe` the rear, `ga_pin` the battery holder)
- `speed_test/`: two-sensor timer (Arduino) and the display on the computer (Python)

## Team

Trần Đình Anh Tuấn, [Nguyễn Minh Quân](https://github.com/minhquan250406), Lê Huỳnh Minh Thi, Trần Vĩnh Phát
