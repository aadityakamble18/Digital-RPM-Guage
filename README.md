# Microcontroller-Based Digital Tachometer for Legacy 3-Cylinder Engines

A high-resolution, period-based digital tachometer designed specifically for legacy carbureted three-cylinder, four-stroke engines, with a focus on the Maruti 800 (F8B/F10D). Traditional aftermarket tachometers that use frequency-counting suffer from severe quantization error and lag at low idle speeds. This project solves that by using microsecond-resolution hardware interrupts to measure the exact period between ignition pulses. 

To eliminate the rotational jitter caused by inherent cylinder-to-cylinder combustion variance in carbureted engines, the firmware averages exactly one complete 720-degree firing cycle (three pulses) prior to calculating the speed. The result is a rock-solid, highly responsive RPM readout on a compact I2C OLED display.

## Features
* **Period-Based Kinematics:** Measures the microsecond interval between physical spark events rather than counting pulses within an arbitrary time window, ensuring extreme accuracy at low engine speeds (e.g., 800 RPM idle).
* **Exact-Cycle Averaging:** Buffers exactly 3 pulses to mathematically cancel out combustion jitter without introducing the sluggish UI latency of traditional rolling-average arrays.
* **Integer-Optimized Pipeline:** Avoids floating-point math entirely. RPM is calculated via a single hardware division operation using a precomputed constant ($40,000,000 / T_{avg}$).
* **Galvanically Isolated Frontend:** Protects the sensitive 5V microcontroller logic from harsh automotive transients and 300V+ primary ignition coil flyback spikes.
* **Dynamic OLED Rendering:** Updates only the localized bounding boxes of the 128x32 screen to maintain a steady 10 Hz refresh rate without blocking the interrupt handler.

## Hardware Requirements
* **Microcontroller:** Arduino UNO R3 (or standalone ATmega328P)
* **Display:** GoldenMorning 0.91-inch 128x32 Blue OLED (I2C)
* **Isolation:** EL817 / PC817 1-Channel Optocoupler Module
* **Power Regulation:** LM2596S DC-DC Buck Converter
* **Passive Components:** 
  * 1x 1N4007 1W Rectifier Diode
  * 1x 100kΩ 0.5W Metal Film Resistor
  * 2x 10kΩ 0.5W Metal Film Resistor

## Repository Structure
```text
tachometer-maruti800/
├── firmware/
│   └── tachometer_maruti800/
│       └── tachometer_maruti800.ino   # Main C++ source code
├── hardware/
│   ├── schematics/                    # Circuit diagrams and reference images
│   └── BOM.md                         # Bill of Materials
├── docs/
│   ├── manuscript/                    # IEEE-formatted academic paper detailing the math/design
│   └── media/                         # Photos of the dashboard installation and testing
├── .gitignore
├── LICENSE
└── README.md
