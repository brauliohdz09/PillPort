# PillPort | Automated Medication Dispenser

An Arduino-based automated medication dispensing prototype developed as a team engineering project at NYU Tandon School of Engineering in Spring 2026.

![PillPort Prototype](irl_version.jpg)

## Project Overview

PillPort was designed to help users manage medication schedules through automated dispensing, customizable reminders, and an interactive user interface.

The system combines embedded programming, electronics, mechanical design, and 3D printing into a physical engineering prototype.

## Key Features

- Six-compartment rotating medication carousel
- Customizable medication schedules
- Real-time clock integration
- Automated motor positioning and dispensing
- Infrared pill-drop detection
- LCD and joystick user interface
- LED and audible notifications
- Medication inventory tracking
- Missed-dose handling

## My Contributions

As the coding lead, I was responsible for developing the embedded software and integrating it with the hardware components.

My contributions included:

- Arduino firmware development using C++
- Finite state machine architecture
- Motor control and sensor integration
- Medication scheduling logic
- Interactive menu development
- Hardware and software debugging
- Collaborative prototype testing and refinement

## Technologies

| Category | Technology |
|---|---|
| Microcontroller | Arduino Nano |
| Programming | C++ / Arduino |
| Real-Time Clock | DS3231 |
| Motor Control | Stepper and servo motors |
| Sensors | Infrared sensor |
| Interface | 16x2 I2C LCD and joystick |
| Notifications | NeoPixel LEDs and buzzer |
| Communication | I2C, GPIO, PWM |
| Fabrication | CAD and 3D printing |

## Software Architecture

The firmware uses a state-based architecture to manage user input, medication scheduling, notifications, dispensing, and sensor feedback.

![Software Flowchart](code_flowchart.png)

## Source Code

[View Arduino Firmware](final_pillport_code.ino)

## Engineering Experience

This project provided hands-on experience in embedded systems, electromechanical integration, iterative design, troubleshooting, and collaborative engineering.

## Team

Developed at NYU Tandon School of Engineering.

- Braulio Hernandez — Coding Lead
- Mariam Hayat
- Ishani Upadhyaya
- James Rizalde

## Disclaimer

PillPort is an educational engineering prototype. It is not a clinically validated medical device and is not intended for actual medication administration.
