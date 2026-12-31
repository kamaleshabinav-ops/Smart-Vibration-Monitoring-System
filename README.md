# Smart-Vibration-Monitoring-System

A beginner-friendly Arduino Uno and MPU6050 based system that detects and monitors vibrations from a DC motor, with real-time sensor readings and final RMS values displayed on the Serial Monitor.

## About the Project

I am a first-year B.Tech Mechatronics student at SRMIST, and this is one of my first hands-on hardware projects.

In this project, a small offset weight is attached to the DC motor shaft to create vibrations. The MPU6050 sensor measures these vibrations, and the Arduino Uno processes the readings and calculates the final RMS value.

## Project Photo 
<img width="450" height="600" alt="smart vibration system pic" src="https://github.com/user-attachments/assets/9c76f328-999d-4d9b-9237-236f3c97b6d5" />

 
## Components Used

- Arduino Uno
- MPU6050 accelerometer and gyroscope sensor
- DC motor
- Small offset weight attached to the motor shaft
- Jumper wires
- Breadboard

## How It Works

1. A small offset weight is attached to the DC motor shaft.
2. When the motor rotates, the offset weight creates imbalance, which produces vibrations.
3. The MPU6050 sensor measures the vibration and movement on the X, Y and Z axes.
4. The Arduino Uno reads the sensor values continuously.
5. The code calculates the final RMS value from the readings.
6. The RMS value is displayed on the Serial Monitor, which helps in understanding the overall vibration level of the motor.

A video of our working model 
https://github.com/user-attachments/assets/d40a3040-b27b-441d-9ebb-84f9a890761a



## What I Learned

- Basics of Arduino programming
- How to connect and use the MPU6050 sensor
- Sensor interfacing using I2C communication
- How an offset weight creates vibration in a rotating motor
- Basics of RMS value in vibration measurement
- How to read and understand sensor values

## Future Improvements

- Add an LCD or OLED display to show readings without a computer
- Add a warning system when vibration goes above a limit
- Store the readings for analysis
- Make a proper enclosure for the setup
- Represent the readings as graph

## Note

This is a learning project made by me as a beginner. I took help from AI tools for coding and debugging, and I did the hardware setup and testing myself.
