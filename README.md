# Advanced-Car-Parking-System-STM32-RPi

Smart Parking Detection & Automation System
(STM32 + Raspberry Pi + Ultrasonic Sensor + Servo Gate + DC Motor + I²C Communication)

This repository contains the complete firmware and documentation for a Smart Parking Automation System developed using an STM32 microcontroller, Raspberry Pi, and various sensors and actuators.

The system detects vehicles at the parking entrance using an Ultrasonic Sensor, automatically opens the gate with a Servo Motor, activates an Exhaust DC Motor, and communicates the parking status to a Raspberry Pi over I²C.
The Raspberry Pi then drives LEDs to indicate free/occupied parking spaces.

Project Overview

This project integrates multiple sensors, motors, and communication protocols into a single smart system. It includes:

✔ Vehicle Detection

Using HC-SR04 ultrasonic sensor connected to STM32.

✔ Automatic Gate Operation

A 360-degree continuous rotation servo motor opens and closes the parking gate.

✔ Exhaust Fan / Motor Control

A 5V DC motor turns ON automatically for 2 minutes whenever a vehicle enters.

✔ I²C Communication (STM32 Slave → Raspberry Pi Master)

The STM32 sends a motion_flag indicating:

1 → Vehicle detected, gate open

0 → No vehicle, gate closed

✔ LED-Based Parking Slot Display

The Raspberry Pi reads parking data over I²C and lights LEDs to show available or occupied spaces.

#include "mbed.h"
#include <cstdio>
#include <chrono>
using namespace std::chrono;

// --- Serial interface for debugging ---
UnbufferedSerial pc(USBTX, USBRX, 115200);   // TX, RX, baudrate

// --- Pins ---
DigitalOut trig(PA_8);
DigitalIn echo(PB_10);
PwmOut servo(PB_3);
DigitalOut motorIN1(PB_4);
DigitalOut motorIN2(PB_5);

// --- I2C slave (address 0x08) ---
I2CSlave i2c(PB_9, PB_8);  // SDA, SCL

// --- Constants ---
const float DETECTION_DISTANCE = 10.0f; // in cm
Timer motorTimer;
bool motorRunning = false;

// --- Measure distance ---
float getDistance() {
    trig = 0;
    wait_us(2);
    trig = 1;
    wait_us(10);
    trig = 0;

    Timer t;
    while (!echo);
    t.start();
    while (echo);
    t.stop();

    float duration = t.elapsed_time().count(); // microseconds
    return (duration * 0.0343f) / 2.0f;
}

// --- Servo control (360° continuous) ---
void setServoSpeed(float speed) {
    float pulse = 0.0015f + (speed * 0.0005f); // -1 to 1 range
    servo.pulsewidth(pulse);
}

int main() {
    // Print startup message
    pc.write("STM32 I2C Slave + Sensors\r\n", 30);

    // Setup
    servo.period(0.02f);
    setServoSpeed(0.0f);
    motorIN1 = motorIN2 = 0;

    bool gateOpen = false;
    char motion_flag = 0;

    // Set I2C slave address
    i2c.address(0x08 << 1);

    while (true) {
        float distance = getDistance();

        // Debug distance
        char msg[50];
        int len = sprintf(msg, "Distance: %.2f cm\r\n", distance);
        pc.write(msg, len);

        // Gate open
        if (distance <= DETECTION_DISTANCE && !gateOpen) {
            setServoSpeed(1.0f);
            ThisThread::sleep_for(800ms);
            setServoSpeed(0.0f);

            // Start motor
            if (!motorRunning) {
                motorIN1 = 1;
                motorIN2 = 0;
                motorTimer.reset();
                motorTimer.start();
                motorRunning = true;
            }

            gateOpen = true;
            motion_flag = 1;
        }
        // Gate close
        else if (distance > DETECTION_DISTANCE && gateOpen) {
            setServoSpeed(-1.0f);
            ThisThread::sleep_for(800ms);
            setServoSpeed(0.0f);
            gateOpen = false;
            motion_flag = 0;
        }

        // Stop motor after 2 minutes
        if (motorRunning && motorTimer.elapsed_time() >= 2min) {
            motorIN1 = motorIN2 = 0;
            motorRunning = false;
        }

        // I2C send to Raspberry Pi
        int i2c_status = i2c.receive();
        if (i2c_status == I2CSlave::ReadAddressed) {
            i2c.write(&motion_flag, 1);
        }

        ThisThread::sleep_for(300ms);
    }
} 
