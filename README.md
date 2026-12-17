# STM32 MPU6500 Kalman Filter

Real-time Roll and Pitch angle estimation using an MPU6500 IMU and Kalman Filtering on STM32.

## Overview

This project implements a Kalman Filter on an STM32 microcontroller to estimate Roll and Pitch angles using accelerometer and gyroscope measurements from the MPU6500 IMU.

A Low-Pass Filter is also applied to accelerometer measurements to reduce high-frequency noise before Kalman filtering.

## Hardware
- STM32 Microcontroller
- MPU6500 IMU Sensor

## Software & Tools
- STM32CubeMX
- Keil MDK
- MATLAB

## Features
- MPU6500 sensor interfacing via I2C
- Gyroscope and accelerometer data acquisition
- Sensor offset calibration
- Roll and Pitch angle calculation
- Low-Pass Filtering
- Independent Kalman Filters for Roll and Pitch estimation
- UART data transmission in CSV format
- MATLAB-based data visualization

## Experimental Results

MATLAB plots are used to visualize sensor measurements and evaluate the filtering performance.

## Development Environment

Developed using STM32CubeMX and Keil MDK.
