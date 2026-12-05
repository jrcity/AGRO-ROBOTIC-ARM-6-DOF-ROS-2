#!/bin/bash
set -e

echo "============================================="
echo "   6-DOF ROBOTIC ARM ngspice SIMULATIONS    "
echo "============================================="

echo -e "\n[1/4] Battery Voltage Divider & ADC Sampling..."
ngspice -b battery_divider.cir | grep -A 10 "=== "

echo -e "\n[2/4] Joystick RC Low-Pass Filter..."
ngspice -b joystick_rc_filter.cir | grep -A 10 "=== "

echo -e "\n[3/4] Reverse-Polarity Protection (P-MOS vs Schottky)..."
ngspice -b reverse_polarity.cir | grep -A 15 "=== "

echo -e "\n[4/4] Servo Rail Transient Droop under 4A Load Step..."
ngspice -b servo_rail_droop.cir | grep -A 10 "=== "

echo -e "\nAll ngspice simulations completed successfully!"
