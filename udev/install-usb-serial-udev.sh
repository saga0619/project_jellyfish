#!/bin/bash
# Installation script for USB serial device udev rules
# This script installs rules to create persistent device names for Arduino and Motor controllers

set -e

echo "Installing USB serial device udev rules..."

# Check if running with sudo
if [ "$EUID" -ne 0 ]; then 
    echo "Please run with sudo: sudo bash $0"
    exit 1
fi

# Copy the rules file
echo "Copying udev rules to /etc/udev/rules.d/..."
cp 99-usb-serial.rules /etc/udev/rules.d/

# Reload udev rules
echo "Reloading udev rules..."
udevadm control --reload-rules
udevadm trigger

# Check if devices are connected
echo ""
echo "Checking device status..."
if [ -L /dev/ttyARDUINO ]; then
    echo "✓ /dev/ttyARDUINO is available"
    ls -la /dev/ttyARDUINO
else
    echo "✗ /dev/ttyARDUINO not found (device may not be connected)"
fi

if [ -L /dev/ttyMOTOR ]; then
    echo "✓ /dev/ttyMOTOR is available"
    ls -la /dev/ttyMOTOR
else
    echo "✗ /dev/ttyMOTOR not found (device may not be connected)"
fi

echo ""
echo "Installation complete!"
echo "Your USB serial devices will now always appear as:"
echo "  - CH340 (Arduino): /dev/ttyARDUINO"
echo "  - FTDI (Motor):    /dev/ttyMOTOR"
