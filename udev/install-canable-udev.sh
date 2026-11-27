#!/bin/bash
# Installation script for CANable2 udev rules
# This script must be run with sudo

set -e

echo "=========================================="
echo "CANable2 Automatic Setup Installer (slcan)"
echo "=========================================="
echo ""

# Check if running as root
if [ "$EUID" -ne 0 ]; then 
    echo "ERROR: This script must be run with sudo"
    echo "Usage: sudo ./install-canable-udev.sh"
    exit 1
fi

# Check if can-utils is installed
echo "Checking dependencies..."
if ! command -v slcand &> /dev/null; then
    echo "⚠ can-utils not found. Installing..."
    apt update
    apt install -y can-utils
    echo "✓ can-utils installed"
else
    echo "✓ can-utils already installed"
fi
echo ""

# Check if files exist
if [ ! -f "99-canable.rules" ]; then
    echo "ERROR: 99-canable.rules not found"
    exit 1
fi

if [ ! -f "setup-canable2.sh" ]; then
    echo "ERROR: setup-canable2.sh not found"
    exit 1
fi

echo "Step 1: Installing setup script..."
cp setup-canable2.sh /usr/local/bin/
chmod +x /usr/local/bin/setup-canable2.sh
echo "✓ Setup script installed to /usr/local/bin/setup-canable2.sh"
echo ""

echo "Step 2: Installing udev rules..."
cp 99-canable.rules /etc/udev/rules.d/
echo "✓ udev rules installed to /etc/udev/rules.d/99-canable.rules"
echo ""

echo "Step 3: Creating log file..."
touch /var/log/canable2-setup.log
chmod 666 /var/log/canable2-setup.log
echo "✓ Log file created at /var/log/canable2-setup.log"
echo ""

echo "Step 4: Reloading udev rules..."
udevadm control --reload-rules
udevadm trigger
echo "✓ udev rules reloaded"
echo ""

echo "=========================================="
echo "Installation complete!"
echo "=========================================="
echo ""
echo "CANable2 is configured for slcan mode:"
echo "  - Device: /dev/ttyACM0"
echo "  - Interface: can0"
echo "  - Bitrate: 1Mbps (s8)"
echo ""
echo "Next steps:"
echo "1. Unplug CANable2 if connected"
echo "2. Plug in CANable2"
echo "3. Wait 2-3 seconds for auto-setup"
echo "4. Check: ip link show can0"
echo "5. Check log: cat /var/log/canable2-setup.log"
echo ""
echo "Manual setup (if auto doesn't work):"
echo "  sudo slcand -o -c -s8 /dev/ttyACM0 can0"
echo "  sudo ip link set can0 up"
echo ""
echo "To verify device:"
echo "  lsusb | grep -i 'can\|16d0'"
echo "  ls -l /dev/ttyACM*"
echo ""
echo "Bitrate codes:"
echo "  s8 = 1Mbps, s6 = 500kbps, s5 = 250kbps, s4 = 125kbps"
echo "  (Edit BITRATE_CODE in /usr/local/bin/setup-canable2.sh)"
echo ""
