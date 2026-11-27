#!/bin/bash
# Project Jellyfish Service Installer

set -e

echo "=========================================="
echo "Project Jellyfish Service Installer"
echo "=========================================="
echo ""

# 현재 디렉토리 확인
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
SERVICE_FILE="$SCRIPT_DIR/jellyfish.service"

if [ ! -f "$SERVICE_FILE" ]; then
    echo "Error: jellyfish.service not found!"
    exit 1
fi

echo "Installing service..."
sudo cp "$SERVICE_FILE" /etc/systemd/system/jellyfish.service
echo "✓ Service file copied to /etc/systemd/system/"

echo "Reloading systemd daemon..."
sudo systemctl daemon-reload
echo "✓ Systemd daemon reloaded"

echo "Enabling service (auto-start on boot)..."
sudo systemctl enable jellyfish.service
echo "✓ Service enabled"

echo ""
echo "=========================================="
echo "Installation Complete!"
echo "=========================================="
echo ""
echo "Available commands:"
echo "  sudo systemctl start jellyfish    # Start service"
echo "  sudo systemctl stop jellyfish     # Stop service"
echo "  sudo systemctl restart jellyfish  # Restart service"
echo "  sudo systemctl status jellyfish   # Check status"
echo "  journalctl -u jellyfish -f        # View logs (follow)"
echo "  journalctl -u jellyfish -n 100    # View last 100 log lines"
echo ""
echo "To start service now:"
echo "  sudo systemctl start jellyfish"
echo ""
