#!/bin/bash
# CANable2 automatic setup script (slcan mode)
# This script is called by udev when CANable2 is connected
# Arguments: $1 = tty device name (e.g., ttyACM0)

TTY_DEVICE=$1
CAN_INTERFACE="can0"
BITRATE_CODE="s8"  # s8 = 1Mbps (s6=500k, s5=250k, s4=125k)
LOG_FILE="/var/log/canable2-setup.log"

# Log function
log_msg() {
    echo "$(date '+%Y-%m-%d %H:%M:%S') - $1" >> "$LOG_FILE"
}

log_msg "CANable2 detected on /dev/$TTY_DEVICE"

# Wait a moment for the device to be ready
sleep 2

# Kill any existing slcand process using can0
if pidof slcand > /dev/null; then
    log_msg "Killing existing slcand processes"
    killall slcand 2>> "$LOG_FILE"
    sleep 1
fi

# Check if can0 already exists and bring it down
if ip link show $CAN_INTERFACE &> /dev/null; then
    log_msg "Interface $CAN_INTERFACE exists, bringing it down"
    ip link set $CAN_INTERFACE down 2>> "$LOG_FILE"
    sleep 1
fi

# Start slcand to create can0 interface
log_msg "Starting slcand on /dev/$TTY_DEVICE with bitrate $BITRATE_CODE"
slcand -o -c -$BITRATE_CODE /dev/$TTY_DEVICE $CAN_INTERFACE 2>> "$LOG_FILE"

if [ $? -ne 0 ]; then
    log_msg "ERROR: Failed to start slcand"
    exit 1
fi

sleep 1

# Bring up the CAN interface
log_msg "Bringing up $CAN_INTERFACE"
ip link set $CAN_INTERFACE up 2>> "$LOG_FILE"

if [ $? -ne 0 ]; then
    log_msg "ERROR: Failed to bring up $CAN_INTERFACE"
    exit 1
fi

# Check if successful
if ip link show $CAN_INTERFACE | grep -q "UP"; then
    log_msg "SUCCESS: $CAN_INTERFACE is UP (slcan mode, bitrate=$BITRATE_CODE => 1Mbps)"
else
    log_msg "ERROR: $CAN_INTERFACE is not UP"
    exit 1
fi

exit 0
