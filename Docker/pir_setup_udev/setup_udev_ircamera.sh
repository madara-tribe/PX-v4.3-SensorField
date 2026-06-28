#!/bin/bash
set -e

echo "=== IR Camera (Night/Pattern-C) udev Setup Script ==="

# Check if running as root or with sudo
if [[ $EUID -ne 0 ]]; then
   echo "This script must be run with sudo"
   exit 1
fi

USER_NAME=$(logname 2>/dev/null || echo "$SUDO_USER")
echo "Setting up for user: $USER_NAME"

# Add user to dialout and video groups
usermod -aG dialout "$USER_NAME"
usermod -aG video "$USER_NAME"
echo "✓ Added $USER_NAME to dialout and video groups"

# Install new udev rules
cp 99-ircamera.rules /etc/udev/rules.d/
echo "✓ Installed 99-ircamera.rules"

# Reload udev
udevadm control --reload-rules
echo "✓ Reloaded udev rules"

# Trigger video4linux devices
udevadm trigger --subsystem-match=video4linux
echo "✓ Triggered video4linux subsystem"

# Wait for udev to settle
sleep 2

# Verify symlink
echo ""
echo "=== Verification ==="
if [[ -L /dev/video/ircamera ]]; then
    RESOLVED=$(readlink -f /dev/video/ircamera)
    echo "✓ Symlink exists: /dev/video/ircamera -> $RESOLVED"

    # Check if it's a capture node
    if v4l2-ctl -d "$RESOLVED" --all 2>&1 | grep -q "Video Capture"; then
        echo "✓ $RESOLVED is a capture node"
    else
        echo "✗ WARNING: $RESOLVED may not be a capture node!"
    fi

    # Show current format
    echo ""
    echo "Current camera format:"
    v4l2-ctl -d "$RESOLVED" --get-fmt-video
else
    echo "✗ Symlink /dev/video/ircamera not found!"
    echo ""
    echo "Available video devices:"
    v4l2-ctl --list-devices
    exit 1
fi

echo ""
echo "=== Setup Complete ==="
echo "You may need to log out and back in for group changes to take effect."
echo "Or run: newgrp video"
