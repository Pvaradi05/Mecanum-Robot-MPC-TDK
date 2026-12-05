#!/bin/bash
# Reload the NVIDIA kernel modules so that the loaded driver (580.178) matches the installed user-space libraries
# (580.196, unattended upgrade of 2026-12-04). Run with sudo. Kills nothing: if a process still holds the GPU, it is
# listed and the script stops (then: stop that process, or reboot).
set -u
echo "== loaded: $(cat /proc/driver/nvidia/version | head -1)"
echo "== installed module: $(modinfo -F version nvidia)"
echo "== processes holding /dev/nvidia*:"
fuser -v /dev/nvidia* 2>&1 | grep -v "^\s*$" || echo "   none"
systemctl stop nvidia-persistenced 2>/dev/null
if rmmod nvidia_uvm nvidia_drm nvidia_modeset nvidia; then
    modprobe nvidia && modprobe nvidia_uvm && modprobe nvidia_modeset && modprobe nvidia_drm
    systemctl start nvidia-persistenced 2>/dev/null
    echo "== reloaded: $(cat /proc/driver/nvidia/version | head -1)"
    nvidia-smi
else
    echo "== rmmod failed: a process above still uses the GPU. Stop it and run this again, or reboot (sudo reboot)."
    lsmod | grep -E '^nvidia'
fi
