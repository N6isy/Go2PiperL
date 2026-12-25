#!/usr/bin/env bash
# Read-only diagnostics. No network changes, device resets, or motion commands.
set -u
printf '\n=== CURRENT BOOT ===\n'
date
uptime
cat /proc/sys/kernel/random/boot_id
printf '\n=== HARDWARE RESET REASON ===\n'
cat /sys/devices/platform/c360000.pmc/reset_reason
last -x -n 12
printf '\n=== DISK KERNEL LOG (includes earlier boots if retained) ===\n'
if [[ -f /var/log/kern.log ]]; then
  tail -n 3500 /var/log/kern.log
fi
printf '\n=== DISK NETWORK EVENTS ===\n'
if [[ -f /var/log/syslog ]]; then
  tail -n 5000 /var/log/syslog | grep -aE 'NetworkManager|wpa_supplicant' | tail -n 350
fi
printf '\n=== JOURNAL BOOTS ===\n'
journalctl --list-boots --no-pager
printf '\n=== PREVIOUS KERNEL (may be unavailable) ===\n'
journalctl -b -1 -k -n 160 --no-pager
printf '\n=== CURRENT KERNEL ===\n'
dmesg -T | tail -n 400
printf '\n=== NETWORKMANAGER EVENTS (no connection secrets) ===\n'
journalctl -b -u NetworkManager -n 120 --no-pager
printf '\n=== PERSISTENT CRASH RECORDS ===\n'
if [[ -d /sys/fs/pstore ]]; then
  find /sys/fs/pstore -maxdepth 1 -type f -print -exec head -c 65536 {} \;
fi
printf '\n=== USB TOPOLOGY ===\n'
lsusb -t
printf '\n=== COLLECTION COMPLETE ===\n'
