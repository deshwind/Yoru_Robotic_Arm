@echo off
title Yoru Arm (close this window to stop)
wsl.exe -d Ubuntu-22.04 -- bash -lc "~/robotic_arm/scripts/yoru_start.sh"
