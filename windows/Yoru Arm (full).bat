@echo off
title Yoru Arm (full: Gazebo window + RViz)
wsl.exe -d Ubuntu-22.04 -- bash -lc "~/robotic_arm/scripts/yoru_start.sh --full"
