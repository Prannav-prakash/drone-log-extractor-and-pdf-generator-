#!/usr/bin/env python3

import os
import time
import glob
import subprocess

cube_present = False

while True:
    acm_devices = glob.glob("/dev/ttyACM*")
    currently_present = len(acm_devices) > 0

    # Cube just connected
    if currently_present and not cube_present:

        # Is ftp_pull already running?
        result = subprocess.run(
            ["pgrep", "-f", "ftp_pull.py"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )

        if result.returncode != 0:
            with open("/home/pi/drone_logs/watcher.log", "a") as f:
                f.write(f"{time.ctime()} Cube detected. Waiting 20s...\n")

            time.sleep(20)

            subprocess.Popen([
                "/usr/bin/python3",
                "/home/pi/ftp_pull.py"
            ])

            with open("/home/pi/drone_logs/watcher.log", "a") as f:
                f.write(f"{time.ctime()} Started ftp_pull.py\n")

    cube_present = currently_present

    time.sleep(2)
