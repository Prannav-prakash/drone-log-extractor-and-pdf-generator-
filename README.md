# Drone Log Automation System

## Overview

Drone Log Automation System is a Python-based pipeline for automatically retrieving flight logs from ArduPilot flight controllers, generating flight analysis reports, and synchronizing results to centralized network storage.

The system was designed to eliminate manual log collection workflows by automatically detecting a connected flight controller, downloading new logs, processing telemetry data, and generating PDF reports without user intervention.

---

## Features

### Automatic Flight Controller Detection

* Detects ArduPilot flight controllers connected via USB.
* Runs continuously as a background service on a Raspberry Pi.
* Automatically triggers log retrieval when a controller is connected.

### Incremental Log Synchronization

* Maintains a tracker file to avoid re-downloading previously processed logs.
* Downloads only newly created flight logs.

### MAVLink Log Retrieval

* Connects to the flight controller using MAVLink.
* Requests available log entries.
* Downloads binary flight logs directly from onboard storage.
* Supports interrupted transfer recovery through resume functionality.

### Flight Data Analysis

Extracts key telemetry metrics from BIN logs including:

* Battery voltage
* Current consumption
* Maximum altitude
* Ground speed
* GPS coordinates
* Satellite count
* Flight mode transitions

### Automated PDF Report Generation

Generates professional PDF reports containing:

* Takeoff and landing voltage
* Maximum and average current
* Maximum altitude
* Maximum ground speed
* GPS information
* Flight mode history

### NAS Synchronization

* Automatically mirrors downloaded logs to network storage.
* Uploads generated PDF reports for centralized access.

---

## System Architecture

Flight Controller (Cube Orange)
↓
USB Serial Connection
↓
cube_watcher.py
↓
ftp_pull.py
↓
MAVLink Log Retrieval
↓
Telemetry Processing
↓
PDF Report Generation
↓
Network Attached Storage (NAS)

---

## Technologies Used

* Python 3
* pymavlink
* WeasyPrint
* Raspberry Pi
* ArduPilot
* MAVLink
* Linux Systemd Services

---

## Project Workflow

1. Flight controller is connected via USB.
2. Watcher service detects the connection.
3. Log retrieval process starts automatically.
4. Available logs are requested from the flight controller.
5. New logs are downloaded.
6. Logs are mirrored to network storage.
7. Telemetry is extracted and analyzed.
8. PDF reports are generated.
9. Reports are synchronized to network storage.
10. Tracker file is updated to prevent duplicate downloads.
---
<img width="812" height="651" alt="example test1" src="https://github.com/user-attachments/assets/62853b70-4ab5-4483-bf20-e8c773e39318" />

<img width="832" height="510" alt="image" src="https://github.com/user-attachments/assets/cd2027d4-cb7d-44b4-a107-c1bfd2b41bca" />

screenshots of the PDF report generated after telemetry extraction and flight log analysis.
## Disclaimer

This repository is a generalized version of the project and does not contain organization-specific infrastructure details, credentials, or network configurations.
