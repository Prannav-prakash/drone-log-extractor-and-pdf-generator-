#!/usr/bin/env python3
"""
ftp_pull.py  —  Drone Log Fetcher & PDF Report Generator
Raspberry Pi 4  <->  Cube Orange (ArduPilot) via MAVLink USB serial.

Rewrite changelog
─────────────────
  I.   CORRECT PARAMETER VOCABULARY
       Battery : BAT, BATT, and VBAT message types all collected.
       Altitude: GPS.Alt first; falls back to ACC / AHR2 / CTUN .Alt
                 for indoor / bench-test logs where GPS is absent.
       GPS     : Lat, Lng, NSats extracted; if no GPS messages exist the
                 coordinate cells display "No GPS Lock (Bench Test)" and
                 avg satellite count is forced to 0.0 — no crash, no discard.
       Modes   : MODE message, Mode attribute; consecutive duplicates removed.

  II.  CALCULATION SPECS 
       Takeoff Voltage  : first voltage reading in the log.
       Landing Voltage  : mean of voltages in the 5-second window after
                          disarm; if no disarm occurred, mean of the last
                          5 seconds of the voltage array by TimeUS.
       Max / Avg Current: peak and mean of the current array.
       Avg Sat Count    : true mean of the NSats array (0.0 if empty).
       Mode Sequence    : de-duplicated list joined with " → ".

  III. PIPELINE UNCHANGED (carried forward)
       FTP EOF / completion exit fix (count==0 or bytes>=total).
       Universal ARM-less fallback — entire log becomes Flight Run #1.
       WeasyPrint HTML-to-PDF; output mirrored to NAS as Report_[ID].pdf.
"""

import os
import sys
import shutil
import time
from datetime import datetime

from pymavlink import mavutil
from weasyprint import HTML


# ═══════════════════════════════════════════════════════════════════
# CONFIGURATION
# ═══════════════════════════════════════════════════════════════════

POSSIBLE_PORTS = [
    "/dev/ttyACM0",
    "/dev/ttyACM1",
    "/dev/ttyUSB0",
    "/dev/ttyUSB1",
]
BAUD_RATE             = 115200
BASE_LOCAL            = "/home/pi/drone_logs/prannav"
BASE_NAS              = "/home/pi/nas_drone_logs/prannav"

MAX_DOWNLOAD_ATTEMPTS = 3
CHUNK_TIMEOUT_SEC     = 15.0
LIST_TIMEOUT_SEC      = 15.0
PROGRESS_STEP_PCT     = 5

# ArduPilot EV message IDs for arming events
EV_ARM    = 10
EV_DISARM = 11

# Battery message types to collect from (all three variants ArduPilot uses)
BATT_MSG_TYPES = ('BAT', 'BATT', 'VBAT')

# Altitude fallback message types used when GPS is absent (indoor / bench)
ALT_FALLBACK_MSG_TYPES = ('ACC', 'AHR2', 'CTUN')


# ═══════════════════════════════════════════════════════════════════
# STEP 1 — Connect + discover FC system ID from HEARTBEAT
# ═══════════════════════════════════════════════════════════════════

def connect_and_get_fc_id(baud):
    deadline = time.time() + 30

    while time.time() < deadline:

        for port in POSSIBLE_PORTS:
            try:
                print(f"Trying {port} @ {baud}")

                master = mavutil.mavlink_connection(
                    port,
                    baud=baud
                )

                hb = master.recv_match(
                    type='HEARTBEAT',
                    blocking=True,
                    timeout=15
                )

                if hb:
                    master.target_system = hb.get_srcSystem()
                    master.target_component = hb.get_srcComponent()

                    print(
                        f"✅ HEARTBEAT on {port}"
                    )

                    return master, hb.get_srcSystem()

                master.close()

            except Exception:
                pass

        time.sleep(5)

    raise RuntimeError(
        "No flight controller found after 30 seconds"
    )


# ═══════════════════════════════════════════════════════════════════
# STEP 2 — Directory setup
# ═══════════════════════════════════════════════════════════════════

def ensure_dirs(fc_id):
    local_folder = os.path.join(BASE_LOCAL, f"FC_{fc_id}_Logs")
    nas_folder   = os.path.join(BASE_NAS,   f"FC_{fc_id}_Logs")
    os.makedirs(local_folder, exist_ok=True)
    os.makedirs(nas_folder,   exist_ok=True)
    return local_folder, nas_folder


# ═══════════════════════════════════════════════════════════════════
# STEP 3 — Incremental tracker
# ═══════════════════════════════════════════════════════════════════

def read_tracker(fc_id):
    path = f"/home/pi/tracker_FC_{fc_id}.txt"
    if os.path.exists(path):
        try:
            return int(open(path).read().strip()), path
        except ValueError:
            pass
    return 0, path


def write_tracker(path, log_id):
    with open(path, 'w') as f:
        f.write(str(log_id))
    print(f"  🔒 Tracker updated → ID {log_id}")


# ═══════════════════════════════════════════════════════════════════
# STEP 4 — Request log list
# ═══════════════════════════════════════════════════════════════════

def request_log_list(master):
    if hasattr(master, 'port') and hasattr(master.port, 'reset_input_buffer'):
        master.port.reset_input_buffer()

    print("Requesting log list from FC ...")
    logs = {}

    # Give ArduPilot more breathing room, and re-issue the request if silence
    # stretches too long. This avoids false timeouts on busy/slow starts.
    for attempt in range(5):
        master.mav.log_request_list_send(
            master.target_system, master.target_component, 0, 0xFFFF
        )

        deadline = time.time() + LIST_TIMEOUT_SEC
        saw_any_entry = False

        while time.time() < deadline:
            msg = master.recv_match(blocking=True, timeout=1.0)

            if msg is None:
                continue
        
            msg_type = msg.get_type()

            if msg_type == 'LOG_ENTRY':
                saw_any_entry = True
                logs[msg.id] = msg.size

                # ArduPilot uses last_log_num to indicate the end of the list.
                if msg.id == msg.last_log_num:
                    print(f"  Log list complete — {len(logs)} entries found.")
                    return logs

        if saw_any_entry:
            # We got some entries, just not the final one. Re-request once more.
            print(f"  List attempt {attempt + 1}/3 incomplete, retrying ...")
        else:
            print(f"  List attempt {attempt + 1}/3 timed out, retrying ...")

    print(f"  WARNING: Only collected {len(logs)} log entries after 3 attempts.")
    return logs


# ═══════════════════════════════════════════════════════════════════
# STEP 5 — Download engine
# ═══════════════════════════════════════════════════════════════════

def download_log(master, log_id, total_size, output_path):
    """
    Streams a BIN log from the FC to output_path.

    Timeout / resume strategy:
      - Each chunk has a 15 s timeout.
      - On timeout, instead of restarting from byte 0, the next attempt
        resumes from the last successfully written byte (offset resume).
        This means a log that stalls at 14% on attempt 1 picks up at 14%
        on attempt 2 rather than re-downloading the same 14% three times.
      - bytes_downloaded >= total_size  -> immediate clean exit (no extra wait).
      - msg.count == 0                  -> ArduPilot EOF marker; treat as done.
    """
    # Track total bytes written across attempts for resume support
    bytes_written = 0

    for attempt in range(1, MAX_DOWNLOAD_ATTEMPTS + 1):
        last_pct_printed = int(100 * bytes_written / total_size) if total_size else 0

        print(f"  Download attempt {attempt}/{MAX_DOWNLOAD_ATTEMPTS}  "
              f"(resuming from {bytes_written:,} / {total_size:,} bytes) ...")

        with open(output_path, 'ab' if bytes_written > 0 else 'wb') as f:
            # Request only the remaining bytes starting from offset
            remaining = total_size - bytes_written
            master.mav.log_request_data_send(
                master.target_system, master.target_component,
                log_id, bytes_written, remaining
            )

            while bytes_written < total_size:
                msg = master.recv_match(
                    type='LOG_DATA', blocking=True, timeout=CHUNK_TIMEOUT_SEC
                )

                # Genuine stall — break and retry from current offset
                if msg is None:
                    print(f"\n  ⚠️  Chunk timeout on attempt {attempt} "
                          f"at {bytes_written:,} bytes. Retrying from here ...")
                    break

                # ArduPilot EOF marker: empty payload signals completion
                if msg.count == 0:
                    print(f"\n  📭 EOF marker received (count=0). "
                          "Treating as complete.")
                    bytes_written = total_size
                    break

                # Normal data chunk
                chunk = bytes(msg.data[:msg.count])
                f.write(chunk)
                bytes_written += msg.count

                pct = int(100 * bytes_written / total_size)
                if pct >= last_pct_printed + PROGRESS_STEP_PCT:
                    last_pct_printed = pct
                    print(
                        f"    Progress: {pct:3d}%  "
                        f"({bytes_written:,} / {total_size:,} bytes)",
                        end='\r'
                    )

                # Reached declared size — exit immediately
                if bytes_written >= total_size:
                    print(f"\n  ✅ Byte target reached — download complete.")
                    break

        if bytes_written >= total_size:
            actual = os.path.getsize(output_path)
            print(f"  ✅ File saved: {actual:,} bytes on disk")
            return True

    print(f"\n  ❌ FAILED to download log {log_id} after "
          f"{MAX_DOWNLOAD_ATTEMPTS} attempts. Skipping.")
    return False

# ═══════════════════════════════════════════════════════════════════
# STEP 6 — BIN telemetry parser
# ═══════════════════════════════════════════════════════════════════

def _new_flight_record(arm_time):
    return {
        'arm_time':          arm_time,
        'disarm_time':       None,
        # voltage list carries (TimeUS, voltage) tuples so we can slice by time
        'volt_samples':      [],   # list of (time_us, voltage_float)
        'currents':          [],
        'altitudes':         [],
        'speeds':            [],
        'lats':              [],
        'lngs':              [],
        'sat_counts':        [],
        'modes_used':        [],
        'post_disarm_volts': [],
    }


def parse_bin(bin_path):
    """
    Reads a .BIN file and returns a list of validated flight dicts.

    Parameter vocabulary used:
      Battery  : BAT, BATT, VBAT  →  Volt / V  (voltage),  Curr / C  (current)
      Altitude : GPS.Alt first; ACC / AHR2 / CTUN .Alt as indoor fallback
      GPS      : Lat, Lng, NSats  (coordinates scaled /1e7 in report renderer)
                 If absent → coords = "No GPS Lock (Bench Test)", sats = 0.0
      Modes    : MODE.Mode  (de-duplicated consecutively)

    ARM detection order:
      1. ARM  message (ArmState 1 = arm, 0 = disarm)
      2. EV   message (Id 10 = arm, 11 = disarm)
      3. Fallback — entire log becomes one session if no arm tokens found
    """
    mlog = mavutil.mavlink_connection(bin_path)

    flights            = []
    current_flight     = None
    is_armed           = False
    disarm_time_us     = None

    # Fallback accumulator — fed unconditionally so no data is ever lost
    fallback = _new_flight_record(None)

    # ── Inner helpers ─────────────────────────────────────────────────────

    def do_arm(time_us):
        nonlocal is_armed, current_flight
        if is_armed:
            return
        is_armed       = True
        current_flight = _new_flight_record(time_us)

    def do_disarm(time_us):
        nonlocal is_armed, current_flight, disarm_time_us
        # If a disarm arrives with no prior arm event the drone was already
        # armed before logging started.  Promote the fallback accumulator
        # (collecting every message since the log opened) directly into
        # current_flight so none of that data is lost.
        if not is_armed:
            if current_flight is None:
                print("  ℹ️  Disarm with no prior arm — "
                      "promoting fallback as Flight Run #1.")
                current_flight             = fallback
                current_flight['arm_time'] = None   # log start, exact time unknown
                is_armed                   = True   # allow close block below to run
            else:
                return   # nothing to close
        is_armed = False
        if current_flight:
            current_flight['disarm_time'] = time_us
            disarm_time_us               = time_us
            _fill_post_disarm_from_window(current_flight, time_us)
            flights.append(current_flight)
            current_flight = None
    def _collect(target, m_type, m, time_us):
        """
        Route a single message into the correct arrays of the target record.

        All checks use m_type_upper so pymavlink's internal binary-to-name
        remapping (e.g. VBAT -> BAT, lowercase variants) never silently drops
        data.  Altitude is checked independently of GPS so ACC/AHR2/CTUN are
        always evaluated even when an empty GPS header already matched.

        Battery  : any type whose uppercase form is in BATT_MSG_TYPES, OR
                   whose name contains 'BAT' (catches BATTERY, BATT2, etc.)
                   Attribute cascade: Volt -> V -> Volts / Curr -> C -> Current
        GPS      : coordinates (Lat, Lng) and satellites (NSats) only
        Altitude : GPS.Alt first; if absent or zero, try ACC / AHR2 / CTUN
                   (both checks are independent — no elif short-circuit)
        Modes    : MODE.Mode, consecutive duplicates suppressed
        """
        m_type_upper = m_type.upper()

        # ── 1. Battery (case-insensitive + partial-name fallback) ─────────
        if m_type_upper in BATT_MSG_TYPES or 'BAT' in m_type_upper:
            volt = getattr(m, 'Volt', getattr(m, 'V', getattr(m, 'Volts', None)))
            curr = getattr(m, 'Curr', getattr(m, 'C', getattr(m, 'Current', 0.0)))
            if volt is not None:
                target['volt_samples'].append((time_us, float(volt)))
            if curr is not None:
                target['currents'].append(float(curr))

        # ── 2. GPS coordinates and satellites ────────────────────────────
        if m_type_upper == 'GPS':
            spd  = getattr(m, 'Spd',   getattr(m, 'GSpd', None))
            lat  = getattr(m, 'Lat',   None)
            lng  = getattr(m, 'Lng',   None)
            sats = getattr(m, 'NSats', None)

            if spd is not None and spd != 0:
                target['speeds'].append(float(spd))
            if lat is not None and lng is not None and lat != 0 and lng != 0:
                target['lats'].append(int(lat))
                target['lngs'].append(int(lng))
            if sats is not None:
                target['sat_counts'].append(int(sats))

        # ── 3. Altitude — independent check so fallback sensors are never
        #       short-circuited by a GPS block that matched but had no Alt ──
        alt = None
        if m_type_upper == 'GPS':
            alt = getattr(m, 'Alt', None)

        if (alt is None or alt == 0) and m_type_upper in ALT_FALLBACK_MSG_TYPES:
            alt = getattr(m, 'Alt', None)

        if alt is not None and alt != 0:
            target['altitudes'].append(float(alt))

        # ── 4. Flight modes ───────────────────────────────────────────────
        if m_type_upper == 'MODE':
            mode_attr = getattr(m, 'Mode', None)
            if mode_attr is not None:
                mode_name = str(mode_attr)
                modes = target['modes_used']
                if not modes or modes[-1] != mode_name:
                    modes.append(mode_name)

    # ── Post-disarm voltage window helper ─────────────────────────────────
    def _fill_post_disarm_from_window(flight_record, disarm_us):
        """
        Collect voltages from the 5 seconds (5,000,000 µs) immediately
        after disarm_us out of the already-accumulated volt_samples list.
        Falls back to the last-5-seconds slice if nothing follows disarm.
        """
        if disarm_us is None:
            return
        window = [
            v for t, v in flight_record['volt_samples']
            if t is not None and disarm_us <= t <= disarm_us + 5_000_000
        ]
        if window:
            flight_record['post_disarm_volts'] = window
        else:
            # No samples after disarm — use the last 5 seconds of the array
            cutoff = (flight_record['volt_samples'][-1][0] - 5_000_000
                      if flight_record['volt_samples'] else None)
            if cutoff is not None:
                flight_record['post_disarm_volts'] = [
                    v for t, v in flight_record['volt_samples']
                    if t is not None and t >= cutoff
                ]

    # ── Main parse loop ───────────────────────────────────────────────────
    while True:
        try:
            m = mlog.recv_match()
            if m is None:
                break
        except Exception:
            continue

        m_type  = m.get_type()
        time_us = getattr(m, 'TimeUS', None)

        # ARM / DISARM via ARM message
        if m_type == 'ARM':
            arm_state = getattr(m, 'ArmState', None)
            if arm_state == 1:
                do_arm(time_us)
            elif arm_state == 0:
                do_disarm(time_us)

        # ARM / DISARM via EV (Event) message
        elif m_type == 'EV':
            ev_id = getattr(m, 'Id', None)
            if ev_id == EV_ARM:
                do_arm(time_us)
            elif ev_id == EV_DISARM:
                do_disarm(time_us)

        # Feed telemetry into active flight record AND fallback
        if current_flight:
            _collect(current_flight, m_type, m, time_us)
        _collect(fallback, m_type, m, time_us)

    # ── End-of-file cleanup ───────────────────────────────────────────────

    # Capture a log that was cut off before an explicit DISARM message
    if current_flight and current_flight not in flights:
        if current_flight['volt_samples'] or current_flight['altitudes']:
            # Use last-5-seconds proxy for landing voltage
            _fill_post_disarm_from_window(current_flight, None)
            flights.append(current_flight)

    mlog.close()

    # ── Universal fallback: no ARM/DISARM tokens found at all ─────────────
    if not flights:
        has_data = (
            len(fallback['volt_samples']) > 0 or
            len(fallback['currents'])     > 0 or
            len(fallback['altitudes'])    > 0
        )
        if has_data:
            print("  ⚠️  No ARM/DISARM transitions detected — "
                  "bundling entire log as a single Flight Run #1.")
            # Landing voltage = average of the last 5 seconds of the log
            _fill_post_disarm_from_window(fallback, None)
            flights = [fallback]
        else:
            print("  ℹ️  No usable telemetry data found in this log.")
            return []

    # ── No junk filter (MIN_SAMPLES removed as requested) ─────────────────
    print(f"  Parsed {len(flights)} flight session(s) from log.")
    return flights


# ═══════════════════════════════════════════════════════════════════
# STEP 7 — HTML report builder (WeasyPrint PDF output)
# ═══════════════════════════════════════════════════════════════════

_CSS = """
@page {
    size: A4;
    margin: 20mm 15mm;
    @bottom-right {
        content: counter(page);
        font-size: 9pt;
        color: #7f8c8d;
        font-family: sans-serif;
    }
}

* {
    box-sizing: border-box;
    margin: 0;
    padding: 0;
}

body {
    font-family: 'Helvetica Neue', Helvetica, Arial, sans-serif;
    font-size: 10.5pt;
    color: #333333;
    background: #ffffff;
}

.report-header {
    border-bottom: 3px solid #2c3e50;
    padding-bottom: 10mm;
    margin-bottom: 8mm;
}

.report-header h1 {
    font-size: 20pt;
    color: #2c3e50;
    letter-spacing: 0.5px;
    margin-bottom: 3mm;
}

.report-header .meta {
    font-size: 9pt;
    color: #7f8c8d;
}

.flight-block {
    page-break-after: always;
    padding-top: 4mm;
}

.flight-block:last-child {
    page-break-after: avoid;
}

.flight-block h2 {
    font-size: 14pt;
    color: #2c3e50;
    border-left: 4px solid #2980b9;
    padding-left: 6px;
    margin-bottom: 5mm;
}

table {
    width: 100%;
    border-collapse: collapse;
    margin-bottom: 6mm;
}

thead th {
    background-color: #2c3e50;
    color: #ffffff;
    font-size: 9.5pt;
    font-weight: 600;
    padding: 6px 10px;
    text-align: left;
    letter-spacing: 0.3px;
}

tbody tr:nth-child(odd) {
    background-color: #f9f9f9;
}

tbody tr:nth-child(even) {
    background-color: #ffffff;
}

tbody td {
    padding: 5px 10px;
    font-size: 10pt;
    color: #333333;
    border-bottom: 1px solid #e8e8e8;
}

tbody td:first-child {
    font-weight: 600;
    color: #2c3e50;
    width: 55%;
}

.section-row td {
    background-color: #ecf0f1 !important;
    color: #2c3e50 !important;
    font-size: 8.5pt;
    font-weight: 700;
    letter-spacing: 0.8px;
    text-transform: uppercase;
    padding: 4px 10px;
}

.no-data {
    color: #7f8c8d;
    font-style: italic;
    margin-top: 10mm;
    font-size: 10pt;
}
"""


def _flight_html_block(flight_num, fl):
    """
    Compute all metrics for one flight session and return its HTML <div>.

    Voltage storage: fl['volt_samples'] is a list of (TimeUS, float) tuples.
    All other arrays are plain float / int lists.
    """

    # ── Extract plain voltage list from timestamped tuples ────────────────
    volt_list = [v for _, v in fl['volt_samples']]

    # ── Battery metrics ───────────────────────────────────────────────────
    tkoff_v  = volt_list[0] if volt_list else 0.0
    max_curr = max(fl['currents'])                        if fl['currents'] else 0.0
    avg_curr = sum(fl['currents']) / len(fl['currents'])  if fl['currents'] else 0.0

    # Landing voltage: post-disarm 5 s avg if available; else last-5s proxy
    p_volts   = fl.get('post_disarm_volts', [])
    landing_v = (sum(p_volts) / len(p_volts)) if p_volts \
                else (volt_list[-1] if volt_list else 0.0)

    # ── Altitude / speed ──────────────────────────────────────────────────
    max_alt = max(fl['altitudes']) if fl['altitudes'] else 0.0
    max_spd = max(fl['speeds'])    if fl['speeds']    else 0.0

    # ── GPS coordinates — scaled /1e7; graceful bench-test fallback ───────
    if fl['lats'] and fl['lngs']:
        tkoff_coord = f"{fl['lats'][0]  / 1e7:.6f}, {fl['lngs'][0]  / 1e7:.6f}"
        land_coord  = f"{fl['lats'][-1] / 1e7:.6f}, {fl['lngs'][-1] / 1e7:.6f}"
    else:
        tkoff_coord = "No GPS Lock (Bench Test)"
        land_coord  = "No GPS Lock (Bench Test)"

    # ── Satellite count ───────────────────────────────────────────────────
    avg_sats = (sum(fl['sat_counts']) / len(fl['sat_counts'])
                if fl['sat_counts'] else 0.0)

    # ── Mode sequence ─────────────────────────────────────────────────────
    modes_str = ' → '.join(fl['modes_used']) if fl['modes_used'] else 'None'

    rows = f"""
        <tr class="section-row"><td colspan="2">Battery</td></tr>
        <tr><td>Takeoff Voltage</td><td>{tkoff_v:.2f} V</td></tr>
        <tr><td>Landing Voltage (5 s avg)</td><td>{landing_v:.2f} V</td></tr>
        <tr><td>Max Current</td><td>{max_curr:.2f} A</td></tr>
        <tr><td>Average Current</td><td>{avg_curr:.2f} A</td></tr>
        <tr class="section-row"><td colspan="2">GPS</td></tr>
        <tr><td>Max Altitude</td><td>{max_alt:.2f} m</td></tr>
        <tr><td>Max Ground Speed</td><td>{max_spd:.2f} m/s</td></tr>
        <tr><td>Takeoff Coordinates</td><td>{tkoff_coord}</td></tr>
        <tr><td>Landing Coordinates</td><td>{land_coord}</td></tr>
        <tr><td>Avg Satellite Count</td><td>{avg_sats:.1f}</td></tr>
        <tr class="section-row"><td colspan="2">Flight Modes</td></tr>
        <tr><td>Mode Sequence</td><td>{modes_str}</td></tr>
    """

    return f"""
    <div class="flight-block">
        <h2>Flight Run #{flight_num}</h2>
        <table>
            <thead>
                <tr>
                    <th>Parameter</th>
                    <th>Value</th>
                </tr>
            </thead>
            <tbody>
                {rows}
            </tbody>
        </table>
    </div>
    """


def build_html_report(log_id, flights):
    """Assemble the complete HTML document string."""
    generated_at = datetime.now().strftime("%Y-%m-%d  %H:%M:%S")

    if flights:
        body_content = "".join(
            _flight_html_block(i, fl) for i, fl in enumerate(flights, 1)
        )
    else:
        body_content = (
            '<p class="no-data">'
            'No valid flight sessions could be recovered from this log file. '
            'The raw .BIN file has been stored on the NAS for manual inspection.'
            '</p>'
        )

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <title>Flight Logs Analysis Report — Log ID {log_id}</title>
    <style>{_CSS}</style>
</head>
<body>
    <div class="report-header">
        <h1>Flight Logs Analysis Report</h1>
        <div class="meta">
            Log ID: <strong>{log_id}</strong> &nbsp;|&nbsp;
            Author: Prannav prakash &nbsp;|&nbsp;
            Generated: {generated_at}
        </div>
    </div>
    {body_content}
</body>
</html>
"""


def analyze_bin_and_generate_pdf(bin_path, pdf_path, log_id):
    """Parse the .BIN, build the HTML report, and render to PDF via WeasyPrint."""
    flights      = parse_bin(bin_path)
    html_content = build_html_report(log_id, flights)
    HTML(string=html_content).write_pdf(pdf_path)
    size_kb = os.path.getsize(pdf_path) / 1024
    print(f"  📄 PDF rendered: {pdf_path}  ({size_kb:.1f} KB)")
    return True


# ═══════════════════════════════════════════════════════════════════
# MAIN
# ═══════════════════════════════════════════════════════════════════

def main():
    master, fc_id            = connect_and_get_fc_id(BAUD_RATE)
    local_folder, nas_folder = ensure_dirs(fc_id)
    last_id, tracker_path    = read_tracker(fc_id)
    print(f"Last tracked log ID: {last_id}")

    all_logs = request_log_list(master)
    if not all_logs:
        print("No logs found on FC. Exiting.")
        sys.exit(0)

    new_logs = sorted(
        [(lid, sz) for lid, sz in all_logs.items() if lid > last_id],
        key=lambda x: x[0]
    )
    print(f"New logs to download: {len(new_logs)}")

    for log_id, total_size in new_logs:
        divider = "─" * 60
        print(f"\n{divider}")
        print(f"  Log ID {log_id}   ({total_size:,} bytes)")
        print(divider)

        bin_name       = f"{str(log_id).zfill(8)}.BIN"
        pdf_name       = f"Report_{str(log_id).zfill(8)}.pdf"
        local_bin_path = os.path.join(local_folder, bin_name)
        nas_bin_path   = os.path.join(nas_folder,   bin_name)
        local_pdf_path = os.path.join(local_folder, pdf_name)
        nas_pdf_path   = os.path.join(nas_folder,   pdf_name)

        # 1. Download BIN
        if not download_log(master, log_id, total_size, local_bin_path):
            continue

        # 2. Mirror BIN to NAS
        try:
            shutil.copy2(local_bin_path, nas_bin_path)
            print(f"  BIN mirrored → {nas_bin_path}")
        except Exception as e:
            print(f"  ❌ NAS BIN copy failed: {e}")
            continue

        # 3. Parse telemetry and render PDF
        print("  Parsing telemetry and rendering PDF ...")
        try:
            analyze_bin_and_generate_pdf(local_bin_path, local_pdf_path, log_id)
        except Exception as e:
            print(f"  ❌ PDF generation error: {e}")
            continue

        # 4. Mirror PDF to NAS
        try:
            shutil.copy2(local_pdf_path, nas_pdf_path)
            print(f"  PDF mirrored → {nas_pdf_path}")
        except Exception as e:
            print(f"  ❌ NAS PDF copy failed: {e}")
            continue

        # 5. Advance tracker — only after the full pipeline succeeds
        write_tracker(tracker_path, log_id)

    print("\n✅ All done.")


if __name__ == "__main__":
    main()