"""
orca_server.py  –  Serial → WebSocket bro for Orca-dashboard v3
Støtter: BOAT_STATUS, SURVIVAL, ACK, ERROR, UNKNOWN
"""

import threading
import serial
import json
import time
import os
import csv
from datetime import datetime
from pathlib import Path

from flask import Flask, send_from_directory
from flask_sock import Sock

PORT     = "COM9"
BAUDRATE = 115200
HOST     = "127.0.0.1"
WEB_PORT = 5000

app  = Flask(__name__)
sock = Sock(app)

# Siste kjente state
latest_boat     = None   # dict med parsed BOAT_STATUS
latest_survival = None   # dict med parsed SURVIVAL

connected_clients = set()
clients_lock      = threading.Lock()


# ── CSV-logging ────────────────────────────────────────────────────────────────

CSV_HEADER = [
    # Metadata
    "timestamp", "boat_millis", "seq",
    # Båt – modus/kontroll
    "mode", "batteryMv", "motor", "rudder",
    # Båt – GPS
    "boat_lat", "boat_lon", "boat_alt", "boat_sats",
    # Båt – navigasjon
    "headingDeg", "courseDeg", "speedMS",
    # Båt – IMU
    "rollDeg", "pitchDeg", "yawDeg",
    # Båt – sensor/signal
    "boat_water", "boat_rssi", "boat_snr",
    # Survival – finnes bare hvis vi har mottatt en pakke
    "surv_millis", "surv_mode", "surv_sats",
    "surv_lat", "surv_lon", "surv_alt",
    "surv_water", "surv_rssi", "surv_snr",
]

_csv_file   = None   # åpen filreferanse
_csv_writer = None   # csv.writer
_csv_lock   = threading.Lock()


def _next_log_path() -> Path:
    """Returnerer neste ledige logg-sti, f.eks. logs/09.05/test-3.csv"""
    now     = datetime.now()
    day_dir = Path("logs") / now.strftime("%d.%m")
    day_dir.mkdir(parents=True, exist_ok=True)
    n = 1
    while True:
        p = day_dir / f"test-{n}.csv"
        if not p.exists():
            return p
        n += 1


def init_logger():
    """Kalles én gang ved oppstart – åpner CSV-filen og skriver header."""
    global _csv_file, _csv_writer
    path = _next_log_path()
    _csv_file   = open(path, "w", newline="", encoding="utf-8")
    _csv_writer = csv.writer(_csv_file)
    _csv_writer.writerow(CSV_HEADER)
    _csv_file.flush()
    print(f"[Log] Logger til {path.resolve()}")


def log_boat_row(boat: dict, survival):
    """Skriv én rad med båtdata + siste kjente survival-data (eller tomme felt)."""
    global _csv_writer, _csv_file
    if _csv_writer is None:
        return
    s = survival  # kan være None
    row = [
        datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
        boat["millis"],
        boat["seq"],
        boat["mode"],
        boat["batteryMv"],
        boat["motor"],
        boat["rudder"],
        boat["lat"],
        boat["lon"],
        boat["alt"],
        boat["sats"],
        boat["headingDeg"],
        boat["courseDeg"],
        boat["speedMS"],
        boat["rollDeg"],
        boat["pitchDeg"],
        boat["yawDeg"],
        boat["water"],
        boat["rssi"],
        boat["snr"],
        # Survival-felt – tomme strenger hvis ingen pakke mottatt ennå
        s["millis"]  if s else "",
        s["mode"]    if s else "",
        s["sats"]    if s else "",
        s["lat"]     if s else "",
        s["lon"]     if s else "",
        s["alt"]     if s else "",
        s["water"]   if s else "",
        s["rssi"]    if s else "",
        s["snr"]     if s else "",
    ]
    with _csv_lock:
        _csv_writer.writerow(row)
        _csv_file.flush()   # skriv til disk med en gang – ikke mist data ved krasj


# ── Parsefunksjoner ────────────────────────────────────────────────────────────

def parse_boat_status(parts):
    """
    BOAT_STATUS,millis,seq,mode,batteryMv,headingDeg,motor,rudder,
                lat,lon,alt,water,speedMS,courseDeg,sats,
                rollDeg,pitchDeg,yawDeg,rssi,snr
    Indeks:     0      1      2   3    4         5    6     7
                8   9   10   11     12       13     14
                15      16       17   18   19
    Totalt: 20 felt
    """
    if len(parts) < 20:
        return None, f"BOAT_STATUS for kort: {len(parts)} felt, forventet 20"
    try:
        return {
            "packet":    "BOAT_STATUS",
            "millis":    int(parts[1]),
            "seq":       int(parts[2]),
            "mode":      int(parts[3]),
            "batteryMv": int(parts[4]),
            "headingDeg":float(parts[5]),
            "motor":     int(parts[6]),
            "rudder":    int(parts[7]),
            "lat":       float(parts[8]),
            "lon":       float(parts[9]),
            "alt":       int(parts[10]),
            "water":     int(parts[11]),
            "speedMS":   float(parts[12]),
            "courseDeg": float(parts[13]),
            "sats":      int(parts[14]),
            "rollDeg":   float(parts[15]),
            "pitchDeg":  float(parts[16]),
            "yawDeg":    float(parts[17]),
            "rssi":      int(parts[18]),
            "snr":       float(parts[19]),
        }, None
    except (ValueError, IndexError) as e:
        return None, f"BOAT_STATUS parsefeil: {e}"


def parse_survival(parts):
    """
    SURVIVAL,millis,mode,sats,lat,lon,alt,water,rssi,snr
    Indeks:  0      1    2    3   4   5   6  7     8   9
    Totalt: 10 felt
    """
    if len(parts) < 10:
        return None, f"SURVIVAL for kort: {len(parts)} felt, forventet 10"
    try:
        return {
            "packet": "SURVIVAL",
            "millis": int(parts[1]),
            "mode":   int(parts[2]),
            "sats":   int(parts[3]),
            "lat":    float(parts[4]),
            "lon":    float(parts[5]),
            "alt":    int(parts[6]),
            "water":  int(parts[7]),
            "rssi":   int(parts[8]),
            "snr":    float(parts[9]),
        }, None
    except (ValueError, IndexError) as e:
        return None, f"SURVIVAL parsefeil: {e}"


def parse_ack(parts):
    """ACK,millis,rssi,snr"""
    if len(parts) < 4:
        return None, "ACK for kort"
    try:
        return {
            "packet": "ACK",
            "millis": int(parts[1]),
            "rssi":   int(parts[2]),
            "snr":    float(parts[3]),
        }, None
    except (ValueError, IndexError) as e:
        return None, f"ACK parsefeil: {e}"


def parse_error(parts, raw):
    """ERROR,millis,melding..."""
    millis = 0
    if len(parts) >= 2:
        try:
            millis = int(parts[1])
        except ValueError:
            pass
    return {
        "packet": "ERROR",
        "millis": millis,
        "raw":    raw,
    }, None


def parse_unknown(parts):
    """UNKNOWN,millis,src,type,len"""
    if len(parts) < 5:
        return {
            "packet": "UNKNOWN",
            "millis": 0,
            "src":    0,
            "type":   0,
            "len":    0,
            "raw":    ",".join(parts),
        }, None
    try:
        return {
            "packet": "UNKNOWN",
            "millis": int(parts[1]),
            "src":    int(parts[2]),
            "type":   int(parts[3]),
            "len":    int(parts[4]),
        }, None
    except (ValueError, IndexError) as e:
        return None, f"UNKNOWN parsefeil: {e}"


KNOWN_TYPES = {"BOAT_STATUS", "SURVIVAL", "ACK", "ERROR", "UNKNOWN"}


def parse_line(raw):
    """
    Returnerer (parsed_dict, error_str).
    parsed_dict = None ved parse-feil.
    error_str   = None ved suksess.
    """
    line = raw.strip()
    if not line:
        return None, None

    parts = line.split(",")
    ptype = parts[0].strip()

    if ptype not in KNOWN_TYPES:
        return None, None  # ignorer oppstartslinjer / debug

    if ptype == "BOAT_STATUS":
        return parse_boat_status(parts)
    elif ptype == "SURVIVAL":
        return parse_survival(parts)
    elif ptype == "ACK":
        return parse_ack(parts)
    elif ptype == "ERROR":
        return parse_error(parts, line)
    elif ptype == "UNKNOWN":
        return parse_unknown(parts)

    return None, None


# ── Broadcast til alle WebSocket-klienter ──────────────────────────────────────

def broadcast(data):
    global connected_clients
    msg = json.dumps(data, ensure_ascii=False)
    with clients_lock:
        dead = set()
        for ws in connected_clients:
            try:
                ws.send(msg)
            except Exception:
                dead.add(ws)
        connected_clients -= dead


# ── Serieport-tråd ─────────────────────────────────────────────────────────────

def serial_reader():
    global latest_boat, latest_survival
    while True:
        try:
            print(f"[Serial] Kobler til {PORT} @ {BAUDRATE} baud …")
            ser = serial.Serial(PORT, BAUDRATE, timeout=0.1)
            print(f"[Serial] Tilkoblet {PORT}")
            while True:
                try:
                    raw = ser.readline().decode(errors="ignore")
                except Exception as e:
                    print(f"[Serial] Lesefeil: {e}")
                    break

                data, err = parse_line(raw)

                if err:
                    print(f"[Parse] {err} | rå: {raw.strip()!r}")
                    # Send parsefeil som ERROR-pakke til dashboard
                    broadcast({"packet": "ERROR", "millis": 0, "raw": f"PARSEFEIL: {err}"})
                    continue

                if data is None:
                    continue

                # Oppdater siste kjente state
                if data["packet"] == "BOAT_STATUS":
                    latest_boat = data
                    # Logg én rad for hver BOAT_STATUS-pakke
                    log_boat_row(latest_boat, latest_survival)
                elif data["packet"] == "SURVIVAL":
                    latest_survival = data

                broadcast(data)

        except serial.SerialException as e:
            print(f"[Serial] Feil: {e}. Prøver igjen om 3 sekunder …")
            time.sleep(3)


# ── WebSocket-endepunkt ────────────────────────────────────────────────────────

@sock.route("/ws")
def websocket_handler(ws):
    global connected_clients
    print("[WS] Ny klient tilkoblet")
    with clients_lock:
        connected_clients.add(ws)

    # Send siste kjente state til ny klient
    for pkt in [latest_boat, latest_survival]:
        if pkt is not None:
            try:
                ws.send(json.dumps(pkt, ensure_ascii=False))
            except Exception:
                pass

    try:
        while True:
            ws.receive(timeout=60)
    except Exception:
        pass
    finally:
        with clients_lock:
            connected_clients.discard(ws)
        print("[WS] Klient frakoblet")


# ── HTTP: server dashboard-filen ────────────────────────────────────────────────

@app.route("/")
def index():
    folder = os.path.dirname(os.path.abspath(__file__))
    return send_from_directory(folder, "dashboard.html")


# ── Start ───────────────────────────────────────────────────────────────────────

if __name__ == "__main__":
    init_logger()
    t = threading.Thread(target=serial_reader, daemon=True)
    t.start()
    print(f"\n✅  Server startet!  Åpne  http://{HOST}:{WEB_PORT}  i nettleseren.\n")
    app.run(host=HOST, port=WEB_PORT, debug=False)
