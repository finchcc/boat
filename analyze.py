import csv
from datetime import datetime

filnavn = "./testdata/09.05/test-4.csv"
timestamps = []

with open(filnavn, "r", encoding="utf-8") as fil:
    reader = csv.DictReader(fil)

    for rad in reader:
        tid = datetime.strptime(rad["timestamp"], "%Y-%m-%d %H:%M:%S.%f")
        timestamps.append(tid)

if len(timestamps) < 2:
    print("For få pakker til å regne ut tidsforskjell.")
else:
    tidsforskjeller = []

    for i in range(1, len(timestamps)):
        diff = timestamps[i] - timestamps[i - 1]
        tidsforskjeller.append(diff.total_seconds())

    gjennomsnitt = sum(tidsforskjeller) / len(tidsforskjeller)

    print(f"Antall pakker: {len(timestamps)}")
    print(f"Antall tidsintervaller: {len(tidsforskjeller)}")
    print(f"Gjennomsnittlig tid mellom pakker: {gjennomsnitt:.3f} sekunder")