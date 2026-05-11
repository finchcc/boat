import csv
from datetime import datetime
from math import radians, sin, cos, sqrt, atan2

filnavn = "./testdata/09.05/test-4.csv"

punkter = []

def avstand_meter(lat1, lon1, lat2, lon2):
    # Haversine-formelen
    R = 6371000  # Jordradius i meter

    lat1 = radians(lat1)
    lon1 = radians(lon1)
    lat2 = radians(lat2)
    lon2 = radians(lon2)

    dlat = lat2 - lat1
    dlon = lon2 - lon1

    a = sin(dlat / 2) ** 2 + cos(lat1) * cos(lat2) * sin(dlon / 2) ** 2
    c = 2 * atan2(sqrt(a), sqrt(1 - a))

    return R * c


with open(filnavn, "r", encoding="utf-8") as fil:
    reader = csv.DictReader(fil)

    for rad in reader:
        tid = datetime.strptime(rad["timestamp"], "%Y-%m-%d %H:%M:%S.%f")

        lat = float(rad["boat_lat"])
        lon = float(rad["boat_lon"])

        punkter.append((tid, lat, lon))


if len(punkter) < 2:
    print("For få punkter til å regne ut gjennomsnittshastighet.")
else:
    total_avstand = 0

    for i in range(1, len(punkter)):
        tid_forrige, lat_forrige, lon_forrige = punkter[i - 1]
        tid_ny, lat_ny, lon_ny = punkter[i]

        avstand = avstand_meter(lat_forrige, lon_forrige, lat_ny, lon_ny)
        total_avstand += avstand

    start_tid = punkter[0][0]
    slutt_tid = punkter[-1][0]

    total_tid_sekunder = (slutt_tid - start_tid).total_seconds()

    gjennomsnitt_ms = total_avstand / total_tid_sekunder
    gjennomsnitt_kmt = gjennomsnitt_ms * 3.6
    gjennomsnitt_knop = gjennomsnitt_ms * 1.94384

    print(f"Antall punkter: {len(punkter)}")
    print(f"Total avstand: {total_avstand:.2f} meter")
    print(f"Total tid: {total_tid_sekunder:.2f} sekunder")
    print(f"Gjennomsnittshastighet: {gjennomsnitt_ms:.3f} m/s")
    print(f"Gjennomsnittshastighet: {gjennomsnitt_kmt:.3f} km/t")
    print(f"Gjennomsnittshastighet: {gjennomsnitt_knop:.3f} knop")