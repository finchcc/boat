import csv
import folium

filnavn = "./testdata/09.05/test-4.csv"

boat_points = []
surv_points = []

with open(filnavn, "r", encoding="utf-8") as fil:
    reader = csv.DictReader(fil)

    for rad in reader:
        # Båt
        boat_lat = float(rad["boat_lat"])
        boat_lon = float(rad["boat_lon"])
        boat_points.append((boat_lat, boat_lon))

        # Rescuepack / survivor
        surv_lat = float(rad["surv_lat"])
        surv_lon = float(rad["surv_lon"])
        surv_points.append((surv_lat, surv_lon))

# Senter kartet på første båtpunkt
start_lat, start_lon = boat_points[0]
kart = folium.Map(location=[start_lat, start_lon], zoom_start=18)

# Tegn rute for båt
folium.PolyLine(
    boat_points,
    color="blue",
    weight=4,
    opacity=0.8,
    tooltip="Båtens bevegelse"
).add_to(kart)

# Tegn rute for rescuepack / survivor
folium.PolyLine(
    surv_points,
    color="red",
    weight=4,
    opacity=0.8,
    tooltip="Rescuepack bevegelse"
).add_to(kart)

# Marker start og slutt for båt
folium.Marker(boat_points[0], tooltip="Båt start").add_to(kart)
folium.Marker(boat_points[-1], tooltip="Båt slutt").add_to(kart)

# Marker start og slutt for survivor
folium.Marker(surv_points[0], tooltip="Survivor start").add_to(kart)
folium.Marker(surv_points[-1], tooltip="Survivor slutt").add_to(kart)

# Lagre kartet
kart.save("bevegelse_kart.html")

print("Kart lagret som bevegelse_kart.html")