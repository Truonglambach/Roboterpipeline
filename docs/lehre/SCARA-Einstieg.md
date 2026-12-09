# Stäubli-SCARA im Verständnis-Modus

Öffne [Staeubli_Scara.stp](Staeubli_Scara.stp) im Roboter-Import. Die ungefähren Gesamtmaße
erscheinen sofort als Maßlinien am Modell. Beim Einrichten eines Gelenks
kommen Höhe, Durchmesser und Achsversätze hinzu. **Alle CAD-Maße** ergänzt
auch sehr kleine Versätze und die Achskoordinaten zum STEP-Ursprung,
soweit sie sich von den gezeigten Maßen unterscheiden. Beim Bewegen gelten
die Maßlinien weiterhin für die CAD-Nullstellung.

1. Aktiviere **Verständnis-Modus** links unter dem Baum. Bei einer schon
   eingerichteten Datei kannst du vorher **Einrichtung zurücksetzen …** wählen.
2. Klappe im Baugruppenbaum die Hauptbaugruppe auf. Wähle **Sockel festlegen**,
   markiere **SBAS00321A_1_2_3** und übernimm die Auswahl.
3. Wähle **Gelenk hinzufügen** und **SBAS00322A_1_2_3**. Nach der Übernahme
   markiert die türkise Linie die senkrechte Lagerstelle. In der Maßbox
   siehst du die Lage des gewählten Punkts auf dieser Linie.
4. Übertrage X, Y und Z in die drei Felder rechts. Wähle **Drehgelenk** und
   für diese Übung **Senkrecht nach oben (+Z)**. **Eingaben prüfen** gibt
   die Bewegungsvorschau frei. Nutze zum Testen −30°, +30° und 5°/s.
5. Lege das nächste Gelenk an, wähle **SBAS00323A_1_2_3** und wiederhole
   den Ablauf. Falls mehrere Lagerstellen angeboten werden, wähle die
   bei **X 110 mm**. Vergleiche unter **Alle CAD-Maße** mit dem ersten Gelenk.
   Klicke in der Zeichnung auf **Versatz Z 20 mm**. Die Ansicht zoomt auf
   die beiden Bezugspunkte und hebt dieses Maß gelb hervor. Mit **Esc**
   oder erneutem Klick kehrst du zur bisherigen Ansicht zurück.

| Lagerstelle | X | Y | Höhe über der Sockelunterkante |
| --- | ---: | ---: | ---: |
| Erste Drehachse | 0 mm | 0 mm | 325 mm |
| Zweite Drehachse | 110 mm | 0,012 mm | 345 mm |

Die zweite Lagerstelle liegt im Modell 20 mm höher. Die Höhe bezieht sich
auf den angezeigten CAD-Punkt. Auf derselben senkrechten Linie liegen auch
höhere und tiefere Punkte. Die Durchmesseranzeige bezieht sich bei einem
Paarvorschlag auf den kleineren Zylinder. Der eingegebene Drehsinn legt
fest, welche Reglerbewegung als positiv gilt. Die Grenzen und das Tempo
im Beispiel sind Übungswerte.

**Aufgabe.** Sage vor dem Verschieben des Reglers voraus, welche Arme sich bei
Gelenk 1 und bei Gelenk 2 mitbewegen. Vergleiche dann deine Vorhersage mit der
Vorschau. Öffne anschließend **Geometrie & Rechnung**, um die Begriffe
Achspunkt, Achsrichtung und Versatz mit den sichtbaren Maßen zu verbinden.
