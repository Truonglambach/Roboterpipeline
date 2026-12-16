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
   markiere **SBAS00321A_1_2_3** und klicke **Fertig**.
3. Wähle **Gelenk hinzufügen** und **SBAS00322A_1_2_3**. Mit **Fertig** öffnet
   sich rechts **Gelenk bearbeiten**. Die türkise Linie markiert die senkrechte Lagerstelle. In der Maßbox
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

## Lehrmodell mit vier Achsen

Das [Lösungspaket](Staeubli_TS20-Loesung.zip) enthält den STEP-Stand, die
Bauteilzuordnungen und eine vereinfachte Gelenkkette für die ROS-2-Simulation.
Das Paket modelliert den Hub am Werkzeug. Beim realen TS20 liegt der Hub an
der Säule, kinematisch zwischen der ersten Drehung und der Ellbogendrehung.
Für ein 1:1-Modell des TS20 sind die Kinematik, die Gelenknullstellungen und
die Grenzen der konkreten Robotervariante aus Herstellerdaten zu übernehmen.
Die Einstiegsübung und das Arbeitsblatt enden nach den ersten beiden Gelenken.
[Kinematik des TS20, Universität Bahia](https://repositorio.ufba.br/bitstream/ri/39987/1/S%C3%A9rgio%20Silva.%20TCC%20-%20tese.pdf#page=68)

| Gelenk | Art | X [mm] | Y [mm] | Z [mm] | Minimum | Maximum | Tempo |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 · Erster Arm | Drehung | 0 | 0 | 325 | −90° | +90° | 5°/s |
| 2 · Zweiter Arm | Drehung | 110 | 0,012 | 345 | −90° | +90° | 5°/s |
| 3 · Werkzeughub | Schub | 220 | 0,012 | 275 | −25 mm | +25 mm | 5 mm/s |
| 4 · Werkzeugflansch | Drehung | 220 | 0,012 | 275 | −90° | +90° | 5°/s |

Alle Achsen zeigen nach +Z. Positive Winkel drehen von oben gesehen gegen den
Uhrzeigersinn. Der Hub bewegt die gesamte Werkzeugbaugruppe. Die vierte Achse
dreht diese Baugruppe um dieselbe Linie. Da im STEP ein separater Hubkörper
fehlt, hat das Hubglied im Export keine eigene Geometrie. Die Grenzen und das
Tempo in der Tabelle sind Simulationswerte.

Für die MoveIt-Kollisionsprüfung sind die drei direkt benachbarten Lagerpaare
ausgenommen. Diese Körper berühren oder überlappen sich in der CAD-Nullstellung.

Mit dem aktuellen ROS-2-Workspace lässt sich das Lösungspaket registrieren.
Nach dem Laden der Workspace-Umgebung aus dem Projektverzeichnis ausführen.

```bash
ros2 run robot_import_bringup robot-import-model --bundle docs/lehre/Staeubli_TS20-Loesung.zip --name ts20_loesung
```

Der [Exportgenerator](../../tools/variant_b/export_scara_solution.py) erstellt
das ZIP aus der mitgelieferten STEP-Datei.
