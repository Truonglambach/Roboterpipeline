# Roboter-Import für Windows

Die eigenständige Windows-x64-App bildet den Klickassistenten aus Variante B ab.
`RoboterImport.exe` per Doppelklick starten. Der Build bringt Python, den
STEP-Kernel und die grafische Oberfläche mit. CAD-Daten werden lokal verarbeitet.

1. **STEP öffnen** und die Baugruppe auswählen.
2. **Sockel festlegen** wählen, die Grundplatte im Modell anklicken und
   im Hinweis über der Grafik auf **Fertig** klicken. Für eine ganze Unterbaugruppe lässt sich
   **Unterbaugruppe wählen** einschalten. In der Grafik fügt jeder Klick ein
   Bauteil zur Auswahl hinzu oder wählt es wieder ab. Im Baugruppenbaum ist
   Mehrfachauswahl mit Strg-Klick möglich. Unzugeordnete Teile bleiben fest.
3. **Gelenk hinzufügen** wählen, den nächsten bewegten Körper anklicken und
   mit **Fertig** bestätigen. Rechts öffnet sich das separate Fenster **Gelenk bearbeiten**.
   Der Assistent beginnt am Sockel und verwendet danach
   den zuletzt verbundenen Körper. Über **Ausgangspunkt anklicken** lässt sich
   ein bereits verbundener Körper auswählen.
4. Bei einem eindeutigen, koaxialen Zylinderpaar mit passenden Radien zeigt der
   Assistent einen Achsvorschlag. Bei abgestuften Radien kann **Gemeinsame
   Zylinderachsen** einen Kandidaten zur Auswahl anbieten. Alternativ die passende
   Zylinderfläche der beiden beteiligten Körper anklicken. Der Pfeil zeigt die Richtung, gelbe Teile
   bewegen sich mit. **Achsdaten bearbeiten** erlaubt die manuelle Eingabe.
   Bei Bedarf die Richtung umkehren.
5. Mit dem Regler eine kleine Testbewegung prüfen. Dann Gelenkart, Grenzen
   und Tempo eingeben und unten **Gelenk übernehmen** wählen. Fehlende oder
   ungültige Einträge werden markiert. Die STEP-Stellung
   entspricht null. Drehwerte liegen in Grad, Schubwerte in Millimetern.
   Die kurze Vorschau vor dem Speichern verwendet ±5° bzw. ±2 mm.
6. Weitere Gelenke hinzufügen oder das **Modellpaket exportieren**. Das ZIP
   enthält Originaldatei, Vorkommensstruktur, Gelenke, B-Rep, URDF/SRDF und Netze.

Für die Beispielbaugruppe die **Grundplatte** als Sockel markieren. Für das
erste Gelenk **Unterbaugruppe wählen** einschalten und einen der Zylinder
anklicken. So bilden beide Zylinder einen bewegten Körper. Eine Zylinderfläche
als Achse wählen. Mit einem Drehgelenk von −45° bis 45° bei 15°/s lässt sich
die Bewegung des zweiten Zylinders gut sehen.

Bestätigte Gelenke speichert der Assistent automatisch im Benutzerprofil.
Beim erneuten Öffnen einer bytegleichen STEP-Datei wird die Kette anhand ihres
SHA-256 und der Vorkommensstruktur wieder zugeordnet. Unter Windows liegen die
Daten in `%LOCALAPPDATA%/RoboterImport/Gelenkketten`. Bei einem geänderten
STEP-Export müssen die Zuordnungen erneut geprüft und eingetragen werden.

## Verständnis-Modus für die Lehre

Aktiviere **Verständnis-Modus** unter dem Baugruppenbaum. Wähle Sockel und
bewegte Körper wie im Assistenten. Oberhalb der 3D-Ansicht liest du Maße ab.
Wähle bei mehreren Trefferlinien eine **Lagerstelle** oder klicke auf eine
sichtbare Zylinderfläche der ausgewählten Teile. **Alle CAD-Maße** ergänzt
Versätze, Richtungskomponenten und die ungefähren Gesamtmaße.
Trage die X/Y/Z-Werte ein und wähle Gelenkart und Richtung. Für eine senkrechte
Achse reicht eine Auswahl wie **Senkrecht nach oben (+Z)**. **Eingaben
prüfen** vergleicht die Linie im Hintergrund mit passenden CAD-Zylinderpaaren.
Die Rückmeldung setzt keine Werte ein. Nach der Prüfung kannst du die
Vorschau nutzen, Grenzen eintragen und das Gelenk übernehmen.

Der Vergleich akzeptiert bis zu 0,5 mm Abstand des eingegebenen Punkts von
der Referenzlinie und bis zu 2° Richtungsabweichung. Beide Orientierungen
derselben Achse sind möglich. Gelenkart, Drehsinn und Grenzen prüfst du
separat. Ohne CAD-Referenzpaar begründest du die Linie anhand der Zeichnung
und testest die Bewegung in der Vorschau. Bei **Starr** entfällt die Achse.
Änderst du Achsdaten oder Gelenkart im Entwurf, prüfst du erneut.

[Arbeitsblatt und CAD-Aufgaben](../../docs/lehre/Arbeitsblatt-Kinematik.pdf) ·
[SCARA-Arbeitsblatt ohne Lösungen](../../docs/lehre/Arbeitsblatt-SCARA.pdf) ·
[Stäubli-SCARA-STEP](../../docs/lehre/Staeubli_Scara.stp) ·
[Einstieg mit der Stäubli-SCARA-Datei](../../docs/lehre/SCARA-Einstieg.md) ·
[Ubuntu-VM einrichten](../../docs/VM-Setup.md)

Mit **Einrichtung zurücksetzen …** unter dem Baugruppenbaum löschst du nach
Bestätigung den Sockel, die Körperzuordnungen und alle Gelenke für die gerade
geöffnete STEP-Datei. Die gespeicherte Einrichtung wird ebenfalls gelöscht.
Das Modell bleibt geöffnet und du kannst bei **Sockel festlegen** neu beginnen.

## Geometrie und Rechnung ansehen

Nach **Gelenk übernehmen** erscheint für jedes bewegliche Gelenk ein Schild
wie **Gelenk 1**. Das Schild, der markierte Punkt und sichtbare hervorgehobene
Zylinderflächen sind anklickbar. Das gewählte Gelenk ist orange, die anderen
sind türkis. Bei manuell eingetragenen Achsen verweist das Schild auf den
Achspunkt. Auch ein innen liegendes Gelenk bleibt über sein Schild erreichbar.
Ein Klick auf das Schild oder ein Doppelklick auf ein zugeordnetes Bauteil im
Baugruppenbaum öffnet **Gelenk bearbeiten**.

Die Ansicht zeigt ab dem STEP-Import Maßlinien mit Pfeilen und
Millimeterwerten. Zu den Gesamtmaßen kommen an der gewählten Lagerstelle
Höhe über der Sockelunterkante, Achsversätze und ein verfügbarer Durchmesser.
**Alle CAD-Maße** zeichnet auch sehr kleine Versätze und zusätzliche
Achskoordinaten relativ zum STEP-Ursprung. Ein Verweisstrich
markiert Maße, deren Endpunkte in der Ansicht nahezu zusammenfallen.
Alle Maßlinien behalten auch bei Bewegung den Bezug zur CAD-Nullstellung.
Klicke auf eine Maßlinie oder ihren Text. Die Ansicht zoomt auf die
Bezugspunkte, zeichnet das gewählte Maß gelb und blendet die übrigen
Maße aus. Ein weiterer Klick auf das Maß oder `Esc` stellt die vorige Ansicht wieder her.
**Geometrie &amp; Rechnung** zeigt die Zahlen vollständig und erklärt die
Berechnung für das gewählte Gelenk oder den aktuellen Achskandidaten.
Die Gleichungen erscheinen mit gesetzten Vektoren, Indizes, Wurzeln und
Normen. Die Rechnung setzt die CAD-Werte in Millimetern ein. Darunter
steht die Übersicht der bestätigten Gelenkkette.

**Kinematik live** öffnet eine dunkle Übersicht zur Vorschau. Für jedes
Gelenk zeigt sie die Lage des Kindkörpers im Elternrahmen als 4×4-Matrix.
Die Positionsspalte verwendet Millimeter. Beim Bewegen des Vorschau-Reglers
werden die Werte in der vorhandenen Ansicht aktualisiert.

Ziehe am Schild eines bestätigten Gelenks, um die Bewegung direkt im Modell
zu testen. Drehgelenke ziehst du nach links oder rechts, Schubgelenke entlang
ihrer sichtbaren Achse. Blickst du genau auf die Schubachse, ziehe nach oben
oder unten. Die Vorschau hält die eingetragenen Gelenkgrenzen ein.
**Kinematik live** öffnet sich beim Ziehen und zeigt die 4×4-Matrizen des
gezogenen Gelenks und seiner nachgelagerten Körper relativ zum Sockel.
Beim Loslassen schließt es sich. Öffnest du **Kinematik live** über die
Schaltfläche oben, bleibt das Fenster offen.
**Zur CAD-Nullstellung** setzt alle Vorschaubewegungen zurück.

Die Jacobi-Matrix darunter beschreibt, wie die Geschwindigkeiten der
beweglichen Gelenke in der gewählten Kette zur Geschwindigkeit am Ursprung
des Endkörpers beitragen. Wähle den Endkörper oben im Fenster. Die Zeilen
verwenden Sockelkoordinaten. Für Drehgelenke gelten rad/s als Eingabe, für
Schubgelenke mm/s. Starre Verbindungen haben eine Transformationsmatrix
und liefern keine eigene Spalte in der Jacobi-Matrix.

Als Sockelhöhe verwendet der Importer den niedrigsten Punkt im Netz der
markierten Sockelteile. X und Y bleiben auf den Ursprung der STEP-Datei
bezogen. Die Höhe ist die Z-Koordinate des angegebenen Punkts auf der Achse
relativ zur Sockelunterkante. Bei einer vertikalen Achse kann ein anderer
Punkt auf derselben Linie eine andere Z-Koordinate haben.

Bei einem gemeinsamen Zylinderpaar zeigt das Fenster die beteiligten
Bauteile, Achsrichtungen, den seitlichen Abstand, die Radien und die axiale
Überdeckung. Darunter stehen die Rechnung und die Grenzwerte der Erkennung.

Die Vorschau berechnet die Bewegung aus den Gelenken. Sie dient der Kontrolle von
Zuordnung, Drehsinn und Weg. Die App prüft dabei weder Kollisionen noch reale
Anschläge. Bei großen Modellen reduziert der Viewer die angezeigten Dreiecke. Der
Export nutzt dieselben vollständigen Netze für URDF-Visualisierung und Kollision.
Falls eine CAD-Fläche mit relevanter Fläche nicht vernetzt werden kann, sperrt die
App den Export und benennt die betroffenen Vorkommen.

## 3D-Ansicht am Touchpad

Der Importer startet mit **OpenGL**. OpenCASCADE hält die Bauteile im
3D-Viewer und findet anklickbare CAD-Flächen in der Szene. Beim Verstellen
eines Gelenks ändert sich die Lage der betroffenen Körper. Die Maßlinien
bleiben lesbar und die Kinematik-Vorschau verwendet das volle Netz.

Falls die Grafikumgebung OpenGL nicht bereitstellt, schalte oben **OpenGL**
aus. Die kompatible Ansicht verwendet für Baugruppen bis 200.000 Dreiecke
im Stand das volle Netz und beim Ziehen ein vereinfachtes Netz. Bei Auswahl
mit fester Kamera bleiben die gezeichneten Flächen erhalten. Die App
ändert ihre Farbe und aktualisiert die Maßlinien.

- Im Auswahlschritt fügt ein kurzer Klick ein Bauteil hinzu oder wählt es ab.
  Beim Einrichten der Achse wählt ein Klick die passende Zylinderfläche.
- Mit gedrückter linker Taste ziehen dreht die Ansicht. Mit gedrückter
  Umschalttaste und linker Taste ziehen verschiebt sie.
- Zwei Finger auf dem Touchpad oder das Mausrad zoomen zum Mauszeiger.
- **Ansicht einpassen** oder **F** stellt die Ausgangsansicht wieder her.

Beim Navigieren und beim Bewegen des Gelenkreglers nutzt die Ansicht bei großen
Baugruppen eine schnellere Darstellung. Danach stellt sie die Details wieder her.

## Weitergabe an Linux

Das ZIP ist der Übergabepunkt für den bestehenden Linux-Stack. Es erzeugt noch
keine automatisch startbare MoveIt-Sitzung und enthält keine automatisch
freigeschalteten Kollisionspaare. Die bisherige KR16-Simulation und der
Versuchsrekorder benötigen für importierte Modelle einen eigenen Laufzeitadapter.

`restore_freecad.py` mit dem Python-Interpreter von FreeCAD ausführen. Das Script
erzeugt in einem neuen Zielordner ein editierbares `robot.FCStd` samt Baugruppenbaum
und Vorkommensplatzierungen. Es schreibt zugleich die URDF mit aufgelösten
Meshpfaden. Beim FreeCAD-AppImage muss dessen Bibliotheksverzeichnis auf
`PYTHONPATH` liegen.

```bash
PYTHONPATH="/pfad/zum/AppDir/usr/lib" /pfad/zum/AppDir/AppRun python \
  tools/variant_b/restore_freecad.py robotermodell.zip neuer-zielordner
```

## Windows-Build

In einer Windows-x64-Umgebung mit CPython 3.13 und Tk ausführen:

```powershell
powershell -ExecutionPolicy Bypass -File tools/variant_b/build-windows.ps1
```

Der Build verwendet die Windows-Pakete von OCP, Matplotlib Mathtext und
PyInstaller. Die Formeln werden lokal mit den gebündelten Schriften
gerendert. Das Ergebnis
liegt unter `tools/variant_b/dist/RoboterImport.exe`. Der hier erstellte Build
wurde mit Windows-Python 3.13.12 unter Wine erstellt und in einem Wine-Profil
ohne Python-Installation gestartet. Die Prüfung auf einem nativen Windows-PC
steht aus.

[Testplan und Protokolle für Entwicklung und Windows-Abnahme](TESTS.md)

## Export vom Kursmodell nach ROS 2

1. STEP-Datei öffnen und die Körper, Gelenke und Grenzen übernehmen.
2. **Modell nach ROS 2 exportieren** wählen und im Dialog den gewünschten
   Startnamen eingeben. Die Vorschau zeigt den Terminalbefehl, zum Beispiel
   `ros2 scara.step`. Beim erfolgreichen Export registriert die App den
   Befehl automatisch und kopiert den endgültigen Befehl in die Zwischenablage.
   Bei einem Namenskonflikt vergibt sie einen freien Namen.
3. Im Dialog **Lagerkontakte in MoveIt** gezielt Paare auswählen, die sich
   konstruktiv berühren. Für gewählte Paare prüft MoveIt die gegenseitige
   Kollision während des gesamten Hubs oder Drehwinkels nicht. Alle anderen
   Paare und alle sichtbaren Geometrien bleiben erhalten.
4. Den Speicherort für das portable ZIP wählen. Anschließend öffnet sich die
   ROS-Sitzung. RViz zeigt das Modell, der Achsdialog nimmt Gelenkziele entgegen
   und der Rekorder erfasst Soll- und Istwerte. Bei Kollisionen in der
   CAD-Nullstellung nennt der Importer die ermittelten Linkpaare.
   Für bewegliche Modelle bestätigt MoveIt die CAD-Nullstellung vor der
   Registrierung. Kollisionen stoppen die Freigabe mit einer Meldung zum
   Linkpaar. Das gespeicherte ZIP und eine bisher gültige Namenszuordnung
   bleiben für Diagnose und Korrektur verfügbar.
5. Die ROS-Sitzung mit **ROS 2 stoppen**, durch Schließen von RViz oder beim
   Terminalstart per Strg+C beenden. Im eingerichteten Kursterminal öffnet
   `ros2 scara.step` das Modell erneut. `ros2 scara.step --ansicht` öffnet
   RViz mit einfachen Gelenkreglern.

Das Bedienfenster **Zielplanung und Wegpunkte** nutzt dieselbe ttk-Gestaltung
wie die KR16-Demo. Gelenkziel und Skalierung eingeben, mit **1 Planen** den
Bewegungsweg berechnen und in der Tabelle prüfen. Ein Klick auf einen
Wegpunkt zeigt Tempo und Beschleunigung. **2 Virtuell ausführen** verwendet
den geprüften Plan. Ein geändertes Ziel oder eine geänderte Skalierung
fordert eine neue Planung. Die Zielvorschau in RViz zeigt die eingegebene
Gelenkstellung. Bei begrenzten Drehgelenken kann MoveIt nach einem erfolglosen
Planungsversuch auch einen anderen Drehweg zur gleichen Endpose prüfen. Für
die alternative Zielstellung werden nur ganze Umdrehungen innerhalb der
Gelenkgrenzen verwendet. Das Bedienfenster zeigt den tatsächlich geplanten
Achswert und alle Wegpunkte vor der Ausführung. Wenn der genaue Achswert
maßgeblich ist, lässt sich die Alternative im Bedienfenster abwählen.
**Simulation zurücksetzen** plant die Fahrt zur CAD-Nullstellung.
Über **Versuchsrekorder …** lässt sich die automatische Aufnahme der virtuellen
Ausführung ansehen, exportieren und separat in RViz wiedergeben.

Die unterstützte Mechanik ist ein Baum aus Dreh-, Schub- und starren Gelenken.
Der vollständige Modellstart nutzt Mock-Hardware und Gelenkraumplanung. Die
Kurskonfiguration nutzt den lokalen Rechner und ROS-Domain 61. Bei Bedarf kann
die Kursbetreuung einmalig `ROBOT_IMPORT_ROS_DOMAIN` setzen.

### Ubuntu-Kursrechner oder Ubuntu-Gast einrichten

Die Referenz ist Ubuntu 26.04.1 LTS x86_64 mit ROS 2 Lyrical. Den Kurs-Workspace
einmalig installieren. Für einen von der Kursbetreuung bereitgestellten
Rechner ist anschließend der Desktop-Start ausreichend.

```bash
# Im Checkout, mit installiertem ROS 2 Lyrical, rosdep und colcon
sudo apt install python3-venv python3-tk
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths ros2_ws/src --ignore-src -r -y
./scripts/build_ros2.sh
python3 -m venv local/robot-import-env
local/robot-import-env/bin/python -m pip install -r tools/variant_b/requirements-linux.txt
./scripts/start_robot_import.sh
```

Für den Desktop-Starter den absoluten Pfad zu `scripts/start_robot_import.sh`
als Startbefehl hinterlegen. Ein Kursterminal bezieht die Umgebung per
`source ros2_ws/install/setup.bash`, zum Beispiel im Profil eines dafür
vorgesehenen Terminal-Starters. Diese Einrichtung ist unabhängig davon,
wie viele Modelle später exportiert werden. Die ROS-Befehle, Daten und
Startprotokolle liegen unter `${XDG_DATA_HOME:-~/.local/share}/RoboterImport`.

Ein mitgebrachtes Modellpaket kann auf einem eingerichteten Linux-Rechner
importiert und gestartet werden.

```bash
ros2 run robot_import_bringup robot-import-model --bundle "/pfad/zum/Modell.zip" --name scara
```

### Windows-EXE unter Wine auf Ubuntu testen

Die EXE über `./tools/variant_b/start-wine.sh` öffnen. Dieser Starter
übergibt ROS-Export und Sitzungsstopp an den auf Ubuntu installierten
Kurs-Workspace. Die ausgewählte ZIP-Datei kann auch auf einem Wine-Laufwerk
liegen. Ein bereits geöffnetes Fenster muss nach dem Update neu gestartet
werden, damit Wine die Backend-Verbindung bekommt.

### Windows mit vorbereitetem WSL2 und WSLg

Die Windows-App speichert ein ZIP und kann das ROS-Backend in einer bereits
eingerichteten WSL2-Distribution aufrufen. Standardname ist `RoboterImport`.
Bei einem anderen Namen `ROBOT_IMPORT_WSL_DISTRO` für die Windows-App setzen.
Im Linux-Gast dieselben ROS-Pakete und denselben Workspace wie oben einrichten.
Im Gast den absoluten Pfad zu dessen Workspace-Setup hinterlegen.

```bash
mkdir -p "${XDG_CONFIG_HOME:-$HOME/.config}/roboter-import"
realpath ros2_ws/install/setup.bash > "${XDG_CONFIG_HOME:-$HOME/.config}/roboter-import/ros-setup"
```

Das im Windows-Dateidialog gespeicherte ZIP muss im Gast erreichbar sein.
RViz und der Rekorder öffnen sich über WSLg. Ohne erreichbares Backend
bleibt das ZIP zur Übergabe an einen Kursrechner oder eine separate
Ubuntu-VM erhalten. Die vollständige WSLg-Abnahme benötigt einen nativen
Windows-Rechner.
