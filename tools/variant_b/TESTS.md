# Testplan für den Roboter-Import

Studierende sollen die Windows-x64-EXE als normale Benutzer starten können.
Für die Abnahme verwenden wir einen Windows-PC oder eine Windows-VM ohne
installiertes Python, ROS, Linux oder WSL und ohne Entwicklerwerkzeuge.
Die Testinstallation besteht aus der ausgelieferten ZIP-Datei.
Der schnellere Entwicklungscheck läuft zusätzlich unter Linux und Wine.

## Automatisierte Fälle

| Fall | Erwartung |
| --- | --- |
| Verschachtelte STEP-Baugruppe mit mehrfach verwendeter Geometrie | Beide Zylinder bleiben eigenständige Vorkommen. Ihre Platzierungen und Zuordnungen bleiben unterscheidbar. |
| Zuordnung im 3D-Bild | Sockel bleibt fest. Ein Klick ergänzt ein Bauteil, ein weiterer Klick entfernt es aus der Auswahl. Nach Übernahme wird der letzte verbundene Körper für das nächste Gelenk angeboten. |
| Achsvorschlag | Genau ein überlappendes koaxiales Paar ergibt einen Vorschlag. Getrennte und mehrdeutige Paare erfordern eine Auswahl. |
| Abgestufte Zylinderflächen | Eine gemeinsame Achslinie bei unterschiedlichen Radien kann als Option erscheinen. Sie wird erst durch Auswahl und Bestätigung übernommen. |
| Bewegung | Drehgelenk, Schubgelenk und starre Anbauten ergeben an bekannten Punkten die erwartete Position. Vorschau und Abbruch ändern die gespeicherte Kette erst nach Übernahme. |
| Ungültige Gelenke | Nullachse, nicht endliche Werte, ungültige Grenzen, fehlender Elternkörper und geschlossene Kette werden abgelehnt. |
| Wiederöffnen | Dieselbe STEP-Datei lädt auch nach Umbenennen ihre Kette. Andere Bytes oder unpassende Vorkommensplatzierungen übernehmen diese Kette nicht. |
| Export | STEP-Prüfsumme, Körperzuordnung, Gelenkposition, Einheit und STL-Größe stimmen. Fehlende Netze oder ein simulierter Schreibfehler überschreiben einen vorhandenen ZIP-Export nicht. |
| Defekte STEP-Datei | Import wird abgelehnt. Die Datei bleibt unverändert. |
| Navigation in der 3D-Ansicht | Ein kurzer Klick mit minimaler Bewegung wählt genau einmal. Ziehen dreht ohne Auswahl, Umschalt-Ziehen verschiebt, kurze Scrollimpulse zoomen zum Zeiger und F setzt die Ansicht zurück. |
| Kompatible 3D-Ansicht | Beim Hervorheben mit fester Kamera bleiben dieselben Canvas-Flächen aktiv. Das Testprogramm prüft Item-IDs und die Farbe der gewählten Fläche. |
| Gelenkmarkierung und Bemaßung | Eine sichtbare gekennzeichnete Zylinderfläche wählt das zugehörige Gelenk. Zwei Vorkommen derselben CAD-Definition bleiben unterscheidbar. Höhen und vorzeichenbehaftete Versätze stimmen mit den Bezugspunkten überein. Manuelle Achsen verwenden einen Punkt. |
| Gesetzte Rechenwege | Der Bericht enthält die erwarteten CAD-Werte. Das Rechenfenster bettet daraus gerenderte Formelbilder ein. Der SCARA-Test prüft auch Wurzel, Norm und die verfügbaren Zylindervergleiche. |
| Kinematik live | Das Produkt der Gelenktransformationen reproduziert die Position aus der 3D-Vorschau. Die linearen Jacobi-Spalten stimmen mit der zentralen Differenz überein. Starre Glieder und Seitenzweige fügen keine Spalten hinzu. |
| Einrichtung zurücksetzen | Nein und ein Löschfehler behalten die Einrichtung. Ja leert bestätigte Gelenke, den aktiven Entwurf und das Profil der geöffneten STEP-Datei. Vorschau und Maße sind leer. STEP-Prüfsumme und fremdes Profil stimmen. Erneutes Öffnen startet ohne Kette und das erste neue Gelenk erhält Nummer 1. |
| Große Projekt-STEPs, optional | Originalprüfsummen und XDE-Vorkommenszahlen stimmen. Die bekannte unvernetzte Fläche wird separat gemeldet und ein unvollständiges Exportpaket blockiert. Ein erfolgreich ausgeführter Negativtest bedeutet hier keinen bestandenen Export. |

Der normale Lauf verwendet Python mit Tk, OCP, Matplotlib und grafischer Sitzung. Auf dem
Projekt-PC kann die vorhandene Linux-Bibliothek verwendet werden.

```bash
local/robot-import-env/bin/python tools/variant_b/run_checks.py --label linux
```

Für den Test des Python-Quellcodes unter Windows kann man
`python tools/variant_b/run_checks.py --label windows-native` ausführen.
Für die Abnahme zählt der separate Test mit der fertigen EXE.

Jeder Lauf legt einen eigenen Ordner unter `local/variant-b/test-runs/` an.
`summary.json` enthält Plattform, Quellprüfsummen, Befehl, Laufzeit und Exitcode.
`workflow.log` enthält die Ergebnisse der einzelnen Tests.

## Sechs STEP-Dateien aus dem Kurs

`check_course_steps.py` führt die Kursmodelle durch den Verständnis-Modus.
Er prüft CAD-Maße und Maßfokus, Körperauswahl, Achsen, Vorschau, Rechenfenster,
Jacobi-Matrix, ZIP-Export, Wiederöffnen und Zurücksetzen. Bei Modell 06
prüft er beide Lagerstellen im Entwurf und bricht ihn wie im Arbeitsblatt ab.

```bash
local/robot-import-env/bin/python tools/variant_b/check_course_steps.py \
  local/variant-b/test-runs/kursmodelle --benchmark
```

`--canvas` verwendet die kompatible Ansicht. `--benchmark` protokolliert
pro Datei je 24 Ansichtswechsel, Bauteilauswahlen im Baum und
Vorschauaktualisierungen. Gemessen wird bis zum Abschluss der Zeichenroutine
und der Tk-Leerlaufaufgaben. Die Ausgabe enthält Median, p95 und Maximum.
Importmessungen enthalten Dateiverarbeitung, Statusabfrage und erste
Darstellung. Der erste Import umfasst zusätzlich die erstmalige
Initialisierung der CAD-Bibliothek.

## STEP-Stresstest mit Sammelbericht

Der Lauf erzeugt 100 STEP-Modelle und zehn absichtlich beschädigte Dateien.
Er schreibt pro Datei Sollverhalten, bestandene Prüfungen, Fehlermeldungen
und offene Prüfungen in einen gemeinsamen
`Stresstestbericht.md`. Nur der Bericht und die STEP-Dateien bleiben im
Ausgabeordner. Die ROS-Prüfung übernimmt relevante Fehlerausgaben in den Bericht.

Mit aktivem Desktop und gebautem ROS-Workspace lassen sich vier repräsentative
Modelle bis zu RViz und einer ausgeführten MoveIt-Bewegung prüfen. Die ROS-Domain
für den Lauf muss frei sein.

```bash
source /opt/ros/lyrical/setup.bash
source ros2_ws/install/setup.bash
mkdir -p local/variant-b
run_dir=$(mktemp -d local/variant-b/stresstest.XXXXXX)
local/robot-import-env/bin/python tools/variant_b/stress_steps.py "$run_dir" --ros-domain 183
```

Ohne `--ros-domain` bleiben die vier Simulationsprüfungen im Bericht offen.
Ein erwarteter Importfehler bei einer absichtlich abgeschnittenen Datei zählt
als bestandener Negativtest.

Für die Grafikprüfung des Importers denselben Bestand in einer grafischen
Linux-Sitzung öffnen. Das Prüfskript erfasst die Startansicht in OpenGL und
Canvas, Auswahl, Drehung, Bewegungsvorschau und sichtbare Fehlerdialoge.
Es legt die vorläufigen Bildnachweise in einem separaten Prüfverzeichnis ab.

```bash
local/robot-import-env/bin/python tools/variant_b/check_stress_graphics.py \
  "$run_dir/modelle" "$(mktemp -d)"
```

## Windows-Abnahme der verteilten EXE

| ID | Durchführung und erwartetes Ergebnis |
| --- | --- |
| W01 | ZIP in einen Ordner mit Leerzeichen und Umlaut entpacken. `RoboterImport.exe` aus dem Explorer starten. Das Fenster erscheint bei einem normalen Benutzerkonto ohne zusätzliche Laufzeitinstallation. |
| W02 | `01-Drehachse.stp` aus dem Kursordner öffnen. Sockel und bewegter Körper sind sichtbar. Die Zuordnung ist ohne Terminal oder XML möglich. |
| W03 | Grundplatte als Sockel setzen. Beide Zylinder als einen Körper auswählen und am linken Zylinder eine Drehachse festlegen. Bei Vorschau um diese Achse schwenkt der rechte Zylinder. Die Grundplatte bleibt fest. |
| W04 | Einen Vorgang abbrechen, anschließend Grenzen −45° und +45° bei 15°/s bestätigen. App schließen und die gleiche STEP erneut öffnen. Die bestätigte Kette ist wieder da. |
| W05 | ZIP in den eigenen Dokumentordner exportieren, öffnen und die STEP-Datei, `model.json`, URDF, SRDF und Meshes prüfen. Eine defekte STEP-Datei ergibt eine verständliche Meldung und keinen neuen Export. |
| W06 | Eine repräsentative STEP-Baugruppe aus dem Kurs öffnen. Importdauer, Zuordnung und Export berichten. Referenzmodell und unterstützte Exportvariante für die Lehrveranstaltung festhalten. |
| W07 | Mit dem Touchpad des Windows-Notebooks Bauteil antippen, Modell drehen, mit zwei Fingern zoomen und mit Umschalt-Ziehen verschieben. Beim Ziehen ändert sich keine Auswahl. F passt die Ansicht wieder ein. Mit Beispielbaugruppe und größerem Kursmodell prüfen. |
| W08 | Zwei Gelenke bestätigen. Per Schild zwischen ihnen wechseln und eine sichtbare hervorgehobene Zylinderfläche anklicken. Auswahl, Regler und offenes Rechenfenster wechseln mit. **Alle CAD-Maße** ergänzt kleine Versätze. Beim Klick auf eine Maßlinie zoomt die Ansicht auf das gewählte Maß. Esc stellt die vorige Ansicht wieder her. |
| W09 | **Geometrie & Rechnung** auf einem Windows-Rechner ohne TeX öffnen. Beim SCARA für Gelenk 2 die gesetzte Wurzel für den XY-Versatz und weiter unten die Norm für den Achsabstand prüfen. Fenster schmaler ziehen und auf abgeschnittene Formeln prüfen. |
| W10 | **Kinematik live** öffnen. Beim SCARA Gelenk 3 als Endkörper wählen, Gelenk 2 in der Grafik auswählen und den Vorschau-Regler bewegen. Transformationswerte und Jacobi-Spalten ändern sich am selben Platz. Die Auswahl von Gelenk 1 als Endkörper verkleinert die Jacobi-Matrix auf eine Spalte. |

Pro Abnahme festhalten:

- Datum, Testperson, Windows-Version, Auflösung und Skalierung.
- Dateiname und SHA-256 der EXE. Den Hash liefert beispielsweise
  `Get-FileHash .\RoboterImport.exe -Algorithm SHA256` in PowerShell.
  Die Studierenden benötigen diesen Befehl zum Benutzen der App nicht.
- Je Fall Ergebnis **bestanden**, **fehlgeschlagen** oder **offen**,
  Istverhalten, Zeit und Pfad zu Screenshot oder Export.
- Bei Fehlern genaue Klickfolge, Dateiname, Fehlermeldung und betroffene
  EXE-Version.

Wine-Ergebnisse sind als **Wine** gekennzeichnet. Die Ausführung im Lehrbetrieb
wird durch den Test W01–W10 auf nativem Windows abgenommen. Für das spätere
Ziehen am Werkzeugpunkt kommt ein eigener Windows-Abnahmelauf hinzu. Er prüft
erreichbare und unerreichbare Ziele, Achsgrenzen, Kollisionsfälle sowie den
kompletten Ablauf bis zur Simulation. Dafür muss die bereitgestellte Anwendung
für die Studierenden weiterhin ohne eigene Linux-Installation nutzbar sein.

Renderzeiten für eine feste Folge von 24 Drehstellungen lassen sich separat
erfassen. Der Test läuft mit sichtbarer Tk-Ansicht und misst die Zeichenzeit pro
Bild. STEP-Importzeit und Neuaufbau der Detailansicht stehen separat im Ergebnis.

```bash
local/robot-import-env/bin/python tools/variant_b/benchmark_view.py \
  docs/lehre/Staeubli_Scara.stp
```

## Lokaler SCARA-Test

`check_scara.py` prüft die bekannte, lokal vorliegende STEP-Datei
`Staeubli_Scara.stp`, ihre Prüfsumme und alle neun Vorkommen. Er richtet über
die GUI-Logik zwei Drehgelenke und ein Schubgelenk als Testkinematik ein,
prüft drei geometrische Achslinien, einen unabhängig berechneten Punkt, die
Wiederherstellung und den vollständigen ZIP-Export. Nach dem Wiederöffnen
prüft er die Gelenkschilder und die Maße von Gelenk 2. Weg und Grenzen sind
Testwerte. Die Abnahme der Herstellerkinematik gehört zu einem eigenen Test.

```bash
local/robot-import-env/bin/python tools/variant_b/check_scara.py \
  docs/lehre/Staeubli_Scara.stp local/variant-b/scara/scara-test.zip
```

`check_gl.py` prüft zusätzlich die native Ansicht bei gleichem STEP-Hash.
Der Test wählt eine Fläche, zeigt die Maßlinien, bewegt ein Gelenk und
wechselt zwischen OpenGL und kompatibler Ansicht.

```bash
local/robot-import-env/bin/python tools/variant_b/check_gl.py \
  docs/lehre/Staeubli_Scara.stp local/variant-b/scara/opengl-test
```
