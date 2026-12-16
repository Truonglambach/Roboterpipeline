# Roboterpipeline

No-Code-Workflow für die Hochschullehre. Aus einer STEP-Baugruppe entsteht ein
Roboter für die virtuelle Simulation mit ROS 2, MoveIt 2 und RViz. Die
Studierenden ordnen Bauteile zu, legen Gelenke fest und leiten im
Verständnis-Modus Achsdaten aus den CAD-Maßlinien ab.

## Einstieg

1. **STEP öffnen**. Zum Einstieg steht der [Stäubli-SCARA](docs/lehre/Staeubli_Scara.stp)
   bereit. Sechs weitere [Kursmodelle](docs/lehre/modelle) decken Dreh- und
   Schubgelenke, Verzweigungen und mehrdeutige Lagerachsen ab.
2. **Sockel festlegen** und **Gelenk hinzufügen** führen durch die Bauteilauswahl.
   Bestätige mit **Fertig**. Beim Gelenk öffnet sich ein eigenes Fenster für
   Achsdaten, Grenzen und Geschwindigkeit. Das [Arbeitsblatt](docs/lehre/Arbeitsblatt-SCARA.pdf)
   führt durch die ersten beiden Gelenke. Das [TS20-Lehrmodell mit vier Achsen](docs/lehre/SCARA-Einstieg.md#lehrmodell-mit-vier-achsen)
   enthält Achsdaten und Startbefehl für die Simulation.
3. **Modell nach ROS 2 exportieren**. Der Importer speichert ein ZIP mit
   Original-STEP, Modellbeschreibung und Netzen und startet die Simulation.
   Nach der Registrierung öffnet etwa `ros2 scara.step` das Modell erneut.
4. Eine Zielstellung planen und virtuell ausführen. Der Versuchsrekorder erfasst
   Soll- und Ist-Achsdaten und unterstützt JSON, CSV, MCAP und RViz-Wiedergabe.

## Installation unter Ubuntu

Vorausgesetzt sind Ubuntu 26.04 LTS (x86-64), ROS 2 Lyrical, colcon und
initialisiertes rosdep. Aus dem Checkout ausführen.

```bash
sudo apt install python3-venv python3-tk
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths ros2_ws/src --ignore-src -r -y
./scripts/build_ros2.sh
python3 -m venv local/robot-import-env
local/robot-import-env/bin/python -m pip install -r tools/variant_b/requirements-linux.txt
./scripts/start_robot_import.sh
```

Für registrierte Befehle in einem neuen Terminal
`source ros2_ws/install/setup.bash` ausführen. Die App verwendet ROS 2 mit
simulierten Achsrückmeldungen. Eine reale Robotersteuerung ist von diesem
Simulationsworkflow nicht abgedeckt.

Unter Windows lässt sich der Importer als EXE bauen. Die ROS-Simulation
benötigt ein eingerichtetes Linux-Backend, etwa WSL2 mit WSLg. Anleitung und
Build-Skript stehen in [tools/variant_b](tools/variant_b/README.md).

## Projektstruktur und Tests

- `tools/variant_b` enthält den STEP-Importer, Klickassistenten, 3D-Viewer und Export.
- `ros2_ws/src/robot_import_bringup` enthält das eigenständige ROS-Paket mit
  Modellregistrierung, Simulation, Bedienoberfläche und Versuchsrekorder.
- `docs/lehre` enthält die Kursunterlagen und STEP-Modelle.

Der [Testplan](tools/variant_b/TESTS.md) beschreibt die Prüfungen des Importers.
Die ROS-Prüfskripte liegen unter [robot_import_bringup/test](ros2_ws/src/robot_import_bringup/test).
Die Pipeline wurde aus dem Projekt BG_001_001_001 übernommen. Die gemeinsam
genutzten Komponenten des Versuchsrekorders und der Bedienoberfläche liegen
in diesem Repo, damit die Pipeline ohne dessen ROS-Workspace läuft.
