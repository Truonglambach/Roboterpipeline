"""Export the four-axis teaching solution for the bundled Stäubli TS20 STEP."""

import argparse
from math import radians
from pathlib import Path

from cad import read_step
from model import Joint, export_bundle


ROOT = Path(__file__).resolve().parents[2]
SCARA_SHA256 = "1335f5f66b5ab18cbb708ec99f55ea98fe52386414f979a4c15ce090e97154c8"


def export_solution(output):
    cad = read_step(ROOT / "docs/lehre/Staeubli_Scara.stp")
    if cad.sha256 != SCARA_SHA256:
        raise ValueError("Die CAD-Zuordnung gilt nur für die mitgelieferte STEP-Datei.")

    bodies = {
        "base": "Sockel",
        "body_1": "Erster Arm",
        "body_2": "Zweiter Arm",
        "body_3": "Virtuelles Hubglied",
        "body_4": "Werkzeugflansch und Anbauteile",
    }
    owners = {
        "1.1.1": "base",
        "1.1.2": "body_1",
        "1.1.3": "body_2",
        "1.1.5": "base",
    }
    owners.update({f"1.1.4.{index}": "body_4" for index in range(1, 6)})

    axis = (0, 0, 1)
    wrist = (220, 0.01171523, 275)
    turn = (-radians(90), radians(90), radians(5))
    joints = {
        "body_1": Joint("base", "body_1", "revolute", (0, 0, 325), axis, *turn),
        "body_2": Joint("body_1", "body_2", "revolute", (110, 0.012, 345), axis, *turn),
        "body_3": Joint("body_2", "body_3", "prismatic", wrist, axis, -25, 25, 5),
        "body_4": Joint("body_3", "body_4", "revolute", wrist, axis, *turn),
    }
    bearings = [("base", "body_1"), ("body_1", "body_2"), ("body_2", "body_4")]
    export_bundle(output, cad, bodies, owners, joints, bearings, virtual_bodies={"body_3"})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    export_solution(parser.parse_args().output)
