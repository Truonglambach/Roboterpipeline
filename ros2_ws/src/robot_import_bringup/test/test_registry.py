"""Portable model identity, collision policy, and registration regression tests."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from zipfile import ZipFile, ZipInfo

from robot_import_bringup import registry


def repack(bundle, target, transform, year=2020):
    with ZipFile(bundle) as original, ZipFile(target, "w") as archive:
        files = {name: original.read(name) for name in original.namelist()}
        transform(files)
        for name, payload in files.items():
            archive.writestr(ZipInfo(name, (year, 1, 1, 0, 0, 0)), payload)


class TestRegistry(unittest.TestCase):
    def setUp(self):
        from os import environ
        self.bundle = Path(environ.get("ROBOT_IMPORT_TEST_BUNDLE", ""))
        if not self.bundle.is_file():
            self.skipTest("Set ROBOT_IMPORT_TEST_BUNDLE to an exported teaching model ZIP.")
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def test_revision_and_names(self):
        a = registry.install(self.bundle, self.root)
        renamed = self.root / "Änderung der Dateiverpackung.zip"
        repack(self.bundle, renamed, lambda _: None, year=2019)
        self.assertEqual(registry.install(renamed, self.root), a)
        changed = self.root / "changed.zip"

        def edit(files):
            manifest = json.loads(files["model.json"])
            manifest["reference"] += " (re-confirmed)"
            files["model.json"] = json.dumps(manifest).encode()

        repack(self.bundle, changed, edit)
        b = registry.install(changed, self.root)
        self.assertNotEqual(a, b)
        name = registry.available_name(self.root, "Stäubli SCARA.stp", a)
        self.assertEqual(name, "staubli_scara")
        registry.activate(self.root, name, a)
        self.assertEqual(registry.available_name(self.root, name, b), name + "_2")
        self.assertEqual(registry.available_name(self.root, name, b, update=True), name)
        registry.activate(self.root, name, b)
        self.assertEqual(registry.resolve(self.root, name), b)
        self.assertEqual((self.root / "commands" / f"robot_import_{name}-1.0.dist-info" /
                          "entry_points.txt").read_text().splitlines()[0], "[ros2cli.command]")

    def test_untrusted_entries_and_xml(self):
        bad = self.root / "bad.zip"

        def mesh_outside(files):
            files["../outside"] = b"unexpected"

        def external_entity(files):
            files["robot.urdf"] = b'<!DOCTYPE robot SYSTEM "external">' + files["robot.urdf"]

        def extra_exception(files):
            srdf = files["robot.srdf"].decode()
            files["robot.srdf"] = srdf.replace(
                "</robot>", '<disable_collisions link1="base" link2="body_8" reason="User"/></robot>').encode()

        for edit in (mesh_outside, external_entity, extra_exception):
            repack(self.bundle, bad, edit)
            with self.subTest(edit=edit.__name__), self.assertRaises(ValueError):
                registry.install(bad, self.root)
        self.assertFalse((self.root / "commands").exists())

    def test_reserved_command_name(self):
        from importlib.metadata import EntryPoint
        a = registry.install(self.bundle, self.root)
        existing = EntryPoint(name="scara.step", value="foreign:Extension", group="ros2cli.command")
        with patch.object(registry, "entry_points", return_value=(existing,)):
            self.assertEqual(registry.available_name(self.root, "scara", a), "scara_2")
