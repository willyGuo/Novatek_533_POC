"""Check application vs SDK source ownership and persistent setting identities."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[2]


class ModuleLayout(unittest.TestCase):
    def test_application_sources(self):
        makefile = (ROOT / "Makefile").read_text(encoding="utf-8")
        sources = re.findall(r"^\s+(\S+\.c)(?: +\\)?\s*$", makefile, re.M)
        self.assertEqual(len(sources), len(set(sources)), "duplicate Makefile source")
        files = {p.name for p in ROOT.glob("*.c")}
        for folder in ("Config", "Control", "Correction", "Device", "Driver",
                       "Enhancement", "ISP", "Pipeline"):
            files.update(p.relative_to(ROOT).as_posix() for p in (ROOT / folder).rglob("*.c"))
        # The NT35510 pair builds into the Linux panel module, not the HDAL app.
        files -= {"Driver/Display/panel.c", "Driver/Display/dispdev_ifdsi.c"}
        files = {p for p in files if not p.startswith("Driver/Sensor/")}
        self.assertSetEqual(files, set(sources))
        for name in sources:
            source = (ROOT / name).read_text(encoding="utf-8")
            self.assertNotRegex(source, r'(?m)^\s*#\s*include\s*["<][^">]*\.c[">]', name)

    def test_private_headers(self):
        for path in (ROOT / "Control").rglob("*"):
            if path.suffix in {".c", ".h"}:
                text = path.read_text(encoding="utf-8")
                self.assertNotRegex(text, r'#include .*\b(liveview_internal|config_internal)\.h', path)
        for path in (ROOT / "Pipeline").rglob("*"):
            if path.suffix in {".c", ".h"} and path.parent.name != "Export":
                self.assertNotIn("export_state.h", path.read_text(encoding="utf-8"), path)

    def test_cfg_identifiers(self):
        config = ROOT / "Config"
        schema = (config / "config_settings.def").read_text(encoding="utf-8")
        entries = re.findall(r"^CFG_SETTING\((\d+),\s*(\w+),\s*(\w+),\s*(\w+),", schema, re.M)
        self.assertTrue(entries)
        self.assertEqual(sorted(int(row[0]) for row in entries), list(range(len(entries))))
        self.assertEqual(len({row[1:3] for row in entries}), len(entries))
        keys = {row[3] for row in entries}
        self.assertEqual(len(keys), len(entries))
        profile = (config / "Profiles/tiffany_thermal_default.cfg").read_text(encoding="utf-8")
        defaults = re.findall(r"^\s*(\w+)\s*=", profile, re.M)
        self.assertEqual(len(defaults), len(set(defaults)))
        self.assertFalse(keys - set(defaults), f"Missing profile keys: {keys - set(defaults)}")


if __name__ == "__main__":
    unittest.main()
