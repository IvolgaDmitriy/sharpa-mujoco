import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree

from bump_package import PACKAGE, bump_package


class PackageVersionTest(unittest.TestCase):
    def test_version_changes(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "package.xml"
            current = ElementTree.parse(PACKAGE).findtext("version")
            for bump, expected in [("patch", "1.2.10"), ("minor", "1.3.0"), ("major", "2.0.0")]:
                with self.subTest(bump=bump):
                    text = PACKAGE.read_text().replace(f"<version>{current}</version>", "<version>1.2.9</version>")
                    path.write_text(text)
                    self.assertEqual(bump_package(path, bump), expected)
                    self.assertEqual(path.read_text(), text.replace("1.2.9", expected))

    def test_invalid_versions_are_not_written(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "package.xml"
            for tags in ("", "<version>1.2</version>", "<version>1.2.3</version>" * 2):
                with self.subTest(tags=tags):
                    text = f"<package>{tags}</package>"
                    path.write_text(text)
                    with self.assertRaises(ValueError):
                        bump_package(path, "patch")
                    self.assertEqual(path.read_text(), text)
