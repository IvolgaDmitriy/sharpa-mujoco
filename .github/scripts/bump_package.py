"""Update the ROS package version without reformatting package.xml."""

import re
import sys
from pathlib import Path
from xml.etree import ElementTree

PACKAGE = Path("src/sharpa_mujoco/package.xml")


def bump_package(path: Path, bump: str) -> str:
    text = path.read_text()
    versions = ElementTree.fromstring(text).findall("version")
    if len(versions) != 1 or not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", versions[0].text or ""):
        raise ValueError("Expected one X.Y.Z version in package.xml")
    current = versions[0].text
    major, minor, patch = map(int, current.split("."))
    version = {
        "major": f"{major + 1}.0.0",
        "minor": f"{major}.{minor + 1}.0",
        "patch": f"{major}.{minor}.{patch + 1}",
    }[bump]
    tag = f"<version>{current}</version>"
    if text.count(tag) != 1:
        raise ValueError("Cannot uniquely locate the package version")
    path.write_text(text.replace(tag, f"<version>{version}</version>"))
    return version


if __name__ == "__main__":
    print(bump_package(PACKAGE, sys.argv[1]))
