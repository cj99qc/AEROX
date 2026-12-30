"""Create or check a repeatable AEROX source ZIP without transferring local builds."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
from zipfile import BadZipFile, ZIP_DEFLATED, ZipFile, ZipInfo

ROOT = Path(__file__).resolve().parents[1]
TREES = ("aerox_core", "simulation", "scripts", "config", "docs", "tests", "tools/gazebo",
         "ros2_ws/src/aerox_ros2")
FILES = ("AGENTS.md", "AEROX.md", "PROJECT_STATE.md", "NEXT_STEPS.md", "README.md",
         "REQUIREMENTS.md", "status.md", "pyproject.toml", ".gitignore",
         "AEROX – Autonomous Drone Delivery Fleet.pdf", "cpu-mission-preview.html")
SUFFIXES = {".py", ".sh", ".md", ".txt", ".yaml", ".xml", ".cfg", ".toml", ".html", ".js"}
MANIFEST = "source-manifest.json"
REQUIRED = {"pyproject.toml", "aerox_core/__init__.py", "config/aerox.yaml",
            "aerox_core/operator_dashboard.html", "aerox_core/operator_dashboard.js",
            "ros2_ws/src/aerox_ros2/resource/aerox_ros2", "simulation/isaac/adapter.py",
            "scripts/migration.py", "scripts/jazzy.sh", "scripts/isaac.sh",
            "tools/gazebo/run_common_frame_crossing.py", "tools/gazebo/run_common_frame_crossing.sh"}


def permitted(name: str) -> bool:
    if name in FILES or name == "ros2_ws/src/aerox_ros2/resource/aerox_ros2":
        return True
    return (any(name.startswith(tree + "/") for tree in TREES)
            and "\\" not in name and Path(name).suffix in SUFFIXES
            and all(part and not part.startswith(".") and part not in
                    {"__pycache__", "build", "install", "log", "node_modules"}
                    and not part.endswith(".egg-info") for part in name.split("/")))


def bundle(destination: Path, root: Path = ROOT) -> None:
    """Include untracked source files too. Do not follow symlinks or overwrite archives."""
    paths = [root / filename for filename in FILES]
    for tree in TREES:
        directory = root / tree
        if any(p.is_symlink() for p in (directory, *directory.parents) if p.is_relative_to(root)):
            raise ValueError(f"source directory must not be a symlink: {tree}")
        paths.extend(directory.rglob("*"))
    files = {p.relative_to(root).as_posix(): p for p in paths
             if not p.is_symlink() and p.is_file() and permitted(p.relative_to(root).as_posix())}
    if missing := REQUIRED - files.keys():
        raise ValueError(f"missing migration inputs: {sorted(missing)}")
    digests = {}
    with ZipFile(destination, "x") as archive:
        for name, path in sorted(files.items()):
            data = path.read_bytes()
            digests[name] = sha256(data).hexdigest()
            entry = ZipInfo(name)
            entry.external_attr = (0o100755 if path.stat().st_mode & 0o111 else 0o100644) << 16
            archive.writestr(entry, data, compress_type=ZIP_DEFLATED)
        archive.writestr(ZipInfo(MANIFEST), json.dumps(digests, indent=2, sort_keys=True))


def verify(path: Path) -> int:
    with ZipFile(path) as archive:
        names = archive.namelist()
        if MANIFEST not in names or len(names) != len(set(names)):
            raise ValueError("missing manifest or duplicate ZIP entry")
        digests = json.loads(archive.read(MANIFEST))
        if (not isinstance(digests, dict) or set(names) != set(digests) | {MANIFEST}
                or not REQUIRED.issubset(digests)):
            raise ValueError("archive contents differ from required manifest")
        for name, expected in digests.items():
            if not permitted(name) or sha256(archive.read(name)).hexdigest() != expected:
                raise ValueError(f"unexpected path or digest mismatch: {name}")
    return len(digests)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("bundle", "verify"))
    parser.add_argument("archive", type=Path)
    args = parser.parse_args()
    try:
        if args.action == "bundle":
            bundle(args.archive)
        count = verify(args.archive)
    except (OSError, ValueError, BadZipFile) as exc:
        parser.error(str(exc))
    print(f"Verified {count} source files. ZIP SHA-256 {sha256(args.archive.read_bytes()).hexdigest()}")


if __name__ == "__main__":
    main()
