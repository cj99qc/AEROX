"""Read-only inventory against the AEROX RTX migration profile, without importing Kit."""

import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys


def probe(*command: str) -> str:
    try:
        return subprocess.run(command, check=True, text=True, capture_output=True,
                              timeout=10).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def gpu_matches(line: str) -> bool:
    """Project screening heuristic only. Verify the GPU with NVIDIA's checker too."""
    try:
        name, memory, driver = (item.strip() for item in line.split(","))
        version = tuple(map(int, driver.split(".")))
        return "RTX" in name and int(memory) >= 16000 and version >= (580, 65, 6)
    except ValueError:
        return False


def inventory(isaac: Path) -> dict:
    os_info = platform.freedesktop_os_release()
    version_file = isaac / "VERSION"
    version = version_file.read_text().strip() if version_file.is_file() else ""
    gpus = probe("nvidia-smi", "--query-gpu=name,memory.total,driver_version",
                 "--format=csv,noheader,nounits").splitlines()
    memory = os.sysconf("SC_PHYS_PAGES") * os.sysconf("SC_PAGE_SIZE")
    free = shutil.disk_usage(isaac if isaac.is_dir() else Path.cwd()).free
    checks = {
        "ubuntu_24_04_x86_64": (os_info.get("ID"), os_info.get("VERSION_ID"),
                                platform.machine()) == ("ubuntu", "24.04", "x86_64"),
        "system_python_3_12": sys.version_info[:2] == (3, 12),
        "jazzy_setup": Path("/opt/ros/jazzy/setup.bash").is_file(),
        "isaac_5_1_0": version.split("+")[0].split("-")[0] == "5.1.0",
        "isaac_launcher": os.access(isaac / "isaac-sim.sh", os.X_OK),
        "isaac_python": os.access(isaac / "python.sh", os.X_OK),
        "internal_jazzy": (isaac / "exts/isaacsim.ros2.bridge/jazzy/lib").is_dir(),
        "ram_32_GB": memory >= 32_000_000_000,
        "free_50_GB": free >= 50_000_000_000,
        "rtx_memory_driver": any(map(gpu_matches, gpus)),
    }
    pins = {}
    for key, directory, target in (
        ("pegasus", os.environ.get("PEGASUS_ROOT"), "v5.1.0"),
        ("isaac_lab", os.environ.get("ISAACLAB_ROOT"), "v2.3.2"),
    ):
        if directory:
            commit = probe("git", "-C", directory, "rev-parse", "HEAD")
            expected = probe("git", "-C", directory, "rev-parse", "--verify", f"refs/tags/{target}^{{commit}}")
            pins[key] = {"expected": target, "head": commit}
            checks[key] = bool(commit and commit == expected)
    return {"checks": checks, "os": os_info.get("PRETTY_NAME"), "python": platform.python_version(),
            "ram_bytes": memory, "free_bytes": free, "gpu_name_MiB_driver": gpus,
            "isaac_version": version, "optional_repositories": pins,
            "failed": [name for name, passed in checks.items() if not passed]}


if __name__ == "__main__":
    result = inventory(Path(os.environ.get("ISAACSIM_PATH", "~/isaacsim")).expanduser())
    print(json.dumps(result, indent=2))
    sys.exit(int(bool(result["failed"])))
