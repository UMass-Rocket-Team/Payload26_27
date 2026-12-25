"""Reviewed stack upgrades must preserve unrelated source and runtime logs."""
import hashlib
from pathlib import Path
import subprocess

import pytest

ROVER = Path(__file__).resolve().parents[2]
SOURCE = ROVER/"src/external/point_lio"
HELPER = ROVER/"scripts/localization/apply_point_lio_patches.sh"
PATCHES = sorted((ROVER/"patches/point_lio").glob("*.patch"))


def command(*args, check=True):
    return subprocess.run(args, check=check, capture_output=True, text=True, timeout=30)


@pytest.fixture(scope="module")
def disposable_clone(tmp_path_factory):
    target = tmp_path_factory.mktemp("reviewed_patch_stack")/"point_lio"
    command("git", "clone", "--quiet", "--shared", str(SOURCE), str(target))
    return target


@pytest.fixture
def checkout(disposable_clone):
    # Reset only this test-created clone, never the imported vendor checkout.
    assert disposable_clone.resolve() != SOURCE.resolve()
    command("git", "-C", str(disposable_clone), "reset", "--hard",
            "a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7")
    for relative in ("include/rover_odometry_output.hpp", "include/rover_wheel_measurement.hpp",
                     "include/rover_wheel_runtime.hpp", "include/rover_scan_motion.hpp",
                     "include/rover_input_admission.hpp",
                     "src/rover_wheel_runtime.cpp"):
        (disposable_clone/relative).unlink(missing_ok=True)
    return disposable_clone


@pytest.mark.parametrize("prefix", range(len(PATCHES)+1))
def test_clean_and_exact_reviewed_prefix_upgrade_and_repeat(checkout, prefix):
    for patch in PATCHES[:prefix]: command("git", "-C", str(checkout), "apply", str(patch))
    first = command("bash", str(HELPER), str(checkout))
    assert f"{len(PATCHES)} reviewed patches" in first.stdout
    header = checkout/"include/rover_odometry_output.hpp"
    assert header.is_file()
    digest = hashlib.sha256(header.read_bytes()).hexdigest()
    log = checkout/"Log/mat_out.txt"; log.write_text("preserve generated logs\n")
    command("bash", str(HELPER), str(checkout))
    assert log.read_text() == "preserve generated logs\n"
    assert hashlib.sha256(header.read_bytes()).hexdigest() == digest


@pytest.mark.parametrize("case", ["source", "staged", "output_header", "wheel_header", "admission_header", "partial_hunk", "wrong_revision"])
def test_refuses_unreviewed_changes_and_preserves_them(checkout, case):
    if case != "partial_hunk": command("bash", str(HELPER), str(checkout))
    relative = {"output_header": "include/rover_odometry_output.hpp", "wheel_header": "include/rover_wheel_measurement.hpp",
                "admission_header": "include/rover_input_admission.hpp"}
    target = checkout/relative.get(case, "src/preprocess.cpp")
    if case == "wrong_revision":
        # Disposable clone only; the user's imported vendor checkout is never reset.
        command("git", "-C", str(checkout), "checkout", "--detach", "HEAD^", "--force")
    else:
        target.write_text(target.read_text()+"\n// unrelated edit must survive\n")
        if case == "staged": command("git", "-C", str(checkout), "add", "src/preprocess.cpp")
    digest = hashlib.sha256(target.read_bytes()).hexdigest()
    result = command("bash", str(HELPER), str(checkout), check=False)
    assert result.returncode != 0, result.stdout
    assert hashlib.sha256(target.read_bytes()).hexdigest() == digest
