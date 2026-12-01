# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Amer Ghazal

"""Check for the library's obj2gltf converter script (no ROS needed).

Run: python3 -m pytest tools/test_ego_provisioning.py -q -p no:anyio
"""

import pathlib
import subprocess
import sys

import pytest

REPO = pathlib.Path(__file__).resolve().parent.parent
OBJ2GLTF = REPO / "overlume/scripts/obj2gltf.py"


def test_obj2gltf_without_arguments_prints_usage():
    pytest.importorskip("trimesh")  # the script imports trimesh before it checks argv
    r = subprocess.run([sys.executable, str(OBJ2GLTF)], capture_output=True, text=True)
    assert r.returncode != 0
    assert "obj2gltf" in r.stdout + r.stderr
