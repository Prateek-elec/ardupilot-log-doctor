"""MATLAB export: a .mat file MATLAB can load, with every message, the parameters and the report."""

import numpy as np
import pytest

from log_doctor.cli import EXIT_OK, main
from synthlog import flight_log

scipy_io = pytest.importorskip("scipy.io")


def test_mat_export_has_log_params_and_report(tmp_path):
    log = flight_log(str(tmp_path / "flight.BIN"), duration=60.0)
    assert main([log, "--mat", "--no-files", "--out", str(tmp_path)]) == EXIT_OK
    m = scipy_io.loadmat(str(tmp_path / "flight.mat"), simplify_cells=True)
    att = m["log"]["ATT"]
    assert {"TimeUS", "Roll", "DesRoll", "t"} <= set(att)
    assert len(att["t"]) == len(att["Roll"]) > 100
    assert np.all(np.diff(att["t"]) >= 0) and att["t"][0] >= 0
    assert m["log"]["GPS"]["Lat"][0] == pytest.approx(-35.363262, abs=1e-6)       # L format scaled to degrees
    assert m["params"]["ARMING_CHECK"] == 1
    rep = m["report"]
    assert rep["status"] == "PASS" and rep["fail"] == 0
    names = list(rep["checks"]["name"])
    assert "Board 5 V rail (min / max)" in names and len(names) == len(rep["checks"]["status"])
    assert list(m["messages"]["text"])[0].startswith("ArduCopter")


def test_matlab_names_are_valid():
    from log_doctor.matexport import _name
    used = set()
    assert _name("1bad-name", used) == "x1bad_name"
    assert _name("x" * 80, used) == "x" * 63
    assert _name("x" * 80, used).endswith("_2")
