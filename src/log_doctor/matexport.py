"""Export a log and its health report to a MATLAB .mat file.

In MATLAB:  L = load("flight_doctor.mat");
  L.log.ATT.t, L.log.ATT.Roll      every message type and every field, time in seconds from log start
  L.params.INS_HNTCH_FREQ           parameters (last value in the log)
  L.report.verdict, L.report.checks the Log Doctor report; struct2table(L.report.checks) gives a table
  L.modes, L.messages, L.spectrum   flight modes, text messages, gyro spectrum (when there is one)

Needs scipy:  pip install "ardupilot-log-doctor[matlab]"
"""

import os
import re

import numpy as np

from . import __version__, fastread

MATLAB_NAME_MAX = 63


class MatlabExportError(Exception):
    pass


def _name(s, used):
    """A valid, unique MATLAB field name."""
    n = re.sub(r"\W", "_", str(s))
    if not n or not n[0].isalpha():
        n = "x" + n
    n = n[:MATLAB_NAME_MAX]
    base, k = n, 1
    while n in used:
        k += 1
        n = f"{base[:MATLAB_NAME_MAX - len(str(k)) - 1]}_{k}"
    used.add(n)
    return n


def _cellstr(values):
    """List of str -> MATLAB cell array column."""
    out = np.empty((len(values), 1), dtype=object)
    for i, v in enumerate(values):
        out[i, 0] = "" if v is None else str(v)
    return out


def _col(a):
    a = np.asarray(a)
    if a.dtype == object:
        return _cellstr(list(a))
    return a.reshape(-1, 1) if a.ndim == 1 else a


def _all_messages(log):
    """Every message type, every field, in file order, from the fast decoder."""
    fl = log.fast
    out, used = {}, set()
    for name in sorted(fl.names()):
        fmt = fl.by_name.get(name)
        rec = fl.records(name)
        if fmt is None or rec is None or not len(rec):
            continue
        fields, fused = {}, set()
        for col in dict.fromkeys(fmt.columns):          # duplicates: pymavlink keeps the last
            fields[_name(col, fused)] = _col(fastread.column(rec, fmt, col))
        if "TimeUS" in fmt.columns:
            tus = rec[rec.dtype.names[fmt.columns.index("TimeUS")]].astype(np.int64)
            fields[_name("t", fused)] = ((tus - int(log.t0 or 0)) / 1e6).reshape(-1, 1)
        out[_name(name, used)] = fields
    return out


def _checked_messages(log):
    """Fallback when the file was read by pymavlink: the fields the checks use, one struct per instance."""
    out, used = {}, set()
    for (typ, inst), fields in sorted(log.msgs.items()):
        key = typ if inst == 0 else f"{typ}_{inst}"
        fused = set()
        out[_name(key, used)] = {_name(k, fused): _col(v) for k, v in fields.items()}
    return out


def _report(r):
    checks = r.checks
    return {
        "tool": "ardupilot-log-doctor", "version": __version__,
        "file": os.path.basename(r.path), "firmware": r.firmware, "vehicle": r.vehicle, "board": r.board or "",
        "duration_s": float(r.duration_s), "status": r.status, "verdict": r.verdict,
        "pass": r.counts["PASS"], "warn": r.counts["WARN"], "fail": r.counts["FAIL"],
        "flights": np.array(r.flights, dtype=float).reshape(-1, 2),
        "summary": {_name(k, set()): (v if isinstance(v, (int, float)) else str(v)) for k, v in r.summary.items()
                    if v is not None},
        "checks": {
            "name": _cellstr([c.name for c in checks]),
            "status": _cellstr([c.status for c in checks]),
            "measured": _cellstr([c.measured for c in checks]),
            "value": np.array([np.nan if c.value is None else float(c.value) for c in checks]).reshape(-1, 1),
            "limit": _cellstr([c.limit for c in checks]),
            "hint": _cellstr([c.hint or "" for c in checks]),
        },
        "not_checked": {"area": _cellstr([a for a, _ in r.not_checked]),
                        "reason": _cellstr([w for _, w in r.not_checked])},
        "notch": {k: v for k, v in (r.notch or {}).items() if isinstance(v, (int, float))},
    }


def write_mat(r, path, compress=True):
    """Write the log and report of `r` (a doctor.Report) to `path`. Returns the path.

    compress=False is about 3x faster and 5x bigger: right for a temporary file that is loaded at once.
    """
    try:
        from scipy.io import savemat
    except ImportError as e:
        raise MatlabExportError('the MATLAB export needs scipy: pip install "ardupilot-log-doctor[matlab]"') from e
    log = r.log
    data = {
        "log": _all_messages(log) if log.fast is not None else _checked_messages(log),
        "params": {},
        "report": _report(r),
        "modes": {"start": np.array([a for a, _, _ in r.modes], dtype=float).reshape(-1, 1),
                  "stop": np.array([b for _, b, _ in r.modes], dtype=float).reshape(-1, 1),
                  "mode": _cellstr([m for _, _, m in r.modes])},
        "messages": {"t": np.array([t for t, _ in log.texts], dtype=float).reshape(-1, 1),
                     "text": _cellstr([m for _, m in log.texts])},
    }
    used = set()
    for k, v in sorted(log.params.items()):
        if v is not None:
            data["params"][_name(k, used)] = float(v)
    if r.spectrum is not None:
        s = r.spectrum
        data["spectrum"] = {"freq_hz": np.asarray(s.freqs, float).reshape(-1, 1), "psd": np.asarray(s.psd, float).reshape(-1, 1),
                            "peak_hz": float(s.peak_hz), "rate_hz": float(s.rate_hz), "source": s.source}
    savemat(path, data, do_compression=compress, oned_as="column", long_field_names=True)
    return path
