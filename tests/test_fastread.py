"""The fast numpy decoder must give exactly what the pymavlink reader gives, on clean and damaged logs."""

import random

import numpy as np
import pytest

from log_doctor import reader
from synthlog import flight_log


def slow_log(path):
    log = reader.Log.__new__(reader.Log)
    log.path = path
    log.msgs, log.texts, log.params = {}, [], {}
    log.t0, log.t_end, log.corrupt_records, log.fast = None, 0.0, 0, None
    log._load()
    return log


def assert_same(a, b):
    assert a.t0 == b.t0
    assert a.t_end == pytest.approx(b.t_end, abs=1e-9)
    assert a.texts == b.texts
    assert a.params == b.params
    assert set(a.msgs) == set(b.msgs)
    for key in a.msgs:
        assert list(a.msgs[key]) == list(b.msgs[key]), key
        for name in a.msgs[key]:
            x, y = a.msgs[key][name], b.msgs[key][name]
            assert x.shape == y.shape and np.array_equal(x, y, equal_nan=True), (key, name)


@pytest.mark.parametrize("vehicle", ["copter", "plane"])
def test_fast_reader_matches_pymavlink(tmp_path, vehicle):
    path = str(tmp_path / "f.BIN")
    flight_log(path, vehicle=vehicle)
    fast = reader.Log(path)
    assert fast.fast is not None, "fast decoder fell back to pymavlink on a clean log"
    assert_same(slow_log(path), fast)


def _damage(data, rng, kind):
    data = bytearray(data)
    n = len(data)
    start = rng.randrange(2000, n - 2000)
    if kind == "flip":
        for _ in range(20):
            i = rng.randrange(2000, n)
            data[i] ^= 1 << rng.randrange(8)
    elif kind == "zeros":
        data[start:start + rng.randrange(10, 600)] = bytes(rng.randrange(10, 600))
    elif kind == "garbage":
        data[start:start] = bytes(rng.randrange(256) for _ in range(rng.randrange(1, 300)))
    elif kind == "truncate":
        del data[start:]
    elif kind == "drop":
        del data[start:start + rng.randrange(1, 200)]
    return bytes(data)


@pytest.mark.parametrize("seed", range(40))
def test_damaged_logs_never_crash_and_match(tmp_path, seed):
    rng = random.Random(seed)
    clean = str(tmp_path / "clean.BIN")
    flight_log(clean, duration=40.0)
    kind = ["flip", "zeros", "garbage", "truncate", "drop"][seed % 5]
    path = str(tmp_path / "damaged.BIN")
    with open(clean, "rb") as f:
        damaged = _damage(f.read(), rng, kind)
    with open(path, "wb") as f:
        f.write(damaged)
    try:
        slow = slow_log(path)
    except reader.LogError:
        return
    fast = reader.Log(path)
    if fast.fast is None:
        return                      # fell back to pymavlink: identical by construction
    assert_same(slow, fast)
    if kind in ("zeros", "garbage", "drop"):
        assert fast.corrupt_records >= slow.corrupt_records
