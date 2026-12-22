"""Fast DataFlash (.BIN) decoder: one numpy call per message type instead of one Python object per record.

ArduPilot logs are a stream of fixed-length records: 0xA3 0x95 <type id> <body>. FMT records say how long each
type is and how its body is laid out. This module walks the stream once to find where every record starts,
then decodes all records of a type together with a numpy structured dtype.

It follows pymavlink's rules (pymavlink.DFReader) so the values are the same:
- only the format character sets the scale (c/C/e/E: /100, L: /1e7); FMTU multipliers change units, not values;
- bytes that don't start a record are skipped until the next 0xA3 0x95;
- a record of a type that was never defined (by an FMT record) ends the log, as in pymavlink;
- a record cut off by the end of the file is ignored.
Anything it can't handle raises FastReadError, and the caller falls back to pymavlink.
"""

import numpy as np

HEAD1, HEAD2 = 0xA3, 0x95
FMT_TYPE = 0x80
FMT_LEN = 89                       # 3-byte header + B B 4s 16s 64s

# format character -> (numpy dtype, scale divisor or None)
DTYPES = {
    "b": ("i1", None), "B": ("u1", None), "M": ("i1", None),
    "h": ("<i2", None), "H": ("<u2", None), "i": ("<i4", None), "I": ("<u4", None),
    "q": ("<i8", None), "Q": ("<u8", None), "f": ("<f4", None), "d": ("<f8", None), "g": ("<f2", None),
    "n": ("S4", None), "N": ("S16", None), "Z": ("S64", None),
    "a": (("<i2", (32,)), None),
    "c": ("<i2", 100.0), "C": ("<u2", 100.0), "e": ("<i4", 100.0), "E": ("<u4", 100.0),
    "L": ("<i4", 1.0 / 1.0e-7),    # the exact divisor pymavlink uses: raw / (1.0 / 1e-7)
}
TEXT = {"n", "N", "Z"}
TAIL_SLACK = 528                   # pymavlink ignores damage this close to the end (block-log padding)


class FastReadError(Exception):
    """The fast path can't decode this file; use pymavlink instead."""


class Format:
    __slots__ = ("type", "name", "length", "format", "columns", "dtype")

    def __init__(self, type_id, name, length, fmt, columns):
        self.type, self.name, self.length, self.format = type_id, name, length, fmt
        self.columns = [c for c in columns.split(",") if c] if columns else []
        fields = []
        for i, ch in enumerate(fmt):
            if ch not in DTYPES:
                raise FastReadError(f"unsupported format character {ch!r} in {name}")
            col = self.columns[i] if i < len(self.columns) else f"_{i}"
            # numpy needs unique names; a duplicated column keeps pymavlink's choice (the last one) under its name
            fields.append((col if col not in [f[0] for f in fields] else f"_{i}", DTYPES[ch][0]))
        self.dtype = np.dtype(fields)
        if self.dtype.itemsize != length - 3:
            raise FastReadError(f"{name}: FMT length {length} doesn't match its format {fmt!r}")


def _text(b):
    try:
        s = b.decode("utf-8")
    except UnicodeDecodeError:
        s = b.decode("ISO-8859-1")
    return s.split("\0", 1)[0]


def _fmt_record(data, ofs):
    body = data[ofs + 3:ofs + FMT_LEN]
    type_id, length = body[0], body[1]
    name = _text(bytes(body[2:6]))
    fmt = _text(bytes(body[6:22]))
    cols = _text(bytes(body[22:86]))
    return type_id, name, length, fmt, cols


def scan(data):
    """Walk the record stream once. Returns (formats by type id, record offsets by type id, damaged byte runs)."""
    formats = {}
    lengths = [0] * 256
    lengths[FMT_TYPE] = FMT_LEN
    offsets = [None] * 256
    n = len(data)
    ofs = 0
    damaged = 0
    find = data.find
    head = bytes((HEAD1, HEAD2))
    while ofs + 3 < n:
        if data[ofs] != HEAD1 or data[ofs + 1] != HEAD2:
            nxt = find(head, ofs + 1)
            if n - ofs >= TAIL_SLACK:
                damaged += 1
            if nxt < 0:
                break
            ofs = nxt
            continue
        t = data[ofs + 2]
        ln = lengths[t]
        if ln == 0:
            break                                   # undefined type: pymavlink stops here too
        lst = offsets[t]
        if lst is None:
            lst = offsets[t] = []
        lst.append(ofs)
        if t == FMT_TYPE:
            if ofs + FMT_LEN > n:
                break
            type_id, name, length, fmt, cols = _fmt_record(data, ofs)
            try:
                f = Format(type_id, name, length, fmt, cols)
            except FastReadError:
                if lengths[type_id] == 0:
                    lengths[type_id] = length       # can still be skipped over, just not decoded
                f = None
            if f is not None:
                if type_id in formats and formats[type_id].format != fmt and offsets[type_id]:
                    raise FastReadError(f"{name} is redefined with a different layout mid-log")
                formats[type_id] = f
                if lengths[type_id] == 0:
                    lengths[type_id] = length       # pymavlink keeps the first length it saw
        ofs += ln
    return formats, offsets, damaged


def decode(buf, fmt, offs):
    """All records of one type at the given offsets -> numpy structured array (cut-off last record dropped)."""
    offs = np.asarray(offs, dtype=np.int64)
    offs = offs[offs + fmt.length <= len(buf)]
    if not len(offs):
        return np.zeros(0, dtype=fmt.dtype)
    body = fmt.length - 3
    idx = (offs + 3)[:, None] + np.arange(body, dtype=np.int64)
    return np.ascontiguousarray(buf[idx]).view(fmt.dtype).reshape(-1)


def column(rec, fmt, name):
    """One field as pymavlink would give it: float64 numbers (scaled), (N, 32) for arrays, str for text."""
    i = len(fmt.columns) - 1 - fmt.columns[::-1].index(name)     # pymavlink keeps the last of duplicate names
    ch = fmt.format[i]
    raw = rec[rec.dtype.names[i]]
    if ch in TEXT:
        return np.array([_text(b) for b in raw.tolist()], dtype=object)
    out = raw.astype(np.float64)
    div = DTYPES[ch][1]
    if div is not None:
        out = out / div
    return out


class FastLog:
    """Decoded file: formats by name, and structured records by name, in file order."""

    def __init__(self, path):
        with open(path, "rb") as f:
            data = f.read()
        self.buf = np.frombuffer(data, dtype=np.uint8)
        self.formats, offsets, self.damaged = scan(data)
        self.by_name = {f.name: f for f in self.formats.values()}
        self._offsets = {f.name: offsets[t] for t, f in self.formats.items() if offsets[t]}
        self._cache = {}

    def names(self):
        return [n for n in self._offsets if n != "FMT"]

    def offsets(self, name):
        return np.asarray(self._offsets.get(name, ()), dtype=np.int64)

    def records(self, name):
        if name not in self._cache:
            fmt = self.by_name.get(name)
            offs = self._offsets.get(name)
            self._cache[name] = None if fmt is None or not offs else decode(self.buf, fmt, offs)
        return self._cache[name]
