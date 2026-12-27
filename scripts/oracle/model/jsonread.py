"""How 1.1.0 reads JSON: serde_json 1.0.157's `from_str` into the serde types, by their recorded Rust declarations (ADR 009).

Transcribed from serde_json's src/de.rs and src/read.rs, serde_derive 1.0.230's visitors and glam 0.29.3's, the versions 1.1.0's Cargo.lock
pins. Values are jsontext.py's: `text(ty, read(ty, doc)[0])` is the document 1.1.0 would write back. Two differences are meant.
One is ADR 005 row 107: an f32 is the correctly rounded value of its text, where 1.1.0 rounds it to an f64 first, and that not always
correctly, since serde_json is built without `float_roundtrip`. The other is a `null` for a cost, which is infinity (row 24) and which
1.1.0 writes and refuses: `Reader.wider` notes it. (falak 2.1.1's scripts/oracle/emit/jsonread.py, given f32s, vectors, tuple structs and
variants with fields. Maps join with the modules that have them, and so do the checks some types make on loading: `CHECKS`.)
"""
import math
import re

import mpfr_ref as M

from . import jsontext as J
from .rules import EPSILON, F32_MAX
from .voxel import fits

DEPTH = 128             # the open containers the port's parser allows (bayan's limit)
ESCAPES = {'"': '"', "\\": "\\", "/": "/", "b": "\b", "f": "\f", "n": "\n", "r": "\r", "t": "\t"}
DIGITS = tuple("-0123456789")
DEFAULTS = {"max_climb": M.from_decimal32("0.9"), "top": None}    # what a document may leave out: 1.0.0 had no `max_climb`, and 1.x has no `top`


class Refused(Exception):
    """serde_json returns an error."""


class Reader:
    """`mapped` collects what serde_json reads and the port refuses (ADR 005 rows 108 and 112), `wider` what the port alone reads."""

    def __init__(self, doc):
        self.s, self.i, self.depth, self.mapped, self.wider = doc, 0, 0, set(), set()

    def peek(self):
        return self.s[self.i] if self.i < len(self.s) else ""

    def next(self):
        c = self.peek()
        self.i += 1
        return c

    def blank(self):
        """parse_whitespace: skips blanks and peeks."""
        while self.peek() and self.peek() in " \n\t\r":
            self.i += 1
        return self.peek()

    def expect(self, c):
        if self.next() != c:
            raise Refused(f"expected {c!r} at {self.i - 1}")

    def word(self, w):
        for c in w:
            self.expect(c)

    # ── scalars ─────────────────────────────────────────────────────────────────────────────────────────────────────

    def number(self):
        """(kind, value, text): parse_integer and what follows it; kind is U64, I64 or F64."""
        start = self.i
        if self.peek() == "-":
            self.i += 1
        m = re.compile(r"(?:0|[1-9][0-9]*)(\.[0-9]+)?([eE][+-]?[0-9]+)?", re.ASCII).match(self.s, self.i)
        if not m or (m[0] == "0" and self.s[m.end():m.end() + 1].isascii() and self.s[m.end():m.end() + 1].isdigit()):
            raise Refused(f"invalid number at {start}")
        self.i = m.end()
        if self.peek() in (".", "e", "E") and not m[2]:
            raise Refused(f"invalid number at {start}")
        t = self.s[start:self.i]
        if not m[1] and not m[2]:
            n = int(t)
            if t[0] != "-" and n < 2 ** 64:
                return "U64", n, t
            if t[0] == "-" and -2 ** 63 <= n < 0:
                return "I64", n, t
        return "F64", None, t                                # `-0` too: an integer that keeps its sign is none

    def f32(self):
        if self.blank() not in DIGITS:
            raise Refused("not a number")
        _, _, t = self.number()
        if math.isinf(M.from_decimal(t)):                    # what no f64 holds; a number past the f32s alone is an infinity
            raise Refused("number out of range")
        return M.from_decimal32(t)

    def integer(self, ty):
        lo, hi = J.INTS[ty]
        if self.blank() not in DIGITS:
            raise Refused("not a number")
        kind, n, _ = self.number()
        if kind == "F64" or not lo <= n <= hi:
            raise Refused(f"not a {ty}")
        if n >= 2 ** 63 and ty == "usize":
            self.mapped.add("a count past an i64")
        return n

    def f64(self):
        """A span's `top`, which the port alone reads: 1.1.0 passes over it, and so takes any value there. And a position that adds up,
        which 1.1.0 reads as an f32 (ADR 005 row 15)."""
        if self.blank() not in DIGITS:
            raise Refused("not a number")
        x = M.from_decimal(self.number()[2])
        if math.isinf(x):
            raise Refused("number out of range")
        return x

    def cost(self):
        if self.blank() != "n":
            return self.f32()
        self.word("null")
        self.wider.add("a null cost")
        return math.inf

    def bool(self):
        c = self.blank()
        if c not in ("t", "f"):
            raise Refused("not a bool")
        self.word("true" if c == "t" else "false")
        return c == "t"

    def hex4(self):
        h = self.s[self.i:self.i + 4]
        if not re.fullmatch(r"[0-9a-fA-F]{4}", h, re.ASCII):
            raise Refused("invalid escape")
        self.i += 4
        return int(h, 16)

    def string(self, read=True):
        """parse_str, or with `read` off ignore_str, which takes any four hex digits."""
        self.expect('"')
        out = []
        while True:
            c = self.next()
            if c == '"':
                return "".join(out)
            if c == "" or c < " ":
                raise Refused("end of text or a control character in a string")
            if c != "\\":
                out.append(c)
                continue
            c = self.next()
            if c != "u":
                if c not in ESCAPES:
                    raise Refused("invalid escape")
                out.append(ESCAPES[c])
                continue
            n = self.hex4()
            if 0xD800 <= n <= 0xDBFF and self.s[self.i:self.i + 2] == "\\u":
                back = self.i
                self.i += 2
                low = self.hex4()
                if 0xDC00 <= low <= 0xDFFF:
                    out.append(chr(0x10000 + (n - 0xD800 << 10) + low - 0xDC00))
                    continue
                self.i = back
            if 0xD800 <= n <= 0xDFFF:
                if read:
                    raise Refused("lone surrogate")
                self.mapped.add("a lone surrogate escape")
                continue
            out.append(chr(n))

    def key(self):
        if self.blank() != '"':
            raise Refused("a key must be a string")
        name = self.string()
        self.colon()
        return name

    def ignore(self):
        """ignore_value: any JSON value, its strings unread and its nesting unlimited."""
        c = self.blank()
        if c == '"':
            self.string(read=False)
        elif c in ("n", "t", "f"):
            self.word({"n": "null", "t": "true", "f": "false"}[c])
        elif c and c in DIGITS:
            self.number()
        elif c in ("[", "{"):
            self.open(c)
            first = True
            while self.more("]" if c == "[" else "}", first):
                first = False
                if c == "{":
                    if self.blank() != '"':
                        raise Refused("a key must be a string")
                    self.string(read=False)
                    self.colon()
                self.ignore()
            self.depth -= 1
        else:
            raise Refused("expected a value")

    # ── containers ──────────────────────────────────────────────────────────────────────────────────────────────────

    def open(self, c):
        self.expect(c)
        self.depth += 1
        if self.depth > DEPTH:
            self.mapped.add(f"nesting past {DEPTH} levels")

    def colon(self):
        self.blank()
        self.expect(":")

    def more(self, close, first):
        """Whether another element or key follows; consumes the comma, or the closing bracket."""
        c = self.blank()
        if c == close:
            self.i += 1
            return False
        if not first:
            self.expect(",")
            if self.blank() == close:
                raise Refused("trailing comma")
        return True

    def seq(self, types, ty=None):
        """An array: of exactly `types`, or of any number of `ty`."""
        if self.blank() != "[":
            raise Refused("not an array")
        self.open("[")
        out = []
        while self.more("]", not out):
            if ty is None and len(out) == len(types):
                raise Refused("too many elements")
            out.append(self.read(ty or types[len(out)]))
        self.depth -= 1
        if ty is None and len(out) != len(types):
            raise Refused("too few elements")
        return out

    def struct(self, pairs):
        """serde_derive's visitor of the fields `pairs`: an object by name, or an array by position."""
        c = self.blank()
        if c == "[":
            back = self.i, self.depth
            try:
                return self.seq([t for _, t in pairs])
            except Refused:
                if pairs[-1][0] not in DEFAULTS:                # `#[serde(default)]`, on the last field: the array may end before it
                    raise
            self.i, self.depth = back
            return [*self.seq([t for _, t in pairs[:-1]]), DEFAULTS[pairs[-1][0]]]
        if c != "{":
            raise Refused("neither an object nor an array")
        self.open(c)
        types, got, first = dict(pairs), {}, True
        while self.more("}", first):
            first = False
            name = self.key()
            if name in got:
                raise Refused(f"duplicate field {name}")
            if name in types:
                got[name] = self.read(types[name])
            else:
                self.ignore()
        self.depth -= 1
        for name, t in pairs:
            if name not in got:
                if name in DEFAULTS:
                    got[name] = DEFAULTS[name]
                    continue
                if not t.startswith("Option<"):
                    raise Refused(f"missing field {name}")
                got[name] = None
        return [got[name] for name, _ in pairs]

    def span(self):
        """A `HeightSpan` as the port reads it: voxels up to a u32's end, and from an object its `top` too. 1.1.0 passes over that key, whatever
        is there."""
        pairs = [(n, "u32") if (("HeightSpan", n) in J.VOXELS) else (n, t) for n, t in J.STRUCTS["HeightSpan"]]
        named, back = self.blank() == "{", (self.i, self.depth)
        value, top = self.struct(pairs), None
        end = self.i, self.depth
        if named:
            self.i, self.depth = back
            try:
                top = self.struct([*pairs, ("top", "f64")])[3]
            except Refused:
                self.mapped.add("a top that is no number, or is there twice")
            self.i, self.depth = end
        if max(value[:2]) > 2 ** 16 - 1:
            self.wider.add("a voxel past 65535")
        return [*value, float(value[1]) if top is None else top]

    def numbered(self, key, ty):
        """A map with integers for keys: `MapKey::deserialize_number` takes the digits between the quotes as they stand. The port's parser has
        read the string before, and knows no difference between a digit and its escape."""
        if self.blank() != "{":
            raise Refused("not a map")
        self.open("{")
        held, first = {}, True
        while self.more("}", first):
            first = False
            if self.blank() != '"':
                raise Refused("a key must be a string")
            start = self.i + 1
            text = self.string()
            lo, hi = J.INTS[key]
            if not re.fullmatch(r"-?(0|[1-9][0-9]*)", text, re.ASCII) or text == "-0" or not lo <= int(text) <= hi:
                raise Refused(f"no {key} for a key")
            if self.s[start:self.i - 1] != text:
                self.wider.add("an escape in a number's digits")
            self.colon()
            held[int(text)] = self.read(ty)
        self.depth -= 1
        return sorted(held.items())

    def enum(self, ty):
        """A name, or an object of one name and its payload: null for a unit variant, a struct's fields for the others."""
        c = self.blank()
        if c not in ('"', "{"):
            raise Refused("not an enum")
        bare = c == '"'
        if bare:
            name = self.string()
        else:
            self.open("{")
            name = self.key()
        if name not in J.ENUMS[ty]:
            raise Refused("unknown variant")
        payload = J.ENUMS[ty][name]
        if payload is not None and bare:
            raise Refused("a unit variant, expected one with fields")
        value = name if payload is None else (name, self.struct(payload))
        if bare:
            return value
        if payload is None:
            self.blank()
            self.word("null")
        self.blank()
        self.expect("}")
        self.depth -= 1
        return value

    def read(self, ty):
        if ty in ("f32", "f64", "bool", "cost"):
            return getattr(self, ty)()
        if ty in J.INTS:
            return self.integer(ty)
        if ty in J.NEWTYPES:
            return self.read(J.NEWTYPES[ty])
        if ty == "HeightSpan":
            return self.span()
        if ty in J.STRUCTS:
            value = self.struct([(n, "[f64;2]" if (ty, n) in J.WIDE else J.COSTS.get((ty, n), t)) for n, t in J.STRUCTS[ty]])
            return CHECKS[ty](self, value) if ty in CHECKS else value
        if ty in J.ENUMS:
            return self.enum(ty)
        if m := re.fullmatch(r"Option<(.+)>", ty):
            if self.blank() != "n":
                return self.read(m[1])
            self.word("null")
            return None
        if m := re.fullmatch(r"Vec<(.+)>", ty):
            return self.seq((), m[1])
        if (m := re.fullmatch(r"HashMap<(\w+),(\w+)>", ty)) and m[1] in J.STRUCTS:       # deserialize_tile_map: pairs, of which the last for a key counts
            held = {tuple(k): v for k, v in self.seq((), f"({m[1]},{m[2]})")}
            return [[list(k), held[k]] for k in sorted(held)]
        if m and J.NEWTYPES.get(m[1]) in J.INTS:                 # an object whose keys are numbers; the last of equal ones counts, and the port writes them in order
            return self.numbered(J.NEWTYPES[m[1]], m[2])
        return self.seq(J.items(ty, None))                   # a vector, an array or a tuple; a ValueError for a type without a reader


def nav_grid(r, value):
    """`TryFrom<NavGridData>`: refuses what does not fit together, and raises each cost to the least there is."""
    width, height, size, words, costs, diagonal = value
    cells = width * height
    if not (math.isfinite(size) and size > 0.0):
        raise Refused("invalid cell size")
    if cells >= 2 ** 64:
        raise Refused("grid dimensions overflow")
    if len(words) != (cells + 63) // 64 or len(costs) != cells:
        raise Refused("a word for every 64 cells, and a cost for each")
    if max(width, height) > 2 ** 31:
        r.mapped.add("a side past 2147483648 cells")
    return [width, height, size, words, [max(c, EPSILON) for c in costs], diagonal]


def influence_map(r, value):
    """`TryFrom<InfluenceMapData>`. An infinite cell size, which only a number past the f32s gives, is the largest f32 (ADR 005 row 37)."""
    width, height, size, values = value
    if math.isnan(size) or size <= 0.0:
        raise Refused("invalid cell size")
    if len(values) != width * height:                           # a product past a usize among them, since no document holds so many
        raise Refused("a value for each cell")
    return [width, height, min(size, F32_MAX), values]


def path_corridor(_, value):
    """`From<PathCorridorData>`: the agent is in the last polygon at most."""
    polys, position, goal, current = value
    return [polys, position, goal, min(current, max(len(polys) - 1, 0))]


def path_follower(r, value):
    """1.1.0 takes any waypoint. Nobody arrives at one that is not finite, and the port refuses it (row 83)."""
    if not all(math.isfinite(c) for p in value[0] for c in p):
        r.mapped.add("a waypoint that is not finite")
    return value


def tiled_nav_mesh(r, value):
    """1.1.0 takes any size. With one that is not above 0 no position is in a tile, and the port refuses it."""
    if not (math.isfinite(value[0]) and value[0] > 0.0):
        r.mapped.add("a tile size that is not finite and above 0")
    return value


def nav_volume(r, value):
    """`TryFrom<NavVolumeData>`. A cost below 0 is raised to 0, as where it is set (ADR 005 row 101)."""
    *sides, size, words, costs = value
    cells = math.prod(sides)
    if cells >= 2 ** 64:
        raise Refused("NavVolume dimensions overflow")
    if len(words) != (cells + 63) // 64 or len(costs) != cells:
        raise Refused("a word for every 64 cells, and a cost for each")
    if not (math.isfinite(size) and size > 0.0):
        raise Refused("invalid cell size")
    if not fits(*sides):
        r.mapped.add("a side past 2147483648 cells")
    return [*sides, size, words, [max(c, 0.0) for c in costs]]


def heightfield(_, value):
    """`TryFrom<HeightfieldData>`. The spans of a column are put in order (row 103)."""
    width, depth, origin, size, height, spans = value
    if len(spans) != width * depth or not spans:                # a product past a usize among them, since no document holds so many
        raise Refused("a column for each cell")
    if not all(math.isfinite(s) and s > 0.0 for s in (size, height)):
        raise Refused("cell sizes must be positive and finite")
    return [width, depth, origin, size, height, [sorted(column, key=lambda s: s[0]) for column in spans]]


CHECKS = {"PathFollower": path_follower, "NavVolume": nav_volume, "Heightfield": heightfield, "TiledNavMesh": tiled_nav_mesh, "NavGrid": nav_grid, "InfluenceMap": influence_map, "PathCorridor": path_corridor}


def read(ty, doc):
    """(value, what the port refuses in it, what 1.1.0 refuses in it): the bytes `doc` as a Rust `ty`. Raises Refused as serde_json returns an error."""
    try:
        r = Reader(doc.decode())
    except UnicodeDecodeError:
        raise Refused("not UTF-8: no &str") from None
    v = r.read(ty)
    if r.blank():
        raise Refused("trailing characters")
    return v, r.mapped, r.wider


def self_checks():
    for ty, doc, want in (("f32", b" -0 ", "-0.0"), ("f32", b"1E5", "100000.0"), ("f32", b"1e39", "null"), ("f32", b"7.038531e-26", "7.038531e-26"),
                          ("f32", b"3.4028235677973366e38", "3.4028235e+38"), ("u32", b"4294967295", "4294967295"), ("bool", b" true", "true"),
                          ("PathStatus", b'{"Partial":null}', '"Partial"'), ("NavError", b' {"EmptyMesh" : null } ', '"EmptyMesh"'),
                          ("NavError", b'{"GridOverflow":[5,10]}', '{"GridOverflow":{"width":5,"height":10}}'),
                          ("NavError", b'{"InvalidCellSize":{"x":[1],"value":2}}', '{"InvalidCellSize":{"value":2.0}}'),
                          ("PathRequest", b"[[1,2],[3,4]]", '{"start":[1.0,2.0],"goal":[3.0,4.0]}'),
                          ("PathResult", b'{"length":0,"waypoints":[],"status":"Found"}', '{"status":"Found","waypoints":[],"length":0.0}'),
                          ("GridPos", b"[-2147483648,7]", '{"x":-2147483648,"y":7}'),
                          ("NavGrid", b'[2,1,1,[18446744073709551615],[0,null],false]',
                           '{"width":2,"height":1,"cell_size":1.0,"walkable":[18446744073709551615],"costs":[1.1920929e-7,null],"allow_diagonal":false}'),
                          ("PathCorridor", b"[[3,4],[1,2],[3,4],7]", '{"polys":[3,4],"position":[1.0,2.0],"goal":[3.0,4.0],"current_idx":1}'),
                          ("TiledNavMesh", b'[5,[[[1,0],[[[]],[5,0]]],[[0,7],[[[]],[1,2]]],[[1,0],[[[]],[3,4]]]],[[[[0,7],1],[[9,9],2],null]]]',
                           '{"tile_size":5.0,"tiles":[[{"x":0,"y":7},{"mesh":{"polys":[]},"origin":[1.0,2.0]}],[{"x":1,"y":0},{"mesh":{"polys":[]},"origin":[3.0,4.0]}]],'
                           '"connections":[{"from":{"tile":{"x":0,"y":7},"local":1},"to":{"tile":{"x":9,"y":9},"local":2},"cost":null}]}'),
                          ("MultiLayerNavMesh", b'{"layers":{"7":[[]],"0":{"polys":[]}, "7" :[[]]},"connections":[[[0,1],[7,2],null,true]]}',
                           '{"layers":{"0":{"polys":[]},"7":{"polys":[]}},"connections":[{"from":{"layer":0,"poly":1},"to":{"layer":7,"poly":2},"cost":null,"bidirectional":true}]}'),
                          ("NavVolume", b"[3,1,1,2,[7],[1,-2,null]]", '{"width":3,"height":1,"depth":1,"cell_size":2.0,"navigable":[7],"costs":[1.0,0.0,null]}'),
                          ("HeightfieldConfig", b"[1,2,3,4,5,6]", '{"cell_size":1.0,"cell_height":2.0,"max_slope":3.0,"agent_height":4.0,"agent_radius":5.0,"min_region_area":6,"max_climb":0.9}'),
                          ("HeightSpan", b'{"top":1.5,"min_y":1,"max_y":2,"walkable":true}', '{"min_y":1,"max_y":2,"walkable":true,"top":1.5}'),
                          ("HeightSpan", b'{"min_y":1,"max_y":2,"walkable":true,"top":2}', '{"min_y":1,"max_y":2,"walkable":true}'),
                          ("Heightfield", b'[1,1,[0,0,0],1,1,[[[7,8,true],{"min_y":0,"max_y":70000,"walkable":false}]]]',
                           '{"width":1,"depth":1,"origin":[0.0,0.0,0.0],"cell_size":1.0,"cell_height":1.0,"spans":[[{"min_y":0,"max_y":70000,"walkable":false},{"min_y":7,"max_y":8,"walkable":true}]]}'),
                          ("ColliderShape", b'{"ConvexPoly":[[[1,2],[3,4]]]}', '{"ConvexPoly":{"vertices":[[1.0,2.0],[3.0,4.0]]}}'),
                          ("Agent", b"[[0.1,1e39],[0.1,-0],1,2,null]", '{"position":[0.1,1e+39],"velocity":[0.1,-0.0],"max_speed":1.0,"max_force":2.0,"follower":null}'),
                          ("FormationShape", b'{"Grid":{"columns":3,"spacing":2}}', '{"Grid":{"spacing":2.0,"columns":3}}'),
                          ("InfluenceMap", b"[1,2,1e39,[1,-2]]", '{"width":1,"height":2,"cell_size":3.4028235e+38,"values":[1.0,-2.0]}')):
        v, *_ = read(ty, doc)
        assert J.text(ty, v, wide=True)[0] == want, (ty, doc, v)
    for ty, doc in (("f32", b"01"), ("f32", b"1."), ("f32", b"1e400"), ("f32", b"null"), ("u32", b"-0"), ("u32", b"1.0"), ("u32", b"4294967296"),
                    ("usize", b"18446744073709551616"), ("bool", b"1"), ("PathStatus", b'"found"'), ("PathStatus", b'{"Found":1}'),
                    ("NavError", b'"GridOverflow"'), ("NavError", b'{"GridOverflow":null}'), ("NavError", b'{"GridOverflow":[5]}'),
                    ("NavError", b'{"GridOverflow":[5,6,7]}'), ("NavError", b'{"EmptyMesh":{}}'), ("NavError", b'{"EmptyMesh":null,"EmptyMesh":null}'),
                    ("Vec2", b"[1]"), ("Vec2", b"[1,2,3]"), ("Vec2", b'{"x":1,"y":2}'), ("Vec2", b"[1,2,]"), ("PathRequest", b"{}"), ("PathRequest", b"[[1,2]]"),
                    ("f32", b"1 2"), ("f32", b""), ("GridPos", b"[2147483648,0]"), ("GridPos", b"[-0,0]"), ("NavGrid", b"[2,1,0,[1],[1,1],true]"),
                    ("NavGrid", b"[2,1,1,[1],[1],true]"), ("NavGrid", b"[2,1,1,[],[1,1],true]"), ("NavGrid", b"[2,1,1,[-1],[1,1],true]"),
                    ("NavGrid", b"[4294967296,4294967296,1,[],[],true]"), ("NavGrid", b"[2,1,1,[1],[1,1],1]"),
                    *(("MultiLayerNavMesh", b'{"layers":{%s:[[]]},"connections":[]}' % k) for k in (b"7", b'"01"', b'"-0"', b'"-1"', b'" 1"', b'"1 "', b'"1.0"', b'"1e0"', b'""', b'"4294967296"', b'"x"', b'"+1"')),
                    ("HeightSpan", b"[1,2,true,1.5]"), ("HeightSpan", b"[1,2]"), ("HeightSpan", b"[4294967296,2,true]"), ("HeightSpan", b"[-1,2,true]"), ("HeightfieldConfig", b"[1,2,3,4,5]"),
                    ("HeightfieldConfig", b"[1,2,3,4,5,6,7,8]"), ("Heightfield", b"[0,1,[0,0,0],1,1,[]]"), ("Heightfield", b"[1,1,[0,0,0],0,1,[[]]]"), ("Heightfield", b"[1,1,[0,0,0],1,1,[]]"),
                    ("NavVolume", b"[4,4,4,1,[],[]]"), ("NavVolume", b"[1,1,1,0,[1],[1]]"), ("ColliderShape", b'"Circle"'), ("ColliderShape", b'{"Circle":[[1,2]]}'),
                    ("InfluenceMap", b"[2,1,0,[1,1]]"), ("InfluenceMap", b"[2,1,1,[1,null]]"), ("InfluenceMap", b"[4294967296,4294967296,1,[]]")):
        try:
            got = read(ty, doc)
        except Refused:
            continue
        raise AssertionError((ty, doc, got))
