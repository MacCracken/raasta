"""The golden module `json`: what serde_json writes and reads of 1.1.0's types (D7, ADR 009). Class A, bytes and bits.

A document's row gives the value as the text 1.1.0 would write back, or `E:Deserialize`. Where serde_json reads something the port refuses,
the row holds the refusal and its note says so (ADR 005 row 108). `f32`, `usize` and `Vec<Vec2>` are the parts of src/json.cyr; the
whole types join with their modules. (falak 2.1.1's emit/json.py, for raasta's types.)
"""
import math
import random
from decimal import Decimal, localcontext

import golden as G
import mpfr_ref as M
from model import jsonread as JR
from model import jsontext as J

TYPES = ["NavError", "PathStatus", "PathRequest", "PathResult"]
NUMBERS = """0 -0 0.0 -0.0 1 -1 10 1.0 1.5 0.1 -2.5e3 1e5 1E5 1e+5 1E-05 1e00005 0e5 0.000e-400 1e-400 -1e-400 1e-45 7e-46 7.1e-46
1.401298464324817e-45 7.006492321624085e-46 7.006492321624086e-46 1.1754943508222875e-38 1.17549435e-38 1.1754942e-38 7.038531e-26
3.4028235e38 3.4028235677973362e38 3.4028235677973366e38 3.40282356779733661e38 3.402823567797336616e38 3.40282356779733661637539395458142568447e38
3.40282356779733661637539395458142568448e38 3.4028236e38 3.41e38 1e38 1e39 -1e39 1e308 1.7976931348623157e308 1.7976931348623159e308 1e309
-1e309 1e400 1e2147483647 1e2147483648 1e-2147483649 1e99999999999 0e99999999999 16777217 16777217.0000001 16777216.9999999 33554435
1.00000005960464477539 1.000000059604644775390625 1.0000000596046447753906250000000000000001 1.000000178813934326171875 9007199254740993
9223372036854775807 9223372036854775808 -9223372036854775808 -9223372036854775809 18446744073709551615 18446744073709551616
123456789012345678901234567890 0.30000001192092896 0.1000000014901161193847656250000000000000000000000000000000001
8.5 8.50 00 01 -01 1. .5 1.e5 1e 1e+ 1.5e- + +1 - -- -a 0x10 1_000 1,5 1f 1.5.5 1e5.5 NaN Infinity -Infinity inf nan null
true false "1" [1] {} {"a":1} 1a 1} 1] 1, 1:2""".split()
BLANKS = [b"", b" ", b" 1 ", b"\t1\n", b"\r\n1\r\n", b"\x0b1", b"\x0c1", b"1\x00", b"\xef\xbb\xbf1", b"\xc2\xa01", b"1 2", b"- 1", b"1 .5",
          b"1\xff", b"nul", b"nulll", b"/**/1", b"1//"]
COUNTS = """0 1 9 10 255 4294967295 4294967296 -1 -0 0.0 1.0 1e2 007 00 "5" null true [5] 9223372036854775807 9223372036854775808
18446744073709551615 18446744073709551616 -9223372036854775808 -9223372036854775809""".split()
ROWS = [b"[]", b" [ [ 1 , 2 ] , [ 3 , 4 ] ] ", b"[[1,2]]", b"[[1,2],[3]]", b"[[1,2],[3,4,5]]", b"[[]]", b"[1,2]", b"[[1,2],3]", b"[[1,2],[3,null]]",
        b"[[1,null],[3,4]]", b'[[1,"2"]]', b"[[1,2],]", b"[[1,2,]]", b"[[1 2]]", b"[[1,1e39]]", b"[[1,1e400]]", b"[[1,2]", b"[[1,2]]]", b"null", b"{}", b'{"0":[1,2]}',
        b'[{"x":1,"y":2}]', b"0", b'""', b"[null]", b"[[true,1]]", b"[[1,2],[3,4],[5,6],[7,8],[9,10],[11,12],[13,14],[15,16],[17,18]]"]
EXTRA = ['"x":1', '"x":1,"x":2', '"x":{"goal":3}', '"x":{"a":1,"a":2}', '"x":[1,[2,{"b":null}],"c",true,false]', '"x":1e400', '"x":-1e999999999999',
         '"x":"\\ud800"', '"x":["\\udc00\\ud800"]', '"x":{"\\ud800":1}', '"\\ud800":1', '"x":"\\u00"', '"x":"a\tb"', '"x":01', '"x":[1,]', '"x":',
         '"x"', 'x:1', '"":0', '"Goal":9', '"goal ":9', '"go\\u0061l":[5,6]', '"goal\\u0000":9', '"x":tru', '"x":nan', f'"x":{"[" * 126}{"]" * 126}',
         f'"x":{"[" * 127}{"]" * 127}', f'"x":{"[" * 128}{"]" * 128}', f'"x":{"[" * 300}1{"]" * 300}', f'"x":{"[" * 128}{"]" * 127}']


def request_docs():
    """Documents of every form serde_derive's visitor tells apart, on a PathRequest."""
    parts = ['"start":[1.5,-2.5]', '"goal":[0.0,1e-3]']
    doc = lambda p: ("{" + ",".join(p) + "}").encode()
    row = [p.split(":", 1)[1] for p in parts]
    arr = lambda r: ("[" + ",".join(r) + "]").encode()
    out = [doc(parts), doc(parts[::-1]), (" { " + " , ".join(p.replace(":", " : ", 1) for p in parts) + " } ").encode(), arr(row), arr(row[:1]), arr(row + ["null"])]
    out += [x for e in EXTRA for x in (doc(parts + [e]), doc([e] + parts))] + [doc(parts + [p]) for p in parts] + [doc([p]) for p in parts]
    out += [arr(row)[:-1] + b",]", arr(row)[:-1], doc(parts)[:-1], doc(parts)[:-1] + b",}", doc(parts) + b"1", b"{}", b"[]", b"null", b"1", b'"start"', b"", b"{",
            b"[", b"{,}", doc([p.replace(":", "=", 1) for p in parts]), doc(parts).replace(b',"', b';"', 1), doc(parts).replace(b'"goal"', b"goal"), b"[" + doc(parts) + b"]"]
    return out


def enum_docs(ty):
    """A variant as its name and as an object, with each payload that is not its own."""
    docs = []
    for name, payload in J.ENUMS[ty].items():
        docs += [f'"{name}"', f' "{name}" ', f'"{name.lower()}"', f'"{name}x"', f'"{name}\\u0000"', f'{{"{name}"}}', f'{{"{name}":}}', f'["{name}"]']
        bodies = ["null", " null ", "0", "{}", "[]", '""', '{"x":1}', "nul"]
        for t in (payload or ()) and [payload]:
            fits = ["7" if ty_ in J.INTS else "1.5" for _, ty_ in t]
            obj = lambda values, names: "{" + ",".join(f'"{n}":{v}' for n, v in zip(names, values)) + "}"
            names = [n for n, _ in t]
            bodies += [obj(fits, names), obj(fits[::-1], names[::-1]), obj(fits, names)[:-1] + ',"x":[{}]}', "[" + ",".join(fits) + "]", "[" + ",".join(fits + ["1"]) + "]",
                       "[" + ",".join(fits[1:]) + "]", obj(fits, names)[:-1] + f',"{names[0]}":7}}', "[" + obj(fits, names) + "]"]
            for k in range(len(t)):
                for x in ("null", "-1", "-0", "1.0", "1e2", '"7"', "true", "[7]", "18446744073709551615", "9223372036854775807", "1e39", "1e400"):
                    bodies.append(obj(fits[:k] + [x] + fits[k + 1:], names))
                bodies.append(obj(fits[:k] + fits[k + 1:], names[:k] + names[k + 1:]))
        docs += [f'{{"{name}":{b}}}' for b in bodies] + [f'{{"{name}":{bodies[-1]},"{name}":{bodies[-1]}}}', f'{{"{name}":{bodies[0]},"x":1}}', f'{{"{name}":{bodies[0]}']
    return [d.encode() for d in docs + ['""', "0", "null", "{}", "[]", "true", '{"Other":null}', '"None"', '{"None":null}', '"OutOfMemory"', '{"":null}']]


def struct_docs(ty, values):
    """The values written, then each field missing, twice and of a wrong kind, and the array form."""
    docs, rows = [], []
    for value in values:
        rows.append([J.text(t, x)[0] for (_, t), x in zip(J.STRUCTS[ty], value)])
        docs.append(J.text(ty, value)[0])
    parts = [f'"{n}":{x}' for (n, _), x in zip(J.STRUCTS[ty], rows[0])]
    obj, arr = lambda p: "{" + ",".join(p) + "}", lambda p: "[" + ",".join(p) + "]"
    docs += [obj(parts[::-1]), obj(parts + ['"unknown":[1,{"a":null}]']), arr(rows[1] + ["0"])] + [arr(rows[1][:n]) for n in range(len(parts) + 1)]
    for k, (n, _) in enumerate(J.STRUCTS[ty]):
        swap = lambda x: obj(parts[:k] + [f'"{n}":{x}'] + parts[k + 1:])
        docs += [obj(parts[:k] + parts[k + 1:]), obj(parts + [parts[k]])]
        docs += map(swap, ("null", "true", "0", "-1", "1.5", "1e39", "1e400", '"1"', '"Found"', '{"Found":null}', "{}", "[]", "[1]", "[1,2]", "[[1,2]]", "[1,2,3]", "[1,null]"))
    return [d.encode() for d in docs]


def mutations(docs, rng, n):
    """`n` documents, each one of `docs` with one to three bytes changed, dropped, doubled or inserted."""
    out = []
    for _ in range(n):
        d = bytearray(rng.choice(docs))
        for _ in range(rng.choice((1, 1, 1, 2, 3))):
            at = rng.randrange(len(d))
            what = rng.randrange(4)
            if what == 0:
                d[at] = rng.choice(b'{}[]:,"\\ntrue0123456789.eE+-_aM \t\x1f\xc3')
            elif what == 1 and len(d) > 1:
                del d[at]
            elif what == 2:
                d.insert(at, d[at])
            else:
                d.insert(at, rng.choice(b'{}[]:,"\\0123456789.eE+- \n'))
        out.append(bytes(d))
    return out


def random_number(rng):
    """A number's text: any digits, point and exponent, with the short forms of f32s and points close to where they round."""
    if rng.random() < 0.3:
        x = M.from_bits32(rng.getrandbits(32))
        return G.serde_text(x, 32)
    if rng.random() < 0.4:                                   # where an f32 rounds up or down: exactly there, or a digit to either side
        b = rng.randrange(0x7F7FFFFF)
        with localcontext(prec=200):
            t = str(+Decimal((M.from_bits32(b) + M.from_bits32(b + 1)) / 2))
        digits, e, power = t.partition("E")
        digits += "" if "." in digits else ".0"
        return rng.choice((digits, digits[:-1] or "0", digits + "0000000001", digits[:22])).rstrip(".") + e + power
    t = rng.choice(("", "-")) + str(rng.getrandbits(rng.choice((4, 20, 24, 25, 53, 64, 65, 120))))
    if rng.random() < 0.6:
        t += "." + "".join(rng.choice("0123456789") for _ in range(rng.choice((1, 3, 17, 40))))
    if rng.random() < 0.5:
        t += rng.choice("eE") + rng.choice(("", "+", "-")) + str(rng.choice((0, 1, 5, 10, 11, 37, 38, 45, 300)))
    return t


def read_row(m, ty, doc):
    """One document of type `ty`, as the port answers it."""
    fn = f"serde_json::from_str<{ty}>"
    try:
        v, mapped, wider = JR.read(ty, doc)
    except JR.Refused:
        m.row(fn, "A", [G.s(doc)], [G.err("Deserialize")])
        return
    if mapped:
        m.row(fn, "A", [G.s(doc)], [G.err("Deserialize")], "1.x reads it: " + ", ".join(sorted(mapped)))
        return
    m.row(fn, "A", [G.s(doc)], [G.h(v) if ty == "f32" else G.i(v) if ty in J.INTS else G.s(J.text(ty, v, wide=True)[0])],
          "1.x refuses " + ", ".join(sorted(wider)) if wider else "")


def write_rows(m, rng):
    """Values written, those among them that 1.1.0 writes as `null` and cannot read."""
    odd = (math.nan, math.inf, -math.inf, -0.0, 2.0 ** -149, M.from_bits32(0x7F7FFFFF))
    for x in odd + (0.0, 1.5):
        m.row("serde_json::to_string<NavError>", "A", ["E:InvalidCellSize", G.h(x)], [G.s(J.text("NavError", ("InvalidCellSize", [x]))[0])])
    for w, h in ((0, 0), (5, 10), (2 ** 63 - 1, 1)):
        m.row("serde_json::to_string<NavError>", "A", ["E:GridOverflow", G.i(w), G.i(h)], [G.s(J.text("NavError", ("GridOverflow", [w, h]))[0])])
    m.row("serde_json::to_string<NavError>", "A", ["E:EmptyMesh"], [G.s('"EmptyMesh"')])
    for name in J.ENUMS["PathStatus"]:
        for n in (0, 1, 3):
            points = [[rng.choice(odd + (1.0, 2.5)) for _ in range(2)] for _ in range(n)]
            length = rng.choice(odd)
            m.row("serde_json::to_string<PathResult>", "A", [G.e("PathStatus", name), G.h(length), *(G.h(x) for p in points for x in p)],
                  [G.s(J.text("PathResult", [name, points, length])[0])])


def emit():
    JR.self_checks()
    m = G.Module("json")
    rng = random.Random(9009)
    number = lambda: M.from_bits32(rng.getrandbits(31)) if rng.random() < 0.1 else M.f32(rng.choice((rng.uniform(-500, 500), float(rng.randint(-9, 9)), 10.0 ** rng.uniform(-44, 38))))  # noqa: E731
    for doc in [t.encode() for t in NUMBERS] + BLANKS + [random_number(rng).encode() for _ in range(500)]:
        read_row(m, "f32", doc)
    write_rows(m, rng)
    for doc in COUNTS:
        read_row(m, "usize", doc.encode())
    docs = [J.text("Vec<Vec2>", J.sample("Vec<Vec2>", rng, number))[0].encode() for _ in range(12)]
    for doc in docs + ROWS + mutations(docs + ROWS[:3], rng, 150):
        read_row(m, "Vec<Vec2>", doc)
    for ty in ("NavError", "PathStatus"):
        docs = enum_docs(ty)
        for doc in docs + mutations(docs, rng, 150):
            read_row(m, ty, doc)
    docs = request_docs()
    for doc in docs + mutations(docs[:4], rng, 250):
        read_row(m, "PathRequest", doc)
    for ty in ("PathRequest", "PathResult"):
        docs = struct_docs(ty, [J.sample(ty, rng, number) for _ in range(12)])
        for doc in docs + mutations(docs[:12], rng, 150):
            read_row(m, ty, doc)
    return m
