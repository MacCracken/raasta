"""The golden module `offmesh`: the registry of off-mesh links, and its documents (offmesh.rs). The searches over links are in `mesh_search`.

A registry is a text, its document. What is done to it is a text of steps with blanks between them: `+` adds a link, whose start, end and
cost are 40 hexadecimal digits, and behind colons its two polygons, 1 when it goes both ways, and the number of its type; `-3` takes a link
out, `*3` enables and `/3` disables one.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model import mesh as model

from . import json as JSON
from .triangulate import HUGE, INF, LEAST, NAN

LAST = 2 ** 32 - 1
TYPES = [*J.ENUMS["LinkType"]]


def value(link):
    """The link's fields in their order. The model has no use for its type, which the scripts here add."""
    return [link.id, list(link.start), list(link.end), link.start_poly, link.end_poly, link.cost, link.both, link.kind, link.enabled]


def document(reg):
    return J.text("OffMeshLinkRegistry", [[value(k) for k in reg.links], reg.next_id])[0]


def add(reg, start, end, a, b, cost, both, kind="Custom"):
    k = reg.add(start, end, a, b, cost, both)
    if k is not None:
        reg.links[-1].kind = kind
    return k


def steps(m, rng):
    """Links added, taken out, enabled and disabled; what is left, what each step gave, the links of the polygons 0 to 5, and which of the
    ids 0 to 9 there are."""
    odd = (NAN, INF, -INF, -1.0, -0.0, 0.0, LEAST, HUGE, -LEAST)
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), rng.uniform(-9, 9), rng.choice(odd))))  # noqa: E731
    ids = lambda: rng.choice((0, 1, 2, 3, 4, 5, 5, LAST))  # noqa: E731
    for case in range(140):
        reg = model.LinkRegistry()
        reg.next_id = rng.choice((0, 0, 0, 0, 3, LAST - 1, LAST))
        for _ in range(rng.choice((0, 0, 1, 4))):
            add(reg, *((M.f32(rng.uniform(-9, 9)), 1.5) for _ in "ab"), ids(), ids(), M.f32(rng.choice((1.0, 0.0, 2.5, INF))), rng.random() < .5, rng.choice(TYPES))
            if rng.random() < .2:
                reg.links[-1].cost = -2.0                       # as only a document can have it
        before, text, gave = document(reg), [], []
        for _ in range(rng.choice((0, 1, 3, 9, 14)) if case else 0):
            way, k = rng.choice("++++--*//"), rng.choice((*range(8), LAST)) if rng.random() < .3 or not reg.links else rng.choice(reg.links).id
            if way == "+":
                start, end, a, b, cost, both, kind = (number(), number()), (number(), number()), ids(), ids(), number(), rng.random() < .5, rng.randrange(len(TYPES))
                text.append("+" + "".join(f"{M.bits32(c):08x}" for c in (*start, *end, cost)) + f":{a}:{b}:{int(both)}:{kind}")
                k = add(reg, start, end, a, b, cost, both, TYPES[kind])
                gave.append("refused" if k is None else str(k))
                continue
            text.append(way + str(k))
            if way == "-":
                gone = reg.remove(k)
                gave.append("none" if gone is None else J.text("OffMeshLink", value(gone))[0])
            else:
                reg.set_enabled(k, way == "*")
        m.row("OffMeshLinkRegistry", "A", [G.s(before), G.s(" ".join(text))], [G.s(document(reg)), G.s(" ".join(gave)), G.s(";".join(",".join(str(k.id) for k in reg.of_poly(i)) for i in range(6))),
                                                                              G.s("".join(str(int(any(k.id == i for k in reg.links))) for i in range(10)))])


def documents(m, rng):
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), .5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    for doc in JSON.enum_docs("LinkType") + JSON.mutations(JSON.enum_docs("LinkType"), rng, 80):
        JSON.read_row(m, "LinkType", doc)
    for text in ("0", "42", str(LAST), str(2 ** 32), "-1", "-0", "1.0", "[1]", "null", '"1"', '{"0":1}', "1e2"):
        JSON.read_row(m, "OffMeshLinkId", text.encode())
    for ty, n in (("OffMeshLinkDesc", 8), ("OffMeshLink", 8), ("OffMeshLinkRegistry", 6)):
        some = [J.sample(ty, rng, number) for _ in range(n)]
        docs = JSON.struct_docs(ty, some)
        docs += [d.replace(b'"cost":' + J.text("f32", v)[0].encode(), b'"cost":' + c) for value in some[:1] if ty != "OffMeshLinkRegistry" for v in [value[[f for f, _ in J.STRUCTS[ty]].index("cost")]]
                 for d in docs[:1] for c in (b"null", b"-3", b"1e39", b"-1e39", b"1e400", b'"1"', b"[null]", b"nul")]
        for doc in docs + JSON.mutations(docs[:n], rng, 150):
            JSON.read_row(m, ty, doc)
    link = '{"id":%s,"start":[1.0,2.0],"end":[3.0,4.0],"start_poly":%s,"end_poly":%s,"cost":1.0,"bidirectional":true,"link_type":"Door","enabled":false}'
    for links, last in (("", 0), ("", LAST), ("", 2 ** 32), ("", -1), (link % (0, 1, 2), 1), (link % (0, 1, 2) + "," + link % (0, 3, 4), 0), (link % (LAST, LAST, LAST), 5), (link % (2 ** 32, 1, 2), 5), (link % (1, -1, 2), 5), (link % (1, 1, "2.0"), 5), ("null", 1), ("[]", 1), (",", 1)):
        JSON.read_row(m, "OffMeshLinkRegistry", f'{{"links":[{links}],"next_id":{last}}}'.encode())


def emit():
    m = G.Module("offmesh")
    steps(m, random.Random(2301))
    documents(m, random.Random(2302))
    return m
