"""The golden module `logging`: the level that `init` and `init_with_level` take from `RAASTA_LOG` and from their default (D14, ADR 005
row 110). `init`'s default is the port's, warn, where 1.1.0 has info (E28). Class A. Levels are Rust's numbers: 0 off, 1 error, 2 warn, 3 info, 4 debug, 5 trace. tests/logging.tcyr replays it, since the
module is compiled only with `-D RAASTA_LOGGING`. (falak 2.1.1's emit/logging.py, for raasta's name.)
"""
import itertools

import golden as G
from model import logfilter as L

INIT = L.lenient("warn")

WORDS = ["trace", "debug", "info", "warn", "error", "off", "TRACE", "Debug", "iNFO", "0", "1", "2", "3", "4", "5", "05", "0000000000000000000005"]
REFUSED = ["6", "10", "15", "51", "raasta=12", "-1", "-0", "1.0", "99999999999999999999999", "18446744073709551619", "+3", "+", " ", "\t", " debug",
           "debug ", "de bug", "debugg", "deb", "warning", "none", "all", "fatal", "Raasta", "raast", "raastas", "raasta::grid", "raasta::grid=debug",
           "raasta::mesh=off,raasta=debug", "raastas=debug", "other=debug", "debug,other=off", "raasta =debug", "raasta= debug", "raasta=debug ",
           "raasta==debug", "raasta=debug=info", "raasta=6", "raasta=+", "raasta=-1", "raasta=verbose", "=debug", "=", "raasta:debug",
           "raasta[span]=debug", "[span]=debug", "raasta{x}=debug", "debug;info", "debug info", "d\u00e9bug", "\u0631\u0627\u0633\u062a\u06c1=debug",
           "debug,verbose", "verbose,debug", "\x00", "raasta=debug,raasta::voxel=off"]
DEFAULTS = ["info", "debug", "trace", "warn", "off", "", ",", "verbose", "verbose,debug", "raasta=debug", "raasta=debug,trace", "info,raasta", "6", "INFO",
            "4", "raasta=9,warn", "raasta=debug,raasta=9", "warn,9", "9,warn,raasta=off,raasta=x"]


def emit():
    L.self_checks()
    m = G.Module("logging")
    items = WORDS + ["raasta", "raasta="] + ["raasta=" + w for w in WORDS] + ["raasta=+3", "raasta=+5"]
    few = ["", "debug", "error", "off", "raasta", "raasta=warn", "raasta=OFF", "raasta=+3"]
    values = ["", ",", ",,"] + items + [a + "," + b for a, b in itertools.product(few, few)] + [f"info,{a},{b}," for a, b in itertools.product(few, few)]
    for text in dict.fromkeys(values):
        if L.level(text) is None:
            raise ValueError(f"{text!r} should be read")
    for text in REFUSED:
        if L.level(text) is not None:
            raise ValueError(f"{text!r} should be refused")
    m.row("logging::init", "A", [G.NONE], [G.i(INIT)], "unset")
    for text in dict.fromkeys(values + REFUSED):
        lv = L.level(text)
        m.row("logging::init", "A", [G.s(text)], [G.i(INIT if lv is None else lv)], "refused: the default" if lv is None else "")
    for default in dict.fromkeys(DEFAULTS + values + REFUSED):
        m.row("logging::init_with_level", "A", [G.s(default), G.NONE], [G.i(L.lenient(default))], "unset")
    for default, text in itertools.product(DEFAULTS, ["", "debug", "raasta=warn", "other=debug", "6"]):
        lv = L.level(text)
        m.row("logging::init_with_level", "A", [G.s(default), G.s(text)], [G.i(L.lenient(default) if lv is None else lv)], "refused" if lv is None else "")
    return m
