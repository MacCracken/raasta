"""Reads raasta 1.1.0's Rust text in rust-old/ (the functional spec; ADR 004): never compiled or run.

The text is tokenized and its items parsed; a form a reader does not understand raises, so nothing the spec defines is
skipped silently. Every public reader is a spec fact (spec_facts.py): tools call it and get the recorded answer, and only
`spec_facts.py --check` / `--freeze` read the text.

Files are named relative to rust-old/src ("grid.rs", "integration/soorat.rs"). Library code excludes
`#[cfg(test)] mod tests`. A float literal is kept as its decimal text without `_` or suffix ("1e-5"); its type says how it
rounds (mpfr_ref.from_decimal32 for an f32). The tokenizer and the item parser are falak 2.0.1's scripts/oracle/rustsrc.py
(tara's before it); the readers of typed constants, tuple structs, serde containers, re-exports and spans behind
`cfg_attr` are raasta's.
"""
import functools
import hashlib
import re
from pathlib import Path

import mpfr_ref as M
from spec_facts import RUST, fact

SRC = RUST / "src"

FILES = ["agent.rs", "batch.rs", "blend.rs", "bridge.rs", "collider_nav.rs", "corridor.rs", "crowd.rs", "debug_draw.rs",
         "dstar.rs", "error.rs", "follow.rs", "formation.rs", "grid.rs", "heightfield.rs", "hpa.rs", "incremental.rs",
         "influence.rs", "integration/mod.rs", "integration/soorat.rs", "lib.rs", "logging.rs", "mesh.rs", "mesh3d.rs",
         "multilayer.rs", "offmesh.rs", "parallel.rs", "path.rs", "query.rs", "region_mesh.rs", "rvo.rs", "smooth.rs",
         "steer.rs", "steer3d.rs", "tiled.rs", "triangulate.rs", "voxel.rs"]


def _each_file():
    return [(f,) for f in FILES]


# ── tokens ──────────────────────────────────────────────────────────────────────────────────────────────────────────

_TOKEN = re.compile(r"""
    (?P<space>\s+)
  | (?P<comment>//[^\n]*)
  | (?P<raw>r(?P<hash>\#*)"(?:.|\n)*?"(?P=hash))
  | (?P<str>b?"(?:[^"\\]|\\(?:.|\n))*")
  | (?P<char>b?'(?:[^'\\]|\\(?:u\{[0-9a-fA-F]+\}|x[0-9a-fA-F]{2}|.))')
  | (?P<life>'[A-Za-z_]\w*)
  | (?P<num>0x[0-9a-fA-F_]+(?:[ui](?:8|16|32|64|128|size))?
          |\d[\d_]*(?:\.\d[\d_]*|\.(?![.\w]))?(?:[eE][+-]?\d[\d_]*)?(?:f32|f64|[ui](?:8|16|32|64|128|size))?)
  | (?P<id>[A-Za-z_]\w*)
  | (?P<op>->|=>|::|\.\.=|\.\.|&&|\|\||==|!=|<=|>=|[-+*/%^&|]=|[-+*/%^!&|=<>@.,;:\#$?~(){}\[\]])
""", re.X)


def tokens(text):
    """[(kind, text)], comments and whitespace dropped. `t.0.1` is read as two tuple fields, not a float."""
    out, at = [], 0
    while at < len(text):
        if text.startswith("/*", at):
            raise ValueError(f"a block comment: {text[at:at + 40]!r}")
        m = _TOKEN.match(text, at)
        if not m:
            raise ValueError(f"no token at {text[at:at + 40]!r}")
        kind, tok = "raw" if m["raw"] else m.lastgroup, m.group()
        if kind == "num" and out and out[-1] == ("op", "."):
            tok = re.match(r"\d+", tok).group()
        at += len(tok)
        if kind not in ("space", "comment"):
            out.append((kind, tok))
    return out


_CLOSE = {"(": ")", "[": "]", "{": "}"}


def _skip(toks, k):
    """The index after the bracket group opening at k."""
    stack = []
    while k < len(toks):
        kind, t = toks[k]
        if kind == "op" and t in _CLOSE:
            stack.append(_CLOSE[t])
        elif kind == "op" and t in ")]}":
            if stack.pop() != t:
                raise ValueError("unbalanced brackets")
            if not stack:
                return k + 1
        k += 1
    raise ValueError("unterminated group")


def _split(toks, sep=","):
    """Split at depth 0, with `<` `>` counted as brackets (types and parameters, where they are never comparisons)."""
    out, cur, depth = [], [], 0
    for kind, t in toks:
        if kind == "op":
            depth += t in "([{<"
            depth -= t in ")]}>"
            if t == sep and depth == 0:
                out.append(cur)
                cur = []
                continue
        cur.append((kind, t))
    return out + [cur] if cur else out


def _text(toks):
    """Canonical text: a space only between two words."""
    out = ""
    for kind, t in toks:
        if out and kind in ("id", "num", "life") and re.search(r"\w$", out):
            out += " "
        out += t
    return out


def is_float(num):
    """Whether a number token is a float literal. An integer's suffix is no exponent: `0usize` has an `e`."""
    if num.startswith("0x") or re.search(r"[ui](8|16|32|64|128|size)$", num):
        return False
    return re.search(r"f(32|64)$|[.eE]", num) is not None


def decimal_text(num):
    """A float literal's decimal text: no separators, no suffix, no trailing point."""
    return re.sub(r"f(32|64)$", "", num).replace("_", "").rstrip(".")


# ── items ───────────────────────────────────────────────────────────────────────────────────────────────────────────

@functools.cache
def _file_tokens(path):
    return tuple(tokens((RUST / path).read_text(encoding="utf-8")))


def _items(toks, where, owner="", trait=""):
    """The items of a block as dicts: kind, name, vis, attrs, owner, trait, and head / body token lists."""
    out, k = [], 0
    while k < len(toks):
        attrs = []
        while toks[k] == ("op", "#"):
            j = k + 1 + (toks[k + 1] == ("op", "!"))
            end = _skip(toks, j)
            attrs.append(_text(toks[j + 1:end - 1]))
            k = end
            if k == len(toks):
                return out
        vis = ""
        if toks[k] == ("id", "pub"):
            vis, k = "pub", k + 1
            if toks[k] == ("op", "("):
                end = _skip(toks, k)
                vis, k = "pub" + _text(toks[k:end]), end
        start = k
        while toks[k][1] in ("const", "unsafe", "extern") and toks[k + 1][1] in ("fn", "unsafe", "extern"):
            k += 1
        kw = toks[k][1]
        if kw not in ("const", "static", "fn", "struct", "enum", "impl", "mod", "use", "type"):
            raise ValueError(f"{where}: an item this reader does not parse: {_text(toks[k:k + 8])!r}")
        head = []
        ends = (";", "{") if kw in ("fn", "impl") else (";", "{", "=")     # `-> impl Iterator<Item = T>` has a `=`
        while toks[k][1] not in ends or toks[k][0] != "op":
            if toks[k][1] in ("(", "["):
                end = _skip(toks, k)
                head += toks[k:end]
                k = end
            else:
                head.append(toks[k])
                k += 1
        body = None
        if toks[k][1] == "=":
            end = k
            while toks[end] != ("op", ";"):
                end = _skip(toks, end) if toks[end][1] in _CLOSE else end + 1
            body, k = list(toks[k + 1:end]), end + 1
        elif toks[k][1] == "{" and kw != "use":
            end = _skip(toks, k)
            body, k = list(toks[k + 1:end - 1]), end
        elif kw == "use":
            while toks[k] != ("op", ";"):
                head.append(toks[k])
                k += 1
            k += 1
        else:
            k += 1
        name = "" if kw in ("impl", "use") else head[[t for _, t in head].index(kw) + 1][1]
        item = dict(kind=kw, name=name, vis=vis, attrs=attrs, owner=owner, trait=trait, head=head, body=body,
                    const_fn=kw == "fn" and toks[start][1] == "const")
        if "cfg(test)" in attrs or "cfg(doctest)" in attrs:
            item["kind"] = "tests"
        out.append(item)
        if kw == "impl":
            names = [t for _, t in head[1:]]
            tr, ty = (_text(head[1:names.index("for") + 1]), _text(head[names.index("for") + 2:])) if "for" in names \
                else ("", _text(head[1:]))
            out += _items(body, where, ty, tr)
    return out


@functools.cache
def _lib_items(file):
    return tuple(i for i in _items(_file_tokens(f"src/{file}"), file) if i["kind"] != "tests")


# ── constants ───────────────────────────────────────────────────────────────────────────────────────────────────────

# The named values 1.1.0's constants use, by their path. An f32's is a binary32 held in a float.
STD = {"f32::EPSILON": 2.0 ** -23, "u32::MAX": 2 ** 32 - 1, "usize::MAX": 2 ** 64 - 1}


@functools.cache
def _const_items(file):
    """Every const of the library code: (the fn it is inside or "", name, visibility, type tokens, value tokens)."""
    out = [(i["owner"], i["name"], i["vis"], i["head"][3:], i["body"]) for i in _lib_items(file) if i["kind"] == "const"]
    for owner, body in _bodies(file):
        k = 0
        while k < len(body):
            if body[k] == ("id", "const") and body[k + 2] == ("op", ":"):
                eq = k + 3
                while body[eq] != ("op", "="):
                    eq = _skip(body, eq) if body[eq][1] in _CLOSE else eq + 1
                end = eq + 1
                while body[end] != ("op", ";"):
                    end = _skip(body, end) if body[end][1] in _CLOSE else end + 1
                out.append((owner, body[k + 1][1], "", body[k + 3:eq], body[eq + 1:end]))
                k = end
            k += 1
    return tuple(out)


def _float(num, f32):
    """A float literal's value at its suffix's width, or without one at its constant's."""
    f32 = not num.endswith("f64") and (num.endswith("f32") or f32)
    return (M.from_decimal32 if f32 else M.from_decimal)(decimal_text(num))


def _eval(toks, file, f32=False):
    """A constant expression's value: float literals rounded at their own width, integers, `|`, a minus, arrays and tuples
    as lists. 1.1.0 has no arithmetic in a constant, and any other form raises."""
    pos = 0

    def peek():
        return toks[pos][1] if pos < len(toks) else None

    def take(want=None):
        nonlocal pos
        kind, t = toks[pos]
        if want and t != want:
            raise ValueError(f"{file}: expected {want!r}, got {t!r} in {_text(toks)!r}")
        pos += 1
        return kind, t

    def expr():
        x = unary()
        while peek() == "|":
            take()
            y = unary()
            if type(x) is not int or type(y) is not int:
                raise ValueError(f"{file}: `|` of no integers in {_text(toks)!r}")
            x |= y
        return x

    def unary():
        if peek() == "-":
            take()
            return -unary()
        return atom()

    def listed(close):
        out = []
        while peek() != close:
            out.append(expr())
            if peek() != close:
                take(",")
        take(close)
        return out

    def atom():
        kind, t = take()
        if kind == "num":
            return _float(t, f32) if is_float(t) else int(t.replace("_", ""), 0)
        if t == "(":
            out = listed(")")
            return out[0] if len(out) == 1 else out        # (x) or a tuple; no one-element tuple occurs
        if t == "[":
            return listed("]")
        if kind != "id":
            raise ValueError(f"{file}: {t!r} in {_text(toks)!r}")
        path = [t]
        while peek() == "::":
            take()
            path.append(take()[1])
        if "::".join(path) in STD:
            return STD["::".join(path)]
        if len(path) != 1:
            raise ValueError(f"{file}: the path {'::'.join(path)}")
        hits = [c for c in _const_items(file) if c[1] == path[0]]
        if len(hits) != 1:
            raise ValueError(f"{file}: {len(hits)} consts named {path[0]}")
        return _eval(tuple(hits[0][4]), file, "f32" in _text(hits[0][3]))

    x = expr()
    if pos != len(toks):
        raise ValueError(f"{file}: trailing tokens in {_text(toks)!r}")
    return x


def _flat(x):
    return [z for y in x for z in _flat(y)] if isinstance(x, list) else [x]


def _literal_texts(toks):
    """The signed decimal texts of a float literal, or of an array of them (nested tuples flattened), in order; or None for
    any other expression."""
    if toks[0][1] in "([" and _skip(toks, 0) == len(toks):
        out = []
        for part in _split(toks[1:-1]):
            got = _literal_texts(part)
            if got is None:
                return None
            out += got
        return out
    sign = toks[0][1] == "-"
    rest = toks[sign:]
    if len(rest) != 1 or rest[0][0] != "num" or not is_float(rest[0][1]):
        return None
    return ["-" * sign + decimal_text(rest[0][1])]


@fact(_each_file)
def consts(file):
    """Every `const` of the library code, those inside fns and impls too: (fn or impl type or "", name, visibility, type,
    value, literal texts or None). A float is rounded once at its own width. A constant that is a record has its tokens'
    text as its value."""
    out = []
    for owner, name, vis, ty, body in _const_items(file):
        ty = _text(ty)
        if ty == "Self":
            out.append((owner, name, vis, ty, _text(body), None))
            continue
        f32 = "f32" in ty
        value = _eval(tuple(body), file, f32)
        m = re.fullmatch(r"\[(?:\w+|\(.*\));(\d+)\]", ty)
        if isinstance(value, list) != bool(m) or m and len(value) != int(m.group(1)):
            raise ValueError(f"{file}: {name}: {ty} = {value!r}")
        texts = _literal_texts(body)
        read = M.from_decimal32 if f32 else M.from_decimal
        if texts is not None and [M.bits(read(x)) for x in texts] != [M.bits(x) for x in _flat(value)]:
            raise ValueError(f"{file}: {name}: two readings of its literals differ")
        out.append((owner, name, vis, ty, value, texts))
    if any(i["kind"] == "static" for i in _lib_items(file)):
        raise ValueError(f"{file}: a static item")
    return out


# ── the surface ─────────────────────────────────────────────────────────────────────────────────────────────────────

def _derives(item):
    return [d for a in item["attrs"] if a.startswith("derive(") for d in a[7:-1].split(",") if d]


def _members(body):
    """A struct body's or enum body's members as (attributes, tokens)."""
    out = []
    for part in _split(body):
        attrs, k = [], 0
        while k < len(part) and part[k] == ("op", "#"):
            end = _skip(part, k + 1)
            attrs.append(_text(part[k + 2:end - 1]))
            k = end
        if part[k:]:
            out.append((attrs, part[k:]))
    return out


@fact(_each_file)
def fns(file):
    """Every library fn: (impl type, trait, name, visibility, [(parameter, type)], return type, attributes)."""
    out = []
    for i in _lib_items(file):
        if i["kind"] != "fn":
            continue
        head = i["head"]
        k = next(n for n, t in enumerate(head) if t == ("op", "("))
        end = _skip(head, k)
        params = []
        for p in _split(head[k + 1:end - 1]):
            t = _text(p)
            if ":" not in t or t.startswith("&"):
                params.append(("self", t))
            else:
                c = [x for _, x in p].index(":")
                params.append((_text(p[:c]), _text(p[c + 1:])))
        ret = _text(head[end + 1:]) if len(head) > end else ""
        out.append((i["owner"], i["trait"], i["name"], i["vis"], params, ret, i["attrs"]))
    return out


def _serde(attrs):
    """A serde attribute's text without its wrapper ("try_from=\"NavGridData\""), or ""; two raise."""
    got = [a[6:-1] for a in attrs if a.startswith("serde(")]
    if len(got) > 1:
        raise ValueError(f"two serde attributes: {got}")
    return got[0] if got else ""


@fact(_each_file)
def structs(file):
    """Every struct: (name, visibility, derives, serde attribute, [(field, visibility, type, serde attribute)]). A tuple
    struct's fields are named "0", "1", …"""
    out = []
    for i in _lib_items(file):
        if i["kind"] != "struct":
            continue
        fields, named = [], i["body"] is not None
        if not named:
            k = next((n for n, x in enumerate(i["head"]) if x == ("op", "(")), None)
            if k is None:
                raise ValueError(f"{file}: {i['name']}: a unit struct")
        for n, (attrs, toks) in enumerate(_members(i["body"] if named else i["head"][k + 1:_skip(i["head"], k) - 1])):
            vis = ""
            if toks[0][1] == "pub":
                end = _skip(toks, 1) if toks[1][1] == "(" else 1
                vis, toks = _text(toks[:end]), toks[end:]
            if named and toks[1][1] != ":":
                raise ValueError(f"{file}: {i['name']}: field {_text(toks)!r}")
            fields.append((toks[0][1], vis, _text(toks[2:]), _serde(attrs)) if named else (str(n), vis, _text(toks), _serde(attrs)))
        out.append((i["name"], i["vis"], _derives(i), _serde(i["attrs"]), fields))
    return out


@fact(_each_file)
def enums(file):
    """Every enum: (name, visibility, derives, serde attribute, [(variant, payload, attributes)]) in order. All nine public
    ones are #[non_exhaustive]; one that is not raises."""
    out = []
    for i in _lib_items(file):
        if i["kind"] != "enum":
            continue
        variants = []
        for attrs, toks in _members(i["body"]):
            payload = _text(toks[1:])          # "(String)", "{fraction:f64}" or ""
            if toks[0][0] != "id" or (payload and payload[0] not in "({"):
                raise ValueError(f"{file}: {i['name']}: variant {_text(toks)!r}")
            variants.append((toks[0][1], payload, attrs))
        if i["vis"] == "pub" and "non_exhaustive" not in i["attrs"]:
            raise ValueError(f"{file}: {i['name']} is public and exhaustive")
        out.append((i["name"], i["vis"], _derives(i), _serde(i["attrs"]), variants))
    return out


@fact()
def reexports():
    """{module: [name]} of lib.rs's `pub use`: with the `pub mod`s, what a consumer can name. A type or fn that is `pub` in a
    private module and not here is not part of the surface."""
    out = {}
    for i in _lib_items("lib.rs"):
        if i["kind"] == "use" and i["vis"] == "pub":
            m = re.fullmatch(r"use (\w+)::(?:(\w+)|\{([\w,]+)\})", _text(i["head"]))
            if not m or m[1] in out:
                raise ValueError(f"lib.rs: {_text(i['head'])!r}")
            out[m[1]] = [m[2]] if m[2] else [n for n in m[3].split(",") if n]
    return out


@fact()
def modules():
    """[(module, visibility, attributes)] of lib.rs's and integration/mod.rs's `mod` items."""
    return [(p + i["name"], i["vis"], i["attrs"]) for f, p in (("lib.rs", ""), ("integration/mod.rs", "integration/"))
            for i in _lib_items(f) if i["kind"] == "mod"]


@fact(_each_file)
def aliases(file):
    """Every `type` item: (name, visibility, the type)."""
    return [(i["name"], i["vis"], _text(i["body"])) for i in _lib_items(file) if i["kind"] == "type"]


@fact(_each_file)
def impls(file):
    """Every trait impl: (trait, type)."""
    return [(i["trait"], i["owner"]) for i in _lib_items(file) if i["kind"] == "fn" and i["trait"]]


# ── inside the bodies ───────────────────────────────────────────────────────────────────────────────────────────────

def _bodies(file):
    """(owner, body tokens) of every library fn, the owner as `Type::name` or `name`."""
    for i in _lib_items(file):
        if i["kind"] == "fn":
            ty = i["owner"] if not i["trait"] else f"<{i['owner']} as {i['trait']}>"
            yield (f"{ty}::" if ty else "") + i["name"], i["body"]


@fact(_each_file)
def nested(file):
    """[(fn, kind, name)] of every fn, struct, enum and impl declared inside a library fn. The other readers see their tokens
    as part of that fn's body; an impl's name is its text."""
    out = []
    for owner, body in _bodies(file):
        for k in range(len(body) - 1):
            starts = k == 0 or body[k - 1][1] in ("{", "}", ";", "]", "pub")
            if starts and body[k][0] == "id" and body[k][1] in ("fn", "struct", "enum", "trait", "impl", "mod", "static"):
                end = k + 1
                while body[end][1] != "{" and body[end][1] != ";":
                    end += 1
                out.append((owner, body[k][1], _text(body[k + 1:end]) if body[k][1] == "impl" else body[k + 1][1]))
    return out


@fact(_each_file)
def float_literals(file):
    """{fn: [decimal text]} of every float literal in a library fn's body, in source order (those of a const inside the
    fn too; a top-level const's are in consts)."""
    out = {}
    for owner, body in _bodies(file):
        lits = [decimal_text(t) for kind, t in body if kind == "num" and is_float(t)]
        if lits:
            if owner in out:
                raise ValueError(f"{file}: fn {owner} twice")
            out[owner] = lits
    return out


@fact(_each_file)
def signed_literals(file):
    """{fn: [decimal text]}: the same literals in the same order, each with a minus when `-` or `-=` stands right before it. In a
    polynomial or a table that is the coefficient's sign, whether Rust writes `a - 0.1 * t` or `a + -0.1 * t`."""
    out = {}
    for owner, body in _bodies(file):
        lits = [("-" if k and body[k - 1][1] in ("-", "-=") else "") + decimal_text(t)
                for k, (kind, t) in enumerate(body) if kind == "num" and is_float(t)]
        if lits:
            out[owner] = lits
    return out


MATH = ("sin", "cos", "sin_cos", "tan", "asin", "acos", "atan", "atan2", "sinh", "cosh", "tanh", "asinh", "atanh", "exp",
        "exp2", "ln", "log2", "log10", "cbrt", "hypot", "powf", "powi", "sqrt", "mul_add", "abs", "floor", "ceil", "round", "trunc",
        "fract", "rem_euclid", "copysign", "signum", "to_radians", "to_degrees", "max", "min", "clamp", "total_cmp",
        "partial_cmp", "is_nan", "is_finite", "to_bits",
        # glam's, on hisab's Vec2 and Vec3
        "length", "length_squared", "distance", "distance_squared", "dot", "perp_dot", "cross", "perp", "normalize",
        "normalize_or_zero", "try_normalize", "lerp", "clamp_length_max", "angle_between")


@fact(_each_file)
def fn_calls(file):
    """{fn: {callee: count}} of every library fn: the math methods it calls, and the crate's own fns by their last name
    (`new` by its type, as `NavGrid::new`)."""
    own = {i["name"] for f in FILES for i in _lib_items(f) if i["kind"] == "fn"} - {"new", "default", "fmt"}
    news = {i["owner"] for f in FILES for i in _lib_items(f) if i["kind"] == "fn" and i["name"] == "new"}
    out = {}
    for owner, body in _bodies(file):
        n = out.setdefault(owner, {})
        for k in range(len(body) - 1):
            if body[k][0] != "id" or body[k + 1][1] not in ("(", "::"):
                continue
            before = body[k - 1] if k else None
            name, method = body[k][1], before == ("op", ".")
            if body[k + 1][1] == "::":                       # a turbofish call: add_acceleration::<true>(
                if body[k + 2][1] != "<" or name not in own:
                    continue
            elif name == "new" and before == ("op", "::"):
                if body[k - 2][1] not in news:
                    continue
                name = f"{body[k - 2][1]}::new"
            elif not (name in own and not (method and name in MATH) or method and name in MATH):
                continue
            n[name] = n.get(name, 0) + 1
    return {o: dict(sorted(n.items())) for o, n in out.items()}


_LOGGING = 'cfg_attr(feature="logging",'


@fact(_each_file)
def spans(file):
    """[(fn, level, skipped parameters, [(field, expression)])] of every #[instrument] attribute, behind `cfg_attr` or not.
    tracing's default level is info, and `skip_all` is ["*"]."""
    out = []
    for i in _lib_items(file):
        for a in i["attrs"] if i["kind"] == "fn" else ():
            if a.startswith(_LOGGING):
                a = a[len(_LOGGING):-1]
            a = a.removeprefix("tracing::")
            if not a.startswith("instrument"):
                if "instrument" in a:
                    raise ValueError(f"{file}: {i['name']}: {a}")
                continue
            level, skip, fields = "info", [], []
            for arg in _split(tokens(a)[2:-1]):
                t = _text(arg)
                if m := re.fullmatch(r'level="(\w+)"', t):
                    level = m[1]
                elif t == "skip_all":
                    skip = ["*"]
                elif m := re.fullmatch(r"skip\(([\w,]+)\)", t):
                    skip = m[1].split(",")
                elif t.startswith("fields("):
                    fields = [tuple(_text(f).split("=", 1)) for f in _split(arg[2:-1])]
                else:
                    raise ValueError(f"{file}: {i['name']}: {t}")
            out.append((f"{i['owner']}::{i['name']}" if i["owner"] else i["name"], level, skip, fields))
    return out


def _plain(lit, file):
    """A string literal's value: escapes and line continuations resolved as rustc does."""
    s = re.sub(r"\\\n\s*", "", lit[1:-1])
    if re.search(r"\\[^n\"\\]", s):
        raise ValueError(f"{file}: an escape in {lit}")
    return s.replace('\\"', '"').replace("\\n", "\n").replace("\\\\", "\\")


@fact(_each_file)
def events(file):
    """[(fn, level, message, fields)] of every tracing event: its format string, and the fields before it."""
    out = []
    for owner, body in _bodies(file):
        for k in range(len(body) - 4):
            if body[k + 1] == ("op", "!") and body[k][1] in ("error", "warn", "info", "debug", "trace"):
                args = _split(body[k + 3:_skip(body, k + 2) - 1])
                msgs = [n for n, a in enumerate(args) if len(a) == 1 and a[0][0] == "str"]
                if len(msgs) != 1:
                    raise ValueError(f"{file}: {owner}: an event with {len(msgs)} messages")
                out.append((owner, body[k][1], _plain(args[msgs[0]][0][1], file), [_text(a) for a in args[:msgs[0]]]))
    return out


@fact(_each_file)
def strings(file):
    """{fn: [string literal]} of every string in a library fn: the messages and format strings the port writes byte for byte."""
    out = {}
    for owner, body in _bodies(file):
        got = [_plain(t, file) for kind, t in body if kind == "str"]
        if got:
            out.setdefault(owner, []).extend(got)
    return out


# ── tests, benches and the text's identity ──────────────────────────────────────────────────────────────────────────

@fact()
def tests():
    """Every Rust test: (file, name), the unit tests by file, then the integration tests, in source order."""
    out = []
    for file in [f"src/{f}" for f in FILES] + sorted(str(p.relative_to(RUST)) for p in (RUST / "tests").glob("*.rs")):
        toks = _file_tokens(file)
        for k in range(len(toks) - 5):
            if [t for _, t in toks[k:k + 4]] == ["#", "[", "test", "]"]:
                at = k + 4
                while toks[at] == ("op", "#"):                     # another attribute, such as #[allow(…)]
                    at = _skip(toks, at + 1)
                if toks[at] != ("id", "fn"):
                    raise ValueError(f"{file}: #[test] on {_text(toks[at:at + 4])!r}")
                out.append((file, toks[at + 1][1]))
    if len(set(out)) != len(out):
        raise ValueError("two tests of one name in a file")
    return out


@fact()
def test_names_used():
    """{file: {test: names}}: for every Rust test, the library's fn and type names its body mentions, sorted."""
    known = {i["name"] for f in FILES for i in _lib_items(f) if i["kind"] in ("fn", "struct", "enum")} - {"new", "default"}
    out = {}
    for file, test in tests.live():
        toks = _file_tokens(file)
        k = next(k for k in range(len(toks) - 1) if toks[k] == ("id", "fn") and toks[k + 1] == ("id", test))
        while toks[k] != ("op", "{"):
            k += 1
        body = toks[k:_skip(toks, k)]
        out.setdefault(file, {})[test] = sorted({t for kind, t in body if kind == "id" and t in known})
    return out


@fact()
def doc_tests():
    """Every fenced block rustdoc compiles: (file, line, fence info). A block is compiled when its fence says nothing or
    `rust`; 1.1.0's README is not part of the crate's docs, and its two `ignore` blocks are not compiled."""
    out = []
    for f in [f"src/{f}" for f in FILES]:
        fence = False
        for n, line in enumerate((RUST / f).read_text(encoding="utf-8").splitlines(), 1):
            m = re.match(r"\s*//[/!]\s*```(.*)$", line)
            if m:
                if not fence and m.group(1).strip() in ("", "rust"):
                    out.append((f, n, m.group(1).strip()))
                fence = not fence
        if fence:
            raise ValueError(f"{f}: an unterminated doc fence")
    return out


@fact()
def benches():
    """Every criterion bench name, in source order."""
    text = (RUST / "benches" / "benchmarks.rs").read_text(encoding="utf-8")
    return re.findall(r'bench_function\(\s*"([^"]+)"', text)


@fact()
def bench_names_used():
    """{bench: names}: the library's fn and type names that a bench's fn mentions, and the bench file's helpers it calls."""
    known = {i["name"] for f in FILES for i in _lib_items(f) if i["kind"] in ("fn", "struct", "enum")} - {"new", "default"}
    toks = _file_tokens("benches/benchmarks.rs")
    end = next(k for k in range(len(toks)) if toks[k:k + 2] == (("id", "criterion_group"), ("op", "!")))
    fns = {i["name"]: i["body"] for i in _items(toks[:end], "benchmarks.rs") if i["kind"] == "fn"}

    def ids(name, seen):
        used = {t for kind, t in fns[name] if kind == "id"}
        for helper in used & fns.keys() - seen:
            used |= ids(helper, seen | {name})
        return used
    out = {}
    for name, body in fns.items():
        for k in range(len(body) - 2):
            if body[k] == ("id", "bench_function") and body[k + 2][0] == "str":
                out[body[k + 2][1].strip('"')] = sorted(ids(name, set()) & known)
    if list(out) != benches.live():
        raise ValueError("a bench is named outside a fn, or twice")
    return out


@fact()
def examples():
    """The name of every example, sorted."""
    return sorted(p.stem for p in (RUST / "examples").glob("*.rs"))


@fact()
def bench_record():
    """{bench: ns} of 1.1.0's last recorded run (bench-history.csv), the Rust column of docs/benchmarks-rust-v-cyrius.md."""
    rows = [x.split(",") for x in (RUST / "bench-history.csv").read_text(encoding="utf-8").splitlines()[1:]]
    return {r[3]: r[4] for r in rows if r[0] == rows[-1][0]}


@fact()
def source_sha256():
    """sha256 of every file of the spec the tools read: rust-old/ is frozen, and an edit to it fails --check."""
    if sorted(FILES) != sorted(str(p.relative_to(SRC)) for p in SRC.rglob("*.rs")):
        raise ValueError("FILES is not the list of src/")
    paths = [p for d in ("src", "tests", "benches", "examples") for p in (RUST / d).rglob("*.rs")]
    paths += [RUST / n for n in ("Cargo.toml", "Cargo.lock", "README.md", "bench-history.csv", "docs/guides/usage.md", "docs/guides/testing.md")]
    return {str(p.relative_to(RUST)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}
