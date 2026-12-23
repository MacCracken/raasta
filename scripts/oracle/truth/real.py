"""Real numbers for the truth gate: MPFR at 256 bits through ctypes, with Python's operators (from falak 2.1.1's truth/real.py).

A Real takes an int, a float (exactly), a Fraction or another Real. Each operation rounds once at PREC bits. `wide` runs a
function inside MPFR's own exponent range: `mpfr_ref` narrows it to binary64's for the whole process.
"""
import contextlib
import ctypes
import ctypes.util
import functools
from fractions import Fraction

_m = ctypes.CDLL(ctypes.util.find_library("mpfr") or "libmpfr.so.6")
_T = ctypes.c_byte * 32
_P = ctypes.c_void_p
PREC = 256


def _f(name, *args, res=ctypes.c_int):
    fn = getattr(_m, name)
    fn.argtypes, fn.restype = args, res
    return fn


_init2 = _f("mpfr_init2", _P, ctypes.c_long, res=None)
_set_d = _f("mpfr_set_d", _P, ctypes.c_double, ctypes.c_int)
_set_str = _f("mpfr_set_str", _P, ctypes.c_char_p, ctypes.c_int, ctypes.c_int)
_set = _f("mpfr_set", _P, _P, ctypes.c_int)
_get_d = _f("mpfr_get_d", _P, ctypes.c_int, res=ctypes.c_double)
_get_str = _f("mpfr_get_str", _P, ctypes.POINTER(ctypes.c_long), ctypes.c_int, ctypes.c_size_t, _P, ctypes.c_int, res=_P)
_free_str = _f("mpfr_free_str", _P, res=None)
_cmp = _f("mpfr_cmp", _P, _P)
_number = _f("mpfr_number_p", _P)
_BIN = {k: _f(f"mpfr_{k}", _P, _P, _P, ctypes.c_int) for k in ("add", "sub", "mul", "div", "atan2")}
_UN = {k: _f(f"mpfr_{k}", _P, _P, ctypes.c_int) for k in ("neg", "abs", "sqrt", "sin", "cos")}
_const_pi = _f("mpfr_const_pi", _P, ctypes.c_int)
_get_emin, _get_emax = _f("mpfr_get_emin", res=ctypes.c_long), _f("mpfr_get_emax", res=ctypes.c_long)
_set_emin, _set_emax = _f("mpfr_set_emin", ctypes.c_long), _f("mpfr_set_emax", ctypes.c_long)
_free = {}                              # precision → numbers no longer used, to be written over


class Real:
    __slots__ = ("v", "pool")

    def __init__(self, x=None):
        self.pool = _free.setdefault(PREC, [])
        if self.pool:
            self.v = self.pool.pop()
        else:
            self.v = _T()
            _init2(self.v, PREC)
        if x is None:
            return
        if isinstance(x, float):
            _set_d(self.v, x, 0)
        elif isinstance(x, Real):
            _set(self.v, x.v, 0)
        elif isinstance(x, int):
            if _set_str(self.v, str(x).encode(), 10, 0):
                raise ValueError(x)
        elif isinstance(x, Fraction):
            n, d = Real(x.numerator), Real(x.denominator)
            _BIN["div"](self.v, n.v, d.v, 0)
        else:
            raise TypeError(type(x))
        if not _number(self.v):
            raise ArithmeticError(f"Real: {x!r}")

    def __del__(self):
        self.pool.append(self.v)

    def __add__(self, o):
        return _bin("add", self, o)

    def __radd__(self, o):
        return _bin("add", o, self)

    def __sub__(self, o):
        return _bin("sub", self, o)

    def __rsub__(self, o):
        return _bin("sub", o, self)

    def __mul__(self, o):
        return _bin("mul", self, o)

    __rmul__ = __mul__

    def __truediv__(self, o):
        return _bin("div", self, o)

    def __rtruediv__(self, o):
        return _bin("div", o, self)

    def __neg__(self):
        return _un("neg", self)

    def __abs__(self):
        return _un("abs", self)

    def _c(self, o):
        if type(o) is not Real:
            o = Real(o)                 # named, so that its limbs outlive the call
        return _cmp(self.v, o.v)

    def __lt__(self, o):
        return self._c(o) < 0

    def __le__(self, o):
        return self._c(o) <= 0

    def __gt__(self, o):
        return self._c(o) > 0

    def __ge__(self, o):
        return self._c(o) >= 0

    def __eq__(self, o):
        return self._c(o) == 0

    __hash__ = None

    def __float__(self):
        return _get_d(self.v, 0)

    def __repr__(self):
        return f"Real({float(self)!r})"


def _done(r, name):
    if not _number(r.v):                # a division by zero, the root of a negative: never carried along in silence
        raise ArithmeticError(f"Real: {name} has no value")
    return r


def _bin(name, a, b):
    if type(a) is not Real:
        a = Real(a)
    if type(b) is not Real:
        b = Real(b)
    r = Real()
    _BIN[name](r.v, a.v, b.v, 0)
    return _done(r, name)


def _un(name, a):
    if type(a) is not Real:
        a = Real(a)
    r = Real()
    _UN[name](r.v, a.v, 0)
    return _done(r, name)


def sqrt(a):
    return _un("sqrt", a)


def sin(a):
    return _un("sin", a)


def cos(a):
    return _un("cos", a)


def atan2(y, x):
    return _bin("atan2", y, x)


def pi():
    r = Real()
    _const_pi(r.v, 0)
    return r


def hypot(x, y):
    x, y = Real(x), Real(y)
    return sqrt(x * x + y * y)


def tiny(bits):
    return Real(Fraction(1, 1 << bits))


def ratio(x):
    """The exact rational a Real holds."""
    e = ctypes.c_long()
    p = _get_str(None, ctypes.byref(e), 16, 0, x.v, 0)
    try:
        text = ctypes.string_at(p).decode()
    finally:
        _free_str(p)
    digits = text.lstrip("-")
    v = int(digits, 16) * Fraction(16) ** (e.value - len(digits))
    return -v if text[0] == "-" else v


@contextlib.contextmanager
def wide_range():
    low, high = _get_emin(), _get_emax()
    _set_emin(-(2 ** 40))
    _set_emax(2 ** 40)
    try:
        yield
    finally:
        _set_emin(low)
        _set_emax(high)


def wide(fn):
    @functools.wraps(fn)
    def call(*args, **kw):
        with wide_range():
            return fn(*args, **kw)
    return call


@contextlib.contextmanager
def at(bits):
    """The same arithmetic at another precision, to show that an answer does not depend on it."""
    global PREC
    old, PREC = PREC, bits
    try:
        yield
    finally:
        PREC = old
