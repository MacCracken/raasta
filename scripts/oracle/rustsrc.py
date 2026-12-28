"""What raasta 1.1.0's Rust text says, by the recorded facts (spec_facts.py): the functional spec (ADR 004).

Files are named relative to the crate's src/ ("grid.rs", "integration/soorat.rs"). Library code excludes `#[cfg(test)] mod tests`. A float literal is
its decimal text without `_` or suffix ("1e-5"); its type says how it rounds (mpfr_ref.from_decimal32 for an f32).
"""
from spec_facts import ask

FILES = ["agent.rs", "batch.rs", "blend.rs", "bridge.rs", "collider_nav.rs", "corridor.rs", "crowd.rs", "debug_draw.rs",
         "dstar.rs", "error.rs", "follow.rs", "formation.rs", "grid.rs", "heightfield.rs", "hpa.rs", "incremental.rs",
         "influence.rs", "integration/mod.rs", "integration/soorat.rs", "lib.rs", "logging.rs", "mesh.rs", "mesh3d.rs",
         "multilayer.rs", "offmesh.rs", "parallel.rs", "path.rs", "query.rs", "region_mesh.rs", "rvo.rs", "smooth.rs",
         "steer.rs", "steer3d.rs", "tiled.rs", "triangulate.rs", "voxel.rs"]


def consts(file):
    """Every `const` of the library code, those inside fns and impls too: (fn or impl type or "", name, visibility, type,
    value, literal texts or None). A float is rounded once at its own width. A constant that is a record has its tokens'
    text as its value."""
    return ask("consts", file)


def fns(file):
    """Every library fn: (impl type, trait, name, visibility, [(parameter, type)], return type, attributes)."""
    return ask("fns", file)


def structs(file):
    """Every struct: (name, visibility, derives, serde attribute, [(field, visibility, type, serde attribute)]). A tuple
    struct's fields are named "0", "1", …"""
    return ask("structs", file)


def enums(file):
    """Every enum: (name, visibility, derives, serde attribute, [(variant, payload, attributes)]) in order. All nine public
    ones are #[non_exhaustive]; one that is not raises."""
    return ask("enums", file)


def reexports():
    """{module: [name]} of lib.rs's `pub use`: with the `pub mod`s, what a consumer can name. A type or fn that is `pub` in a
    private module and not here is not part of the surface."""
    return ask("reexports")


def modules():
    """[(module, visibility, attributes)] of lib.rs's and integration/mod.rs's `mod` items."""
    return ask("modules")


def aliases(file):
    """Every `type` item: (name, visibility, the type)."""
    return ask("aliases", file)


def impls(file):
    """Every trait impl: (trait, type)."""
    return ask("impls", file)


def nested(file):
    """[(fn, kind, name)] of every fn, struct, enum and impl declared inside a library fn. The other readers see their tokens
    as part of that fn's body; an impl's name is its text."""
    return ask("nested", file)


def float_literals(file):
    """{fn: [decimal text]} of every float literal in a library fn's body, in source order (those of a const inside the
    fn too; a top-level const's are in consts)."""
    return ask("float_literals", file)


def signed_literals(file):
    """{fn: [decimal text]}: the same literals in the same order, each with a minus when `-` or `-=` stands right before it. In a
    polynomial or a table that is the coefficient's sign, whether Rust writes `a - 0.1 * t` or `a + -0.1 * t`."""
    return ask("signed_literals", file)


def fn_calls(file):
    """{fn: {callee: count}} of every library fn: the math methods it calls, and the crate's own fns by their last name
    (`new` by its type, as `NavGrid::new`)."""
    return ask("fn_calls", file)


def spans(file):
    """[(fn, level, skipped parameters, [(field, expression)])] of every #[instrument] attribute, behind `cfg_attr` or not.
    tracing's default level is info, and `skip_all` is ["*"]."""
    return ask("spans", file)


def events(file):
    """[(fn, level, message, fields)] of every tracing event: its format string, and the fields before it."""
    return ask("events", file)


def strings(file):
    """{fn: [string literal]} of every string in a library fn: the messages and format strings the port writes byte for byte."""
    return ask("strings", file)


def tests():
    """Every Rust test: (file, name), the unit tests by file, then the integration tests, in source order."""
    return ask("tests")


def test_names_used():
    """{file: {test: names}}: for every Rust test, the library's fn and type names its body mentions, sorted."""
    return ask("test_names_used")


def doc_tests():
    """Every fenced block rustdoc compiles: (file, line, fence info). A block is compiled when its fence says nothing or
    `rust`; 1.1.0's README is not part of the crate's docs, and its two `ignore` blocks are not compiled."""
    return ask("doc_tests")


def benches():
    """Every criterion bench name, in source order."""
    return ask("benches")


def bench_names_used():
    """{bench: names}: the library's fn and type names that a bench's fn mentions, and the bench file's helpers it calls."""
    return ask("bench_names_used")


def examples():
    """The name of every example, sorted."""
    return ask("examples")


def bench_record():
    """{bench: ns} of 1.1.0's last recorded run (bench-history.csv), the Rust column of docs/benchmarks-rust-v-cyrius.md."""
    return ask("bench_record")


def source_sha256():
    """{file: sha256} of the crate's files that the facts were read from; they are at the tag 1.1.0."""
    return ask("source_sha256")
