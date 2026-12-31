# A public call that appends to a `RaastaBuf`

**Status:** repaired in 2.1.1, 2026-12-30: `raasta_buf_append(b, src, n, esize, err)`.
**Placement:** 2.1.1.
**Discovered:** 2026-12-29, navigation in kiran (phase 6.4).
**Severity:** Low.
**Affects:** raasta 2.1.0 (tag `2.1.0`), `_raasta_buf_append` in `dist/raasta.cyr`.
**Needed by:** nobody urgently: kiran calls the private one, which a release may rename.

## Summary

raasta gives its lists out as `RaastaBuf`s and takes them back as arguments, such as the path that somebody follows. `raasta_buf_init` and `raasta_buf_drop` are public, but the one call that puts something into a list is private. A game that has a path from elsewhere, from a file or drawn by hand, can't hand it over without that.

## What would do

`raasta_buf_append(b, src, n, esize)` under a public name, with what it answers when there is no memory.
