# Security Policy

## Supported Versions

| Version | Supported |
|---------|-----------|
| 2.1.x   | Yes       |
| 2.0.x   | No: 2.1.0 has all of it, with the same bits |
| 1.x (Rust) | No: 1.1.0 is its final release |

## Scope

Raasta is a navigation/pathfinding library that processes geometric data (polygons, grids, positions). Security-relevant concerns include:

- **Denial of service** — pathologically large inputs causing excessive memory/CPU usage. Memory that is refused is an error code, and never ends the program. Some functions take time that grows faster than their input, such as baking an outline of thousands of corners: limit the size of what you load from others
- **Integer overflow** — grid dimension calculations. Counts and indices below 0, or past what the Rust type held, are refused
- **Stack overflow** — recursive algorithms on large inputs (mitigated: no function of raasta calls itself, and a document that is nested more than 128 levels deep is refused)
- **Malformed serialized data** — navmeshes loaded from files or mods. `raasta_nav_mesh_from_bytes` and `raasta_nav_mesh_3d_from_bytes` check every element count against the remaining input before allocating, and the JSON of grids, volumes, heightfields and influence maps is checked for buffer lengths and cell sizes, that of tiled meshes for the size of a tile. What is refused leaves the record as it was. The fuzzers damage documents of every type that has a `_from_json`, and the bytes of both meshes. What is read can still be a bad map: there is no checksum, so a changed number is mostly not noticed, and polygons that are not convex, and neighbours that are not there, are taken as they come, and no path leads over a neighbour that is not there
- **Threads** — `dist/raasta-parallel.cyr` alone starts any. Nobody may change a map while a batch works on it. With `-D RAASTA_LOGGING` call raasta from one thread at a time: the log's spans are kept in one stack for the whole process

Raasta does not process untrusted network input, handle authentication, or manage secrets.

## Reporting a Vulnerability

Please report security vulnerabilities privately via GitHub's security advisory feature.

Do not open public issues for security vulnerabilities.
