# Security Policy

## Supported Versions

| Version | Supported |
|---------|-----------|
| 2.0.x   | Yes       |
| 1.x (Rust) | No: 1.1.0 is its final release |

## Scope

Raasta is a navigation/pathfinding library that processes geometric data (polygons, grids, positions). Security-relevant concerns include:

- **Denial of service** — pathologically large inputs causing excessive memory/CPU usage. Memory that is refused is an error code, and never ends the program
- **Integer overflow** — grid dimension calculations. Counts and indices below 0, or past what the Rust type held, are refused
- **Stack overflow** — recursive algorithms on large inputs (mitigated: all recursion is iterative)
- **Malformed serialized data** — navmeshes loaded from files or mods. `raasta_nav_mesh_from_bytes` and `raasta_nav_mesh_3d_from_bytes` check every element count against the remaining input before allocating, and the JSON of grids, volumes, heightfields and influence maps is checked for buffer lengths and cell sizes. The fuzzers damage documents and bytes of every type
- **Threads** — `dist/raasta-parallel.cyr` alone starts any. Nobody may change a map while a batch works on it

Raasta does not process untrusted network input, handle authentication, or manage secrets.

## Reporting a Vulnerability

Please report security vulnerabilities privately via GitHub's security advisory feature.

Do not open public issues for security vulnerabilities.
