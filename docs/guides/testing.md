# Testing Guide

## Running Tests

```bash
# All tests (default features)
cargo test

# With parallel feature
cargo test --features parallel

# All features
cargo test --all-features

# Specific module
cargo test grid
cargo test mesh
cargo test rvo
```

## Coverage

```bash
# Check coverage meets 80% threshold
./scripts/coverage-check.sh

# Full coverage report
cargo tarpaulin --all-features
```

## Benchmarks

```bash
# Run all 55 benchmarks with history tracking
./scripts/bench-history.sh

# Run specific benchmark
cargo bench -- grid_astar

# Results saved to bench-history.csv and benchmarks.md
```

## Test Counts

- 709 unit tests (default features)
- 23 additional unit tests behind `parallel` / `soorat-compat`
- 10 integration tests
- 2 doc tests
- **744 total** (all features), 721 with default features

## Regression Tests

Bugs fixed in an audit get a regression test that reproduces the failure
(verified to fail before the fix), grouped at the end of each module's test
block under a `// ---- <version> audit regressions ----` comment. Algorithms
that claim optimality are also cross-checked against a reference search on
seeded random grids (e.g. `jps_matches_astar_on_random_grids`,
`optimal_algorithms_match_reference_on_random_grids`).
