# RoutingKit Benchmark

This benchmark is now a standalone C++ project under `benches/routingkit/`.
It does not modify the root `Cargo.toml` and does not depend on the root Rust build at runtime.

## Layout

- `src/routingkit_cch_bench.cpp`: benchmark driver
- `vendor/include/routingkit/`: minimal RoutingKit headers kept for this benchmark
- `vendor/src/`: minimal RoutingKit source subset kept for this benchmark
- `vendor/metis/`: bundled `metis.h` and `metis.lib` used for order computation

The benchmark uses `METIS_NodeND` for ordering so initialization includes:

- METIS ordering
- RoutingKit CCH construction
- first customization

## Build

```powershell
.\benches\routingkit\build.ps1
```

## Run

```powershell
.\benches\routingkit\build\routingkit_cch_bench.exe `
  --gr tests\data\cch\USA-road-t.COL.gr `
  --co tests\data\cch\USA-road-d.COL.co
```

## Options

```text
--query-runs <n>
--path-runs <n>
--customize-runs <n>
--partial-runs <n>
--source <node_id>
--target <node_id>
--random-query-count <n>
--random-seed <n>
--threads <n>
--filter-always-inf-arcs
--skip-parallel-customize
--skip-partial-customize
```

## Reported metrics

The benchmark prints individual timings and `RESULT ...` lines for easier comparison.
The main initialization metric is:

- `initialization_us = metis_order_us + cch_build_us + customize_us`
