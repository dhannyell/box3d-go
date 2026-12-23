# Comparison with Box3D

`main.c` runs the benchmark scenes of the Box3D reference. `samples/cmd/compare`
runs the same scenes with the port, takes turns between the two programs, and
prints the tables of the README.

Both sides must end with the same checksum of all bodies. If they do not, the
command stops, because then they did not do the same work.

## Run

Run these commands from the root of the repository. They need GCC and the local
branch of the pinned reference, as in
[the conformance traces](../conformance/README.md).

```sh
mkdir -p build/box3d-bench
git archive reference/box3d-804557e include src shared | tar -x -C build/box3d-bench
R=build/box3d-bench
gcc -O3 -DNDEBUG -std=gnu17 -ffp-contract=off \
  -I $R/include -I $R/src -I $R/shared tools/cbench/main.c \
  $R/shared/{benchmarks,human,mesh_drop,sat_benchmark,utils}.c \
  $R/src/*.c -lm -o build/cbench
```

The reference uses AVX2 when the CPU has it. For a comparison with the same
vector width, build the port with the `box3d_simd` tag and Go 1.27:

```sh
cd samples
GOEXPERIMENT=simd go run -tags box3d_simd ./cmd/compare -reference ../build/cbench
```

Without the tag, the command measures the default build. Close other programs
first. The options `-workers`, `-runs`, `-scenes` and `-steps` make it shorter.

## What it measures

- The scenes, their sizes and their step counts are those of the benchmark
  application of Box3D.
- The clock starts after the first step, because that step makes all the
  contacts. The time includes the work between steps, such as new ragdolls.
- The fastest of four runs counts.
- The means over the scenes are geometric means.
- The speedup of a side is against its own time with one worker. The efficiency
  is the speedup divided by the number of workers.

`TestCompareScenesMatchTheReference` keeps the scenes of the port equal to the
reference. After a change of the reference, take the new checksums from
`build/cbench <scene> <workers> <steps>`.

## Results

AMD Ryzen 7 5800X3D 8-Core Processor, Windows, GCC, Go 1.27, 2026-12-22. The port has the `box3d_simd` tag.

| Scene | Reference, 1 worker | Port, 1 worker | Ratio | Reference, 8 workers | Port, 8 workers | Ratio |
|---|---:|---:|---:|---:|---:|---:|
| `large_pyramid` | 907 ms | 1642 ms | 1.81x | 189 ms | 350 ms | 1.85x |
| `many_pyramids` | 824 ms | 1506 ms | 1.83x | 141 ms | 290 ms | 2.06x |
| `joint_grid` | 1076 ms | 1360 ms | 1.26x | 176 ms | 251 ms | 1.43x |
| `rain` | 1898 ms | 2658 ms | 1.40x | 401 ms | 582 ms | 1.45x |
| `convex_pile` | 5477 ms | 10191 ms | 1.86x | 990 ms | 1872 ms | 1.89x |
| `washer` | 14945 ms | 24528 ms | 1.64x | 2861 ms | 4627 ms | 1.62x |
| `mesh_drop` | 1337 ms | 2346 ms | 1.75x | 256 ms | 522 ms | 2.04x |

| Workers | Port over reference | Reference speedup | Port speedup | Without the tag |
|---:|---:|---:|---:|---:|
| 1 | 1.64x | 1.00x | 1.00x | 3.01x |
| 2 | 1.62x | 1.87x | 1.89x | 3.00x |
| 4 | 1.62x | 3.35x | 3.38x | 2.92x |
| 8 | 1.74x | 5.33x | 5.00x | 3.02x |

The build without the tag has two runs of each side, not four. The reference
uses AVX2 in both comparisons.
