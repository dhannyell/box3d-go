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

AMD Ryzen 7 5800X3D 8-Core Processor, Windows, GCC, Go 1.27, 2026-12-23. The port has the `box3d_simd` tag.

| Scene | Reference, 1 worker | Port, 1 worker | Ratio | Reference, 8 workers | Port, 8 workers | Ratio |
|---|---:|---:|---:|---:|---:|---:|
| `large_pyramid` | 904 ms | 1148 ms | 1.27x | 185 ms | 260 ms | 1.41x |
| `many_pyramids` | 832 ms | 1065 ms | 1.28x | 153 ms | 220 ms | 1.44x |
| `joint_grid` | 1062 ms | 1287 ms | 1.21x | 179 ms | 238 ms | 1.33x |
| `rain` | 1740 ms | 2106 ms | 1.21x | 362 ms | 463 ms | 1.28x |
| `convex_pile` | 5326 ms | 6116 ms | 1.15x | 983 ms | 1144 ms | 1.16x |
| `washer` | 14759 ms | 19254 ms | 1.30x | 2866 ms | 3677 ms | 1.28x |
| `mesh_drop` | 1357 ms | 1696 ms | 1.25x | 258 ms | 337 ms | 1.31x |

| Workers | Port over reference | Reference speedup | Port speedup | Without the tag |
|---:|---:|---:|---:|---:|
| 1 | 1.24x | 1.00x | 1.00x | 2.80x |
| 2 | 1.24x | 1.87x | 1.87x | 2.83x |
| 4 | 1.25x | 3.35x | 3.31x | 2.71x |
| 8 | 1.31x | 5.26x | 4.96x | 2.80x |

The build without the tag has two runs of each side, not four. The reference
uses AVX2 in both comparisons.
