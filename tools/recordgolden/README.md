# Golden records

`main.c` runs one scene with the Box3D reference and writes the records of its
recording. `TestRecordingMatchesTheReference` runs the same scene with the port
and compares every byte.

The scene is in `scene.inl` for C and in `recording_scene_test.go` for Go. Change
both files together. It makes at least one call for every record.

## Regenerate

Export the pinned reference as in [the conformance traces](../conformance/README.md).
Then run this from the root of the repository:

```sh
gcc -O2 -DNDEBUG -std=gnu17 -ffp-contract=off -fno-fast-math \
  -I build/box3d/include -I build/box3d/src \
  tools/recordgolden/main.c build/box3d/src/*.c -lm -o build/recordgolden
./build/recordgolden testdata/recording/records.bin
```

Build it once without `-DNDEBUG` after a change of the scene. The asserts of the
reference find a value that is not valid.

The file has only the records: no header, snapshot or geometry.
