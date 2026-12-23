package samples

import (
	"testing"

	b3 "github.com/dhannyell/box3d-go"
)

// The checksums come from tools/cbench. A different one means that a scene no
// longer does the same work as the reference, so its times say nothing.
func TestCompareScenesMatchTheReference(t *testing.T) {
	want := map[string]struct {
		steps    int
		checksum uint64
	}{
		"large_pyramid": {20, 0xc2d04151ae98acda},
		"many_pyramids": {20, 0x869b60420932d618},
		"joint_grid":    {20, 0x43e6af16802c3955},
		"rain":          {260, 0x3e0a88e9f9605b80}, // replaces a column of ragdolls
		"convex_pile":   {20, 0x0bf8587c5ab28ee3},
		"washer":        {20, 0x33bceee1a4c063c3},
		"mesh_drop":     {20, 0x738ac05037a5db7e},
	}
	for _, scene := range CompareScenes {
		t.Run(scene.Name, func(t *testing.T) {
			def := b3.DefaultWorldDef()
			def.WorkerCount = 0
			def.Capacity = scene.Capacity
			world := b3.CreateWorld(&def)
			defer b3.DestroyWorld(world)
			beforeStep := scene.Build(world)
			for i := range want[scene.Name].steps {
				if beforeStep != nil {
					beforeStep(i)
				}
				world.Step(1.0/60, 4)
			}
			if got := b3.Checksum(world); got != want[scene.Name].checksum {
				t.Errorf("checksum %#x, want %#x", got, want[scene.Name].checksum)
			}
		})
	}
}
