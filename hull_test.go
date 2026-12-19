package b3

import (
	"errors"
	"math"
	"testing"
)

func TestCreateHullExplainsItsFailures(t *testing.T) {
	cube := MakeCubeHull(1).Points()
	nan := float32(math.NaN())

	// Every point of a dense sphere is a vertex, so the faces pass the limit.
	sphere := make([]Vec3, MaxHullVertices)
	for i := range sphere {
		y := 1 - 2*(float64(i)+0.5)/MaxHullVertices
		sin, cos := math.Sincos(2.399963 * float64(i))
		r := math.Sqrt(1 - y*y)
		sphere[i] = Vec3{X: float32(r * cos), Y: float32(y), Z: float32(r * sin)}
	}

	for name, test := range map[string]struct {
		points []Vec3
		want   error
	}{
		"no points":    {nil, ErrDegenerateHull},
		"three points": {cube[:3], ErrDegenerateHull},
		"one face":     {cube[:4], ErrDegenerateHull},
		"a NaN":        {append([]Vec3{{X: nan}}, cube...), ErrDegenerateHull},
		"many faces":   {sphere, ErrHullTooComplex},
		"a cube":       {cube, nil},
	} {
		hull, err := CreateHull(test.points, MaxHullVertices)
		if !errors.Is(err, test.want) || (hull == nil) != (err != nil) {
			t.Errorf("%s: got hull %v and error %v, want error %v", name, hull != nil, err, test.want)
		}
	}

	if hull, err := CreateHull(sphere, 32); err != nil || len(hull.Points()) != 32 {
		t.Errorf("a vertex limit of 32 does not simplify the sphere: %v", err)
	}
}

func TestHullConstructorsRejectInvalidArguments(t *testing.T) {
	for name, create := range map[string]func(){
		"cylinder sides": func() { _, _ = CreateCylinder(1, 1, 0, 2) },
		"cylinder size":  func() { _, _ = CreateCylinder(0, 1, 0, 8) },
		"cone slices":    func() { _, _ = CreateCone(1, 1, 1, 33) },
		"box transform":  func() { MakeTransformedBoxHull(1, 1, 1, Transform{}) },
		"box scale":      func() { ScaleBox(Vec3{X: 1, Y: 1, Z: 1}, TransformIdentity(), Vec3{X: 1, Y: 1, Z: 1}, 0) },
	} {
		func() {
			defer func() {
				if recover() == nil {
					t.Errorf("%s: no panic", name)
				}
			}()
			create()
		}()
	}
}

// A mirrored hull keeps its normals outward and its half-edges linked.
func TestMirroredHullStaysValid(t *testing.T) {
	hull, err := CreateCone(2, 1, 0.5, 8)
	if err != nil {
		t.Fatal(err)
	}
	mirror, err := CloneAndTransformHull(hull, TransformIdentity(), Vec3{X: -1, Y: 1, Z: 1})
	if err != nil {
		t.Fatal(err)
	}

	for i, plane := range mirror.Planes() {
		if planeSeparation(plane, mirror.Center()) >= 0 {
			t.Errorf("face %d points inward", i)
		}
	}
	edges := mirror.Edges()
	for i, edge := range edges {
		if int(edges[edge.Twin].Twin) != i || edges[edge.Next].Origin != edges[edge.Twin].Origin {
			t.Errorf("half-edge %d has broken links: %+v", i, edge)
		}
	}
	for i, vertex := range mirror.Vertices() {
		if int(edges[vertex.Edge].Origin) != i {
			t.Errorf("vertex %d holds an edge of another vertex", i)
		}
	}
}
