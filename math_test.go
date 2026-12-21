package b3

import (
	"go/ast"
	"go/build"
	"go/importer"
	"go/parser"
	"go/token"
	"go/types"
	"math"
	"path/filepath"
	"runtime"
	"strings"
	"testing"
)

// The inline cases of UnwindAngle must give the bits of the remainder, up to
// and around the angles where they hand over.
func TestUnwindAngleMatchesRemainder(t *testing.T) {
	check := func(a float32) {
		want := float32(math.Remainder(float64(a), float64(tau)))
		if got := UnwindAngle(a); !sameBits(got, want) {
			t.Errorf("UnwindAngle(%v) = %v, want %v", a, got, want)
		}
	}
	for k := -5; k <= 5; k++ {
		edge := float32(float64(k) * float64(Pi))
		check(edge)
		below, above := edge, edge
		for range 4 {
			below = math.Nextafter32(below, float32(math.Inf(-1)))
			above = math.Nextafter32(above, float32(math.Inf(1)))
			check(below)
			check(above)
		}
	}
	check(float32(math.Copysign(0, -1)))
	check(1e6)
	check(float32(math.Inf(1)))
}

func TestConstantsMatchTheReference(t *testing.T) {
	// Each expression is the one of constants.h, in float32.
	var slop, pi float32 = 0.005, 3.14159265359
	for name, c := range map[string]struct {
		got, want float32
	}{
		"Huge":                   {Huge, 1.0e5},
		"LinearSlop":             {LinearSlop, slop},
		"MinCapsuleLength":       {MinCapsuleLength, slop},
		"OverlapSlop":            {OverlapSlop, 0.1 * slop},
		"MaxRotation":            {MaxRotation, 0.25 * pi},
		"SpeculativeDistance":    {SpeculativeDistance, 4 * slop},
		"MeshRestOffset":         {MeshRestOffset, slop},
		"ContactRecycleDistance": {ContactRecycleDistance, 10 * slop},
		"MaxAABBMargin":          {MaxAABBMargin, 0.05},
		"TimeToSleep":            {TimeToSleep, 0.5},
		"MinScale":               {MinScale, 0.01},
	} {
		if c.got != c.want {
			t.Errorf("%s = %v, want %v", name, c.got, c.want)
		}
	}
}

func TestRotationConstructorsRejectLongVectors(t *testing.T) {
	long := Vec3{X: 2}
	for name, call := range map[string]func(){
		"axis": func() { MakeQuatFromAxisAngle(long, 1) },
		"from": func() { ComputeQuatBetweenUnitVectors(long, Vec3AxisX()) },
		"to":   func() { ComputeQuatBetweenUnitVectors(Vec3AxisX(), long) },
	} {
		func() {
			defer func() {
				if recover() == nil {
					t.Errorf("%s: a vector of length 2 did not panic", name)
				}
			}()
			call()
		}()
	}
}

func TestRayCastsRejectInvalidRays(t *testing.T) {
	capsule := &Capsule{Center2: Vec3AxisX(), Radius: 1}
	for name, input := range map[string]RayCastInput{
		"nan origin":        {Origin: Vec3{X: float32(math.NaN())}, MaxFraction: 1},
		"negative fraction": {Translation: Vec3AxisX(), MaxFraction: -1},
		"huge fraction":     {Translation: Vec3AxisX(), MaxFraction: Huge},
	} {
		for shape, cast := range map[string]func(){
			"sphere":  func() { RayCastSphere(&Sphere{Radius: 1}, &input) },
			"capsule": func() { RayCastCapsule(capsule, &input) },
			"hull":    func() { RayCastHull(MakeCubeHull(1), &input) },
		} {
			func() {
				defer func() {
					if recover() == nil {
						t.Errorf("%s: a ray with a %s did not panic", shape, name)
					}
				}()
				cast()
			}()
		}
	}
}

func TestValidityChecksRejectBadValues(t *testing.T) {
	inf, nan := float32(math.Inf(1)), float32(math.NaN())
	good := TransformIdentity()
	if !IsValidTransform(good) || !IsValidMat3(Mat3Identity()) || !IsValidPlane(Plane{Normal: Vec3AxisY()}) {
		t.Error("a valid value is rejected")
	}
	for _, bad := range []float32{inf, -inf, nan} {
		moved := good
		moved.P.Z = bad
		turned := good
		turned.Q.S = bad
		m := Mat3Identity()
		m.Cy.X = bad
		if IsValidTransform(moved) || IsValidTransform(turned) || IsValidMat3(m) || IsValidPlane(Plane{Normal: Vec3AxisY(), Offset: bad}) {
			t.Errorf("%v is accepted", bad)
		}
	}
	// The zero value of a rotation is the easy mistake.
	if IsValidTransform(Transform{}) || IsValidPlane(Plane{}) {
		t.Error("a zero rotation or normal is accepted")
	}
}

func TestAABBChecksRejectBadBoxes(t *testing.T) {
	box := func(l, u float32) AABB {
		return AABB{LowerBound: Vec3{X: l, Y: l, Z: l}, UpperBound: Vec3{X: u, Y: u, Z: u}}
	}
	flat := box(1, 1)
	inverted := box(0, 1)
	inverted.UpperBound.Z = -1
	infinite := box(0, 1)
	infinite.UpperBound.Y = float32(math.Inf(1))
	for name, c := range map[string]struct {
		box           AABB
		valid, isSane bool
	}{
		"unit":      {box(0, 1), true, true},
		"flat":      {flat, true, true},
		"inverted":  {inverted, false, false},
		"infinite":  {infinite, false, false},
		"limit":     {box(-100000, 100000), true, true},
		"far above": {box(0, 100001), true, false},
		"far below": {box(-100001, 0), true, false},
	} {
		if IsValidAABB(c.box) != c.valid || IsSaneAABB(c.box) != c.isSane {
			t.Errorf("%s: valid %v sane %v, want %v %v", name, IsValidAABB(c.box), IsSaneAABB(c.box), c.valid, c.isSane)
		}
	}
}

// A product that reaches a sum without a conversion gives other bits on the
// targets that fuse the two. No trace on amd64 can see it.
func TestProductsAreRounded(t *testing.T) {
	if runtime.GOOS == "js" {
		t.Skip("the type checker needs the source of the standard library")
	}
	for _, position := range unroundedProducts(t, nil) {
		t.Errorf("%s: wrap the product in float32(...)", position)
	}

	// The check must see each form that a compiler can fuse.
	bad := `package b3
func fused(a, b, c float32) float32 { return a*b + c }
func escapes(a, b float32) float32 { return a * b }
func negated(a, b, c float32) float32 { return c + -(a * b) }
func compound(a, b float32) float32 { a *= b; return a }
func wide(a, b, c float64) float64 { return a*b/c - a*b }
func safe(a, b, c float32) bool { return float32(a*b*c)+a*b/c < a*b && 2*len("x") > 1 }`
	if got := unroundedProducts(t, bad); len(got) != 5 {
		t.Errorf("the check finds %d products in the bad source, want 5: %v", len(got), got)
	}
}

// unroundedProducts lists the float products that are neither converted nor
// the operand of a product, a quotient or a comparison. It reads the package,
// or src when it is not nil.
func unroundedProducts(t *testing.T, src any) []string {
	t.Helper()
	names := []string{"src.go"}
	if src == nil {
		var err error
		if names, err = filepath.Glob("*.go"); err != nil {
			t.Fatal(err)
		}
	}
	fset := token.NewFileSet()
	var files []*ast.File
	for _, name := range names {
		if strings.HasSuffix(name, "_test.go") {
			continue
		}
		// The tagged files of one type must not meet in one check.
		if src == nil {
			if match, err := build.Default.MatchFile(".", name); err != nil || !match {
				continue
			}
		}
		file, err := parser.ParseFile(fset, name, src, 0)
		if err != nil {
			t.Fatal(err)
		}
		files = append(files, file)
	}
	info := &types.Info{Types: map[ast.Expr]types.TypeAndValue{}}
	config := types.Config{Importer: importer.ForCompiler(fset, "source", nil)}
	if _, err := config.Check("b3", fset, files, info); err != nil {
		t.Fatal(err)
	}

	isFloat := func(e ast.Expr) bool {
		tv := info.Types[e]
		basic, ok := tv.Type.Underlying().(*types.Basic)
		return ok && basic.Info()&types.IsFloat != 0 && tv.Value == nil
	}
	var found []string
	for _, file := range files {
		var parents []ast.Node
		ast.Inspect(file, func(n ast.Node) bool {
			if n == nil {
				parents = parents[:len(parents)-1]
				return true
			}
			switch x := n.(type) {
			case *ast.BinaryExpr:
				if x.Op == token.MUL && isFloat(x) && !stopsFusion(info, parents) {
					found = append(found, fset.Position(x.Pos()).String())
				}
			case *ast.AssignStmt:
				if x.Tok == token.MUL_ASSIGN && isFloat(x.Lhs[0]) {
					found = append(found, fset.Position(x.Pos()).String())
				}
			}
			parents = append(parents, n)
			return true
		})
	}
	return found
}

func stopsFusion(info *types.Info, parents []ast.Node) bool {
	for i := len(parents) - 1; i >= 0; i-- {
		switch x := parents[i].(type) {
		case *ast.ParenExpr:
			continue
		case *ast.CallExpr:
			return info.Types[x.Fun].IsType()
		case *ast.BinaryExpr:
			return x.Op != token.ADD && x.Op != token.SUB
		}
		return false
	}
	return false
}
