//go:build box3d_simd && amd64 && !goexperiment.simd

package b3

// The box3d_simd tag uses the package simd/archsimd, which exists only with
// GOEXPERIMENT=simd. This line stops the build with that message.
var _ = the_box3d_simd_tag_needs_GOEXPERIMENT_simd
