//go:build box3d_simd && amd64 && !(goexperiment.simd && go1.27)

package b3

// The box3d_simd tag uses the package simd/archsimd of Go 1.27, which exists
// only with GOEXPERIMENT=simd. This line stops the build with that message.
var _ = the_box3d_simd_tag_needs_Go_1_27_and_GOEXPERIMENT_simd
