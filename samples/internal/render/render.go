//go:build cgo || js

// Package render shows a draw.Frame with WebGPU, in a window or in a browser.
package render

import (
	_ "embed"
	"fmt"
	"math"
	"unsafe"

	"github.com/dhannyell/webgpu/wgpu"

	b3 "github.com/dhannyell/box3d-go"
	"github.com/dhannyell/box3d-go/samples"
	"github.com/dhannyell/box3d-go/samples/internal/draw"
)

//go:embed shaders.wgsl
var shaders string

const (
	sampleCount   = 4
	shadowSize    = 2048
	depthFormat   = wgpu.TextureFormatDepth32Float
	instanceBytes = uint64(unsafe.Sizeof(draw.Instance{}))
)

// globals has the layout of the struct in the shaders.
type globals struct {
	viewProjection, sunProjection [16]float32
	eye, sun                      [4]float32
	right, up, forward            [4]float32
	size                          [4]float32
}

// pass is a pipeline with the resources that its shaders read.
type pass struct {
	pipeline *wgpu.RenderPipeline
	group    *wgpu.BindGroup
}

// buffer is a GPU buffer that grows.
type buffer struct {
	gpu   *wgpu.Buffer
	bytes uint64
}

// gpuModel is what a draw.Model has on the GPU.
type gpuModel struct{ vertices, indices *wgpu.Buffer }

// Renderer holds everything on the GPU.
type Renderer struct {
	device  *wgpu.Device
	queue   *wgpu.Queue
	surface *wgpu.Surface
	format  wgpu.TextureFormat

	width, height                int
	colorView, depthView, shadow *wgpu.TextureView

	uniform                                  *wgpu.Buffer
	sky, solids, shadows, overlay            pass
	lines, hiddenLines, points, hiddenPoints pass

	instances, lineVertices, pointData, overlayVertices buffer

	// staging joins the instances of every model for one upload.
	staging []draw.Instance
}

// New makes the pipelines. The surface must have a configuration with the same
// format. Call Resize before the first frame.
func New(device *wgpu.Device, surface *wgpu.Surface, format wgpu.TextureFormat, atlas *draw.Atlas) (*Renderer, error) {
	r := &Renderer{device: device, queue: device.GetQueue(), surface: surface, format: format}
	if err := r.build(atlas); err != nil {
		return nil, fmt.Errorf("render: %w", err)
	}
	return r, nil
}

func (r *Renderer) build(atlas *draw.Atlas) error {
	module, err := r.device.TryCreateShaderModule(&wgpu.ShaderModuleDescriptor{
		Label: "samples", WGSLSource: &wgpu.ShaderSourceWGSL{Code: shaders},
	})
	if err != nil {
		return err
	}
	if r.uniform, err = r.device.TryCreateBuffer(&wgpu.BufferDescriptor{
		Label: "globals", Usage: wgpu.BufferUsageUniform | wgpu.BufferUsageCopyDst, Size: uint64(unsafe.Sizeof(globals{})),
	}); err != nil {
		return err
	}
	if r.shadow, err = r.texture("shadow", shadowSize, shadowSize, 1, depthFormat,
		wgpu.TextureUsageRenderAttachment|wgpu.TextureUsageTextureBinding); err != nil {
		return err
	}
	shadowSampler, err := r.sampler(wgpu.CompareFunctionLess)
	if err != nil {
		return err
	}
	atlasView, err := r.uploadAtlas(atlas)
	if err != nil {
		return err
	}
	atlasSampler, err := r.sampler(wgpu.CompareFunctionUndefined)
	if err != nil {
		return err
	}

	solidBuffers := []wgpu.VertexBufferLayout{
		layout(wgpu.VertexStepModeVertex, unsafe.Sizeof(draw.Vertex{}), 0,
			wgpu.VertexFormatFloat32x3, wgpu.VertexFormatFloat32x3),
		layout(wgpu.VertexStepModeInstance, unsafe.Sizeof(draw.Instance{}), 2,
			wgpu.VertexFormatFloat32x4, wgpu.VertexFormatFloat32x4, wgpu.VertexFormatFloat32x4, wgpu.VertexFormatUnorm8x4),
	}
	lineBuffers := []wgpu.VertexBufferLayout{layout(wgpu.VertexStepModeVertex, unsafe.Sizeof(draw.LineVertex{}), 0,
		wgpu.VertexFormatFloat32x3, wgpu.VertexFormatUnorm8x4)}
	pointBuffers := []wgpu.VertexBufferLayout{layout(wgpu.VertexStepModeInstance, unsafe.Sizeof(draw.Point{}), 0,
		wgpu.VertexFormatFloat32x3, wgpu.VertexFormatFloat32, wgpu.VertexFormatUnorm8x4)}
	overlayBuffers := []wgpu.VertexBufferLayout{layout(wgpu.VertexStepModeVertex, unsafe.Sizeof(draw.OverlayVertex{}), 0,
		wgpu.VertexFormatFloat32x2, wgpu.VertexFormatFloat32x2, wgpu.VertexFormatUnorm8x4)}

	always, nearer := wgpu.CompareFunctionAlways, wgpu.CompareFunctionGreater
	triangles, segments := wgpu.PrimitiveTopologyTriangleList, wgpu.PrimitiveTopologyLineList
	for _, p := range []struct {
		target   *pass
		vertex   string
		fragment string
		topology wgpu.PrimitiveTopology
		depth    wgpu.CompareFunction
		buffers  []wgpu.VertexBufferLayout
		blend    bool
		extra    []wgpu.BindGroupEntry
	}{
		{&r.sky, "vs_sky", "fs_sky", triangles, always, nil, false, nil},
		{&r.solids, "vs_solid", "fs_solid", triangles, nearer, solidBuffers, false,
			[]wgpu.BindGroupEntry{{Binding: 1, TextureView: r.shadow}, {Binding: 2, Sampler: shadowSampler}}},
		{&r.shadows, "vs_shadow", "", triangles, wgpu.CompareFunctionLess, solidBuffers, false, nil},
		{&r.lines, "vs_line", "fs_mark", segments, nearer, lineBuffers, true, nil},
		{&r.hiddenLines, "vs_line", "fs_hidden", segments, always, lineBuffers, true, nil},
		{&r.points, "vs_point", "fs_mark", triangles, nearer, pointBuffers, true, nil},
		{&r.hiddenPoints, "vs_point", "fs_hidden", triangles, always, pointBuffers, true, nil},
		{&r.overlay, "vs_overlay", "fs_overlay", triangles, always, overlayBuffers, true,
			[]wgpu.BindGroupEntry{{Binding: 1, TextureView: atlasView}, {Binding: 2, Sampler: atlasSampler}}},
	} {
		// Only the solids write the depth.
		writesDepth := wgpu.OptionalBoolFalse
		if p.target == &r.solids || p.target == &r.shadows {
			writesDepth = wgpu.OptionalBoolTrue
		}
		// A solid shows only its outside, so the view goes into a closed room.
		cull := wgpu.CullModeNone
		if p.target == &r.solids {
			cull = wgpu.CullModeBack
		}
		keep := wgpu.StencilFaceState{
			Compare: always, FailOp: wgpu.StencilOperationKeep,
			DepthFailOp: wgpu.StencilOperationKeep, PassOp: wgpu.StencilOperationKeep,
		}
		desc := &wgpu.RenderPipelineDescriptor{
			Label:  p.vertex,
			Vertex: wgpu.VertexState{Module: module, EntryPoint: p.vertex, Buffers: p.buffers},
			Primitive: wgpu.PrimitiveState{
				Topology: p.topology, FrontFace: wgpu.FrontFaceCCW, CullMode: cull,
			},
			DepthStencil: &wgpu.DepthStencilState{
				Format: depthFormat, DepthWriteEnabled: writesDepth, DepthCompare: p.depth,
				StencilFront: keep, StencilBack: keep,
			},
			Multisample: wgpu.MultisampleState{Count: sampleCount, Mask: math.MaxUint32},
		}
		if p.fragment == "" {
			desc.Multisample.Count = 1
			desc.DepthStencil.DepthBiasSlopeScale = 2
		} else {
			target := wgpu.ColorTargetState{Format: r.format, WriteMask: wgpu.ColorWriteMaskAll}
			if p.blend {
				over := wgpu.BlendComponent{
					SrcFactor: wgpu.BlendFactorSrcAlpha, DstFactor: wgpu.BlendFactorOneMinusSrcAlpha,
					Operation: wgpu.BlendOperationAdd,
				}
				target.Blend = &wgpu.BlendState{Color: over, Alpha: over}
			}
			desc.Fragment = &wgpu.FragmentState{Module: module, EntryPoint: p.fragment, Targets: []wgpu.ColorTargetState{target}}
		}
		if p.target.pipeline, err = r.device.TryCreateRenderPipeline(desc); err != nil {
			return fmt.Errorf("pipeline %s: %w", p.vertex, err)
		}
		entries := append([]wgpu.BindGroupEntry{{Binding: 0, Buffer: r.uniform, Size: uint64(unsafe.Sizeof(globals{}))}}, p.extra...)
		if p.target.group, err = r.device.TryCreateBindGroup(&wgpu.BindGroupDescriptor{
			Label: p.vertex, Layout: p.target.pipeline.GetBindGroupLayout(0), Entries: entries,
		}); err != nil {
			return fmt.Errorf("bind group %s: %w", p.vertex, err)
		}
	}
	return nil
}

// layout describes a buffer whose fields follow each other without space.
func layout(step wgpu.VertexStepMode, stride uintptr, location uint32, formats ...wgpu.VertexFormat) wgpu.VertexBufferLayout {
	result := wgpu.VertexBufferLayout{ArrayStride: uint64(stride), StepMode: step}
	offset := uint64(0)
	for _, format := range formats {
		result.Attributes = append(result.Attributes, wgpu.VertexAttribute{Format: format, Offset: offset, ShaderLocation: location})
		location++
		switch format {
		case wgpu.VertexFormatFloat32x4:
			offset += 16
		case wgpu.VertexFormatFloat32x3:
			offset += 12
		case wgpu.VertexFormatFloat32x2:
			offset += 8
		default:
			offset += 4
		}
	}
	return result
}

func (r *Renderer) sampler(compare wgpu.CompareFunction) (*wgpu.Sampler, error) {
	clamp, linear := wgpu.AddressModeClampToEdge, wgpu.FilterModeLinear
	return r.device.TryCreateSampler(&wgpu.SamplerDescriptor{
		AddressModeU: clamp, AddressModeV: clamp, AddressModeW: clamp,
		MagFilter: linear, MinFilter: linear, LodMaxClamp: 32, Compare: compare, MaxAnisotropy: 1,
	})
}

func (r *Renderer) texture(label string, width, height int, samples uint32, format wgpu.TextureFormat, usage wgpu.TextureUsage) (*wgpu.TextureView, error) {
	texture, err := r.newTexture(label, width, height, samples, format, usage)
	if err != nil {
		return nil, err
	}
	// The view keeps the texture alive.
	defer texture.Release()
	return texture.TryCreateView(nil)
}

func (r *Renderer) newTexture(label string, width, height int, samples uint32, format wgpu.TextureFormat, usage wgpu.TextureUsage) (*wgpu.Texture, error) {
	return r.device.TryCreateTexture(&wgpu.TextureDescriptor{
		Label: label, Usage: usage, Dimension: wgpu.TextureDimension2D,
		Size:   wgpu.Extent3D{Width: uint32(width), Height: uint32(height), DepthOrArrayLayers: 1},
		Format: format, MipLevelCount: 1, SampleCount: samples,
	})
}

func (r *Renderer) uploadAtlas(atlas *draw.Atlas) (*wgpu.TextureView, error) {
	texture, err := r.newTexture("atlas", atlas.Width, atlas.Height, 1, wgpu.TextureFormatR8Unorm,
		wgpu.TextureUsageTextureBinding|wgpu.TextureUsageCopyDst)
	if err != nil {
		return nil, err
	}
	defer texture.Release()
	if err := r.queue.TryWriteTexture(&wgpu.TexelCopyTextureInfo{Texture: texture}, atlas.Pixels,
		&wgpu.TexelCopyBufferLayout{BytesPerRow: uint32(atlas.Width), RowsPerImage: uint32(atlas.Height)},
		&wgpu.Extent3D{Width: uint32(atlas.Width), Height: uint32(atlas.Height), DepthOrArrayLayers: 1}); err != nil {
		return nil, err
	}
	return texture.TryCreateView(nil)
}

// Resize sets the size of the surface in device pixels.
func (r *Renderer) Resize(width, height int) error {
	if width <= 0 || height <= 0 || width == r.width && height == r.height {
		return nil
	}
	if r.colorView != nil {
		r.colorView.Release()
		r.depthView.Release()
	}
	var err error
	if r.colorView, err = r.texture("color", width, height, sampleCount, r.format, wgpu.TextureUsageRenderAttachment); err != nil {
		return fmt.Errorf("render: %w", err)
	}
	if r.depthView, err = r.texture("depth", width, height, sampleCount, depthFormat, wgpu.TextureUsageRenderAttachment); err != nil {
		return fmt.Errorf("render: %w", err)
	}
	r.width, r.height = width, height
	return nil
}

func bytesOf[T any](s []T) []byte {
	if len(s) == 0 {
		return nil
	}
	return unsafe.Slice((*byte)(unsafe.Pointer(&s[0])), len(s)*int(unsafe.Sizeof(s[0])))
}

func (r *Renderer) upload(b *buffer, label string, data []byte) error {
	if len(data) == 0 {
		return nil
	}
	if size := uint64(len(data)); size > b.bytes {
		if b.gpu != nil {
			b.gpu.Release()
		}
		// Twice the size, so a scene that grows makes few buffers.
		gpu, err := r.newBuffer(label, wgpu.BufferUsageVertex, 2*size)
		if err != nil {
			return err
		}
		b.gpu, b.bytes = gpu, 2*size
	}
	return r.queue.TryWriteBuffer(b.gpu, 0, data)
}

func (r *Renderer) newBuffer(label string, usage wgpu.BufferUsage, size uint64) (*wgpu.Buffer, error) {
	return r.device.TryCreateBuffer(&wgpu.BufferDescriptor{Label: label, Usage: usage | wgpu.BufferUsageCopyDst, Size: size})
}

func (r *Renderer) uploadModel(m *draw.Model) error {
	if m.GPU != nil {
		return nil
	}
	vertices, indices := bytesOf(m.Vertices), bytesOf(m.Indices)
	var model gpuModel
	var err error
	if model.vertices, err = r.newBuffer("vertices", wgpu.BufferUsageVertex, uint64(len(vertices))); err != nil {
		return err
	}
	if model.indices, err = r.newBuffer("indices", wgpu.BufferUsageIndex, uint64(len(indices))); err != nil {
		return err
	}
	m.GPU = &model
	if err := r.queue.TryWriteBuffer(model.vertices, 0, vertices); err != nil {
		return err
	}
	return r.queue.TryWriteBuffer(model.indices, 0, indices)
}

// Draw shows a frame. A window that is not visible shows nothing. It returns
// true when the host must configure the surface again.
func (r *Renderer) Draw(f *draw.Frame) (isOutdated bool, err error) {
	if r.colorView == nil {
		return false, nil
	}
	current, err := r.surface.TryGetCurrentTexture()
	if err != nil {
		return false, fmt.Errorf("render: %w", err)
	}
	target, ok := current.Get()
	if !ok {
		if target != nil {
			target.Release()
		}
		return true, nil
	}
	defer target.Release()
	view, err := target.TryCreateView(nil)
	if err != nil {
		return false, fmt.Errorf("render: %w", err)
	}
	defer view.Release()
	if err := r.uploadFrame(f); err != nil {
		return false, fmt.Errorf("render: %w", err)
	}
	if err := r.encode(f, view); err != nil {
		return false, fmt.Errorf("render: %w", err)
	}
	r.surface.Present()

	for _, model := range f.Dead {
		if gpu, ok := model.GPU.(*gpuModel); ok {
			gpu.vertices.Release()
			gpu.indices.Release()
		}
	}
	f.Dead = f.Dead[:0]
	return false, nil
}

func (r *Renderer) uploadFrame(f *draw.Frame) error {
	g := globalsOf(f)
	if err := r.queue.TryWriteBuffer(r.uniform, 0, bytesOf([]globals{g})); err != nil {
		return err
	}
	r.staging = r.staging[:0]
	for _, batch := range f.Batches {
		if err := r.uploadModel(batch.Model); err != nil {
			return err
		}
		r.staging = append(r.staging, batch.Instances...)
	}
	if err := r.upload(&r.instances, "instances", bytesOf(r.staging)); err != nil {
		return err
	}
	if err := r.upload(&r.lineVertices, "lines", bytesOf(f.Lines)); err != nil {
		return err
	}
	if err := r.upload(&r.pointData, "points", bytesOf(f.Points)); err != nil {
		return err
	}
	return r.upload(&r.overlayVertices, "overlay", bytesOf(f.Overlay))
}

func (r *Renderer) encode(f *draw.Frame, view *wgpu.TextureView) error {
	encoder, err := r.device.TryCreateCommandEncoder(nil)
	if err != nil {
		return err
	}
	defer encoder.Release()

	shadows, err := encoder.TryBeginRenderPass(&wgpu.RenderPassDescriptor{
		Label: "shadow",
		DepthStencilAttachment: &wgpu.RenderPassDepthStencilAttachment{
			View: r.shadow, DepthLoadOp: wgpu.LoadOpClear, DepthStoreOp: wgpu.StoreOpStore, DepthClearValue: 1,
		},
	})
	if err != nil {
		return err
	}
	r.drawSolids(shadows, &r.shadows, f)
	shadows.End()
	shadows.Release()

	main, err := encoder.TryBeginRenderPass(&wgpu.RenderPassDescriptor{
		Label: "main",
		ColorAttachments: []wgpu.RenderPassColorAttachment{{
			View: r.colorView, ResolveTarget: view, LoadOp: wgpu.LoadOpClear, StoreOp: wgpu.StoreOpDiscard,
		}},
		DepthStencilAttachment: &wgpu.RenderPassDepthStencilAttachment{
			View: r.depthView, DepthLoadOp: wgpu.LoadOpClear, DepthStoreOp: wgpu.StoreOpDiscard,
		},
	})
	if err != nil {
		return err
	}
	sceneWidth := float32(r.width) * min(float32(f.Camera.Width)/float32(max(f.Width, 1)), 1)
	main.SetViewport(0, 0, max(sceneWidth, 1), float32(r.height), 0, 1)
	r.sky.use(main)
	main.Draw(3, 1, 0, 0)
	r.drawSolids(main, &r.solids, f)
	for _, p := range []*pass{&r.hiddenLines, &r.lines} {
		r.drawMarks(main, p, &r.lineVertices, bytesOf(f.Lines), len(f.Lines), 1)
	}
	for _, p := range []*pass{&r.hiddenPoints, &r.points} {
		r.drawMarks(main, p, &r.pointData, bytesOf(f.Points), 6, len(f.Points))
	}
	main.SetViewport(0, 0, float32(r.width), float32(r.height), 0, 1)
	r.drawMarks(main, &r.overlay, &r.overlayVertices, bytesOf(f.Overlay), len(f.Overlay), 1)
	main.End()
	main.Release()

	commands, err := encoder.TryFinish(nil)
	if err != nil {
		return err
	}
	defer commands.Release()
	r.queue.Submit(commands)
	return nil
}

func (p *pass) use(encoder *wgpu.RenderPassEncoder) {
	encoder.SetPipeline(p.pipeline)
	encoder.SetBindGroup(0, p.group, nil)
}

func (r *Renderer) drawSolids(encoder *wgpu.RenderPassEncoder, p *pass, f *draw.Frame) {
	if len(r.staging) == 0 {
		return
	}
	p.use(encoder)
	first := uint64(0)
	for _, batch := range f.Batches {
		count := uint64(len(batch.Instances))
		if count == 0 || len(batch.Model.Indices) == 0 {
			first += count
			continue
		}
		model := batch.Model.GPU.(*gpuModel)
		encoder.SetVertexBuffer(0, model.vertices, 0, uint64(len(bytesOf(batch.Model.Vertices))))
		encoder.SetVertexBuffer(1, r.instances.gpu, first*instanceBytes, count*instanceBytes)
		encoder.SetIndexBuffer(model.indices, wgpu.IndexFormatUint32, 0, uint64(len(bytesOf(batch.Model.Indices))))
		encoder.DrawIndexed(uint32(len(batch.Model.Indices)), uint32(count), 0, 0, 0)
		first += count
	}
}

func (r *Renderer) drawMarks(encoder *wgpu.RenderPassEncoder, p *pass, b *buffer, data []byte, vertexCount, instanceCount int) {
	if len(data) == 0 {
		return
	}
	p.use(encoder)
	encoder.SetVertexBuffer(0, b.gpu, 0, uint64(len(data)))
	encoder.Draw(uint32(vertexCount), uint32(instanceCount), 0, 0)
}

func vec4(v b3.Vec3, w float32) [4]float32 { return [4]float32{v.X, v.Y, v.Z, w} }

func globalsOf(f *draw.Frame) globals {
	c := f.Camera
	sun := b3.Vec3{X: 0.45, Y: 1, Z: 0.35}.Normalize()
	// The shadow covers what is near the pivot, and more of it from far away.
	extent := min(max(1.5*c.Radius, 8), 200)
	texel := 2 * extent / shadowSize

	right, up, back := c.Basis()
	tangent := float32(math.Tan(samples.FieldOfView / 2))
	width, height := float32(max(c.Width, 1)), float32(max(c.Height, 1))
	return globals{
		viewProjection: c.ViewProjection(),
		sunProjection:  sunProjection(sun, c.Pivot, extent, texel),
		eye:            vec4(c.Eye(), 1),
		sun:            vec4(sun, texel),
		right:          vec4(right.Mul(tangent*width/height), 0),
		up:             vec4(up.Mul(tangent), 0),
		forward:        vec4(b3.Neg(back), 0),
		size:           [4]float32{width, height, float32(max(f.Width, 1)), float32(max(f.Height, 1))},
	}
}

// sunProjection looks at the center from the sun, without a perspective.
func sunProjection(sun b3.Vec3, center b3.Pos, extent, texel float32) [16]float32 {
	right := b3.Cross(b3.Vec3AxisY(), sun).Normalize()
	up := b3.Cross(sun, right)
	// A move in whole texels keeps the edges of the shadows still.
	snap := func(v float32) float32 { return texel * float32(math.Round(float64(v/texel))) }
	x, y, z := snap(center.Dot(right)), snap(center.Dot(up)), center.Dot(sun)

	const depth = 400
	s, d := 1/extent, float32(-1.0/(2*depth))
	return [16]float32{
		s * right.X, s * up.X, d * sun.X, 0,
		s * right.Y, s * up.Y, d * sun.Y, 0,
		s * right.Z, s * up.Z, d * sun.Z, 0,
		-s * x, -s * y, 0.5 - d*z, 1,
	}
}
