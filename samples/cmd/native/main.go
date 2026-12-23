//go:build cgo

// Command native shows the samples in a window.
package main

import (
	"flag"
	"fmt"
	"os"
	"runtime"

	"github.com/dhannyell/webgpu/wgpu"
	"github.com/dhannyell/webgpu/wgpuglfw"
	"github.com/go-gl/glfw/v3.4/glfw"

	b3 "github.com/dhannyell/box3d-go"
	"github.com/dhannyell/box3d-go/samples"
	"github.com/dhannyell/box3d-go/samples/internal/app"
	"github.com/dhannyell/box3d-go/samples/internal/draw"
	"github.com/dhannyell/box3d-go/samples/internal/render"
)

func main() {
	// The window belongs to the first thread on some systems.
	runtime.LockOSThread()
	width := flag.Int("width", 1280, "width of the window")
	height := flag.Int("height", 800, "height of the window")
	flag.Parse()
	if err := run(*width, *height); err != nil {
		fmt.Fprintln(os.Stderr, "native:", err)
		os.Exit(1)
	}
}

var keys = map[glfw.Key]app.Key{
	glfw.KeyP:     app.KeyPause,
	glfw.KeyO:     app.KeyStep,
	glfw.KeyR:     app.KeyRestart,
	glfw.KeyC:     app.KeyRecord,
	glfw.KeyI:     app.KeyProfile,
	glfw.KeyM:     app.KeyCounters,
	glfw.KeyLeft:  app.KeyPrevious,
	glfw.KeyRight: app.KeyNext,
	glfw.KeyHome:  app.KeyResetView,
	glfw.KeyTab:   app.KeyPanel,
}

// heldKeys are the keys that a sample reads.
var heldKeys = map[glfw.Key]samples.Key{
	glfw.KeyW:          samples.KeyW,
	glfw.KeyA:          samples.KeyA,
	glfw.KeyS:          samples.KeyS,
	glfw.KeyD:          samples.KeyD,
	glfw.KeyB:          samples.KeyB,
	glfw.KeyL:          samples.KeyL,
	glfw.KeyT:          samples.KeyT,
	glfw.KeyV:          samples.KeyV,
	glfw.KeySpace:      samples.KeySpace,
	glfw.KeyQ:          samples.KeyQ,
	glfw.KeyLeftShift:  samples.KeyShift,
	glfw.KeyRightShift: samples.KeyShift,

	// A browser closes the page with Control and W, so Q does the same there.
	glfw.KeyLeftControl:  samples.KeyQ,
	glfw.KeyRightControl: samples.KeyQ,
}

func run(width, height int) error {
	if err := glfw.Init(); err != nil {
		return fmt.Errorf("start glfw: %w", err)
	}
	defer glfw.Terminate()
	glfw.WindowHint(glfw.ClientAPI, glfw.NoAPI)
	window, err := glfw.CreateWindow(width, height, "box3d-go samples", nil, nil)
	if err != nil {
		return fmt.Errorf("create the window: %w", err)
	}
	defer window.Destroy()

	instance := wgpu.CreateInstance(nil)
	defer instance.Release()
	surface := instance.CreateSurface(wgpuglfw.GetSurfaceDescriptor(window))
	defer surface.Release()
	adapter, err := instance.RequestAdapter(&wgpu.RequestAdapterOptions{
		CompatibleSurface: surface, PowerPreference: wgpu.PowerPreferenceHighPerformance,
	})
	if err != nil {
		return fmt.Errorf("find a GPU: %w", err)
	}
	defer adapter.Release()
	device, err := adapter.RequestDevice(nil)
	if err != nil {
		return fmt.Errorf("open the GPU: %w", err)
	}
	defer device.Release()

	capabilities := surface.GetCapabilities(adapter)
	format := capabilities.Formats[0]
	for _, f := range capabilities.Formats {
		// The shaders write colors for a format without a conversion.
		if f == wgpu.TextureFormatBGRA8Unorm || f == wgpu.TextureFormatRGBA8Unorm {
			format = f
			break
		}
	}

	scale, _ := window.GetContentScale()
	scale = max(scale, 1)
	atlas, err := draw.NewAtlas(scale)
	if err != nil {
		return err
	}
	renderer, err := render.New(device, surface, format, atlas)
	if err != nil {
		return err
	}
	// Two threads of one core share its math units, so half of them is enough.
	maxWorkers := min(runtime.NumCPU(), b3.MaxWorkers)
	a := app.New(atlas, app.Host{FullSize: true, WorkerCount: max(maxWorkers/2, 1), MaxWorkers: maxWorkers})

	resize := func() (isVisible bool, err error) {
		width, height := window.GetFramebufferSize()
		if width == 0 || height == 0 {
			return false, nil
		}
		surface.Configure(device, &wgpu.SurfaceConfiguration{
			Usage: wgpu.TextureUsageRenderAttachment, Format: format,
			Width: uint32(width), Height: uint32(height),
			PresentMode: wgpu.PresentModeFifo, AlphaMode: capabilities.AlphaModes[0],
		})
		a.Resize(int(float32(width)/scale), int(float32(height)/scale))
		return true, renderer.Resize(width, height)
	}
	mustResize := true
	window.SetFramebufferSizeCallback(func(*glfw.Window, int, int) { mustResize = true })
	connect(window, a, scale)

	last := glfw.GetTime()
	for !window.ShouldClose() {
		glfw.PollEvents()
		if mustResize {
			isVisible, err := resize()
			if err != nil {
				return err
			}
			if !isVisible {
				glfw.WaitEvents()
				continue
			}
			mustResize = false
		}
		now := glfw.GetTime()
		isOutdated, err := renderer.Draw(a.Frame(now - last))
		if err != nil {
			return err
		}
		mustResize = mustResize || isOutdated
		last = now
	}
	return nil
}

// connect sends the input of the window to the samples.
func connect(window *glfw.Window, a *app.App, scale float32) {
	// The cursor is in window units, which are device pixels on some systems.
	logical := func(x, y float64) (float32, float32) {
		windowWidth, _ := window.GetSize()
		frameWidth, _ := window.GetFramebufferSize()
		ratio := float32(frameWidth) / float32(max(windowWidth, 1)) / scale
		return float32(x) * ratio, float32(y) * ratio
	}
	window.SetCursorPosCallback(func(_ *glfw.Window, x, y float64) { a.MouseMove(logical(x, y)) })
	window.SetMouseButtonCallback(func(w *glfw.Window, button glfw.MouseButton, action glfw.Action, mods glfw.ModifierKey) {
		if action == glfw.Release {
			a.MouseUp()
			return
		}
		x, y := logical(w.GetCursorPos())
		if button == glfw.MouseButtonLeft {
			a.MouseDown(x, y, app.ButtonLeft, app.Modifiers{
				Shift: mods&glfw.ModShift != 0, Control: mods&glfw.ModControl != 0, Alt: mods&glfw.ModAlt != 0,
			})
		} else {
			a.MouseDown(x, y, app.ButtonRight, app.Modifiers{})
		}
	})
	window.SetScrollCallback(func(_ *glfw.Window, _, y float64) { a.Wheel(float32(y)) })
	window.SetKeyCallback(func(w *glfw.Window, key glfw.Key, _ int, action glfw.Action, _ glfw.ModifierKey) {
		if held, ok := heldKeys[key]; ok {
			a.HoldKey(held, action != glfw.Release)
			return
		}
		if action != glfw.Press {
			return
		}
		if key == glfw.KeyEscape {
			w.SetShouldClose(true)
		} else if k, ok := keys[key]; ok {
			a.KeyDown(k)
		}
	})
	window.SetFocusCallback(func(_ *glfw.Window, focused bool) {
		if !focused {
			a.ReleaseKeys()
		}
	})
}
