//go:build js && wasm

// Command web shows the samples in a browser. Build it to web/app.wasm.
package main

import (
	"errors"
	"fmt"
	"strings"
	"syscall/js"

	"github.com/dhannyell/webgpu/wgpu"

	"github.com/dhannyell/box3d-go/samples"
	"github.com/dhannyell/box3d-go/samples/internal/app"
	"github.com/dhannyell/box3d-go/samples/internal/draw"
	"github.com/dhannyell/box3d-go/samples/internal/render"
)

func main() {
	if err := run(); err != nil {
		// The page shows the reason.
		js.Global().Call("showError", err.Error())
	}
}

var keys = map[string]app.Key{
	"p":          app.KeyPause,
	"o":          app.KeyStep,
	"r":          app.KeyRestart,
	"c":          app.KeyRecord,
	"i":          app.KeyProfile,
	"m":          app.KeyCounters,
	"ArrowLeft":  app.KeyPrevious,
	"ArrowRight": app.KeyNext,
	"Home":       app.KeyResetView,
	"Tab":        app.KeyPanel,
}

// heldKeys are the keys that a sample reads, by their place on the keyboard.
var heldKeys = map[string]samples.Key{
	"KeyW":       samples.KeyW,
	"KeyA":       samples.KeyA,
	"KeyS":       samples.KeyS,
	"KeyD":       samples.KeyD,
	"KeyB":       samples.KeyB,
	"KeyL":       samples.KeyL,
	"KeyT":       samples.KeyT,
	"KeyV":       samples.KeyV,
	"Space":      samples.KeySpace,
	"KeyQ":       samples.KeyQ,
	"ShiftLeft":  samples.KeyShift,
	"ShiftRight": samples.KeyShift,
}

func run() error {
	window := js.Global()
	canvas := window.Get("document").Call("getElementById", "canvas")
	scale := max(window.Get("devicePixelRatio").Float(), 1)

	instance := wgpu.CreateInstance(nil)
	if instance == nil {
		return errors.New("this browser has no WebGPU")
	}
	surface := instance.CreateSurface(&wgpu.SurfaceDescriptor{Canvas: canvas})
	adapter, err := instance.RequestAdapter(&wgpu.RequestAdapterOptions{CompatibleSurface: surface})
	if err != nil {
		return fmt.Errorf("find a GPU: %w", err)
	}
	device, err := adapter.RequestDevice(nil)
	if err != nil {
		return fmt.Errorf("open the GPU: %w", err)
	}
	format := surface.GetCapabilities(adapter).Formats[0]
	atlas, err := draw.NewAtlas(float32(scale))
	if err != nil {
		return err
	}
	renderer, err := render.New(device, surface, format, atlas)
	if err != nil {
		return err
	}
	a := app.New(atlas, app.Host{})

	resize := func() error {
		width, height := window.Get("innerWidth").Int(), window.Get("innerHeight").Int()
		deviceWidth, deviceHeight := max(int(float64(width)*scale), 1), max(int(float64(height)*scale), 1)
		canvas.Set("width", deviceWidth)
		canvas.Set("height", deviceHeight)
		surface.Configure(device, &wgpu.SurfaceConfiguration{
			Usage: wgpu.TextureUsageRenderAttachment, Format: format,
			Width: uint32(deviceWidth), Height: uint32(deviceHeight),
			PresentMode: wgpu.PresentModeFifo, AlphaMode: wgpu.CompositeAlphaModeOpaque,
		})
		a.Resize(width, height)
		return renderer.Resize(deviceWidth, deviceHeight)
	}
	if err := resize(); err != nil {
		return err
	}
	connect(canvas, a)
	followLink := connectLink(a)

	// Nothing here releases the functions, because they work until the page
	// closes.
	failed := make(chan error)
	mustResize := false
	window.Call("addEventListener", "resize", js.FuncOf(func(js.Value, []js.Value) any {
		mustResize = true
		return nil
	}))
	last := window.Get("performance").Call("now").Float()
	var onFrame js.Func
	onFrame = js.FuncOf(func(_ js.Value, args []js.Value) any {
		now := args[0].Float()
		var err error
		if mustResize {
			err = resize()
			mustResize = false
		}
		if err == nil {
			_, err = renderer.Draw(a.Frame(max(now-last, 0) / 1000))
			followLink()
		}
		last = now
		if err != nil {
			go func() { failed <- err }()
			return nil
		}
		window.Call("requestAnimationFrame", onFrame)
		return nil
	})
	window.Call("requestAnimationFrame", onFrame)
	return <-failed
}

// connectLink opens the sample of the address, for example
// "#joints/ball-and-chain". The result writes the current sample in the address.
func connectLink(a *app.App) func() {
	window := js.Global()
	location := window.Get("location")
	open := func() { a.Open(strings.TrimPrefix(location.Get("hash").String(), "#")) }
	open()
	written := ""
	window.Call("addEventListener", "hashchange", js.FuncOf(func(js.Value, []js.Value) any {
		open()
		// A wrong link shows the same sample, so the address needs a correction.
		written = ""
		return nil
	}))
	return func() {
		if slug := a.Slug(); slug != written {
			written = slug
			window.Get("history").Call("replaceState", nil, "", "#"+slug)
		}
	}
}

// connect sends the input of the page to the samples.
func connect(canvas js.Value, a *app.App) {
	on := func(target js.Value, name string, handle func(event js.Value)) {
		options := map[string]any{"passive": false}
		target.Call("addEventListener", name, js.FuncOf(func(_ js.Value, args []js.Value) any {
			handle(args[0])
			return nil
		}), options)
	}
	at := func(event js.Value) (float32, float32) {
		return float32(event.Get("offsetX").Float()), float32(event.Get("offsetY").Float())
	}

	on(canvas, "pointermove", func(event js.Value) { a.MouseMove(at(event)) })
	on(canvas, "pointerdown", func(event js.Value) {
		event.Call("preventDefault")
		canvas.Call("setPointerCapture", event.Get("pointerId"))
		x, y := at(event)
		if event.Get("button").Int() == 0 {
			a.MouseDown(x, y, app.ButtonLeft, app.Modifiers{
				Shift: event.Get("shiftKey").Bool(), Control: event.Get("ctrlKey").Bool(), Alt: event.Get("altKey").Bool(),
			})
		} else {
			a.MouseDown(x, y, app.ButtonRight, app.Modifiers{})
		}
	})
	on(canvas, "pointerup", func(js.Value) { a.MouseUp() })
	on(canvas, "pointercancel", func(js.Value) { a.MouseUp() })
	on(canvas, "contextmenu", func(event js.Value) { event.Call("preventDefault") })
	on(canvas, "wheel", func(event js.Value) {
		event.Call("preventDefault")
		// One notch of a mouse is about a hundred pixels.
		a.Wheel(float32(-event.Get("deltaY").Float() / 100))
	})
	on(js.Global(), "keydown", func(event js.Value) {
		if event.Get("repeat").Bool() || event.Get("ctrlKey").Bool() || event.Get("metaKey").Bool() {
			return
		}
		if key, ok := heldKeys[event.Get("code").String()]; ok {
			a.HoldKey(key, true)
		} else if key, ok := keys[event.Get("key").String()]; ok {
			event.Call("preventDefault")
			a.KeyDown(key)
		}
	})
	on(js.Global(), "keyup", func(event js.Value) {
		if key, ok := heldKeys[event.Get("code").String()]; ok {
			a.HoldKey(key, false)
		}
	})
	on(js.Global(), "blur", func(js.Value) { a.ReleaseKeys() })
}
