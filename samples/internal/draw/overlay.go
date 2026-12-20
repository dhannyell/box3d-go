package draw

import (
	"fmt"
	"image"
	imagedraw "image/draw"

	"golang.org/x/image/font"
	"golang.org/x/image/font/gofont/goregular"
	"golang.org/x/image/font/opentype"
	"golang.org/x/image/math/fixed"
)

// OverlayVertex is a corner of a letter or of a rectangle, in logical pixels.
type OverlayVertex struct {
	X, Y, U, V float32
	Color      Color
}

const (
	// TextSize is the size of the letters, in logical pixels.
	TextSize = 14

	firstLetter, lastLetter = ' ', '~'
	atlasColumns            = 16
)

// Atlas is an image with every letter. Its first cell is full, and rectangles
// use it.
type Atlas struct {
	Pixels        []uint8
	Width, Height int

	// LineHeight is in logical pixels.
	LineHeight float32

	cellWidth, cellHeight int
	density               float32
	advance               [lastLetter + 1]float32
}

// NewAtlas draws the letters. The density is the number of device pixels in a
// logical pixel.
func NewAtlas(density float32) (*Atlas, error) {
	parsed, err := opentype.Parse(goregular.TTF)
	if err != nil {
		return nil, fmt.Errorf("draw: read the font: %w", err)
	}
	face, err := opentype.NewFace(parsed, &opentype.FaceOptions{Size: float64(TextSize * density), DPI: 72, Hinting: font.HintingFull})
	if err != nil {
		return nil, fmt.Errorf("draw: size the font: %w", err)
	}
	defer func() { _ = face.Close() }()

	metrics := face.Metrics()
	widest, _ := face.GlyphAdvance('W')
	a := &Atlas{density: density, cellWidth: widest.Ceil() + 4, cellHeight: metrics.Height.Ceil() + 4}
	a.LineHeight = float32(metrics.Height.Ceil()) / density
	// The cell of the space is the full one.
	const rows = (lastLetter-firstLetter)/atlasColumns + 1
	a.Width, a.Height = a.cellWidth*atlasColumns, a.cellHeight*rows
	img := image.NewAlpha(image.Rect(0, 0, a.Width, a.Height))
	for letter := rune(firstLetter); letter <= lastLetter; letter++ {
		x, y := a.cell(letter)
		advance, _ := face.GlyphAdvance(letter)
		a.advance[letter] = float32(advance.Round()) / density
		if letter == firstLetter {
			imagedraw.Draw(img, image.Rect(x, y, x+a.cellWidth, y+a.cellHeight), image.Opaque, image.Point{}, imagedraw.Src)
			continue
		}
		bounds, mask, at, _, _ := face.Glyph(fixed.P(x+1, y+1+metrics.Ascent.Ceil()), letter)
		imagedraw.Draw(img, bounds, mask, at, imagedraw.Over)
	}
	a.Pixels = img.Pix
	return a, nil
}

func (a *Atlas) cell(letter rune) (x, y int) {
	index := int(letter - firstLetter)
	return index % atlasColumns * a.cellWidth, index / atlasColumns * a.cellHeight
}

// TextWidth returns the width of a text in logical pixels.
func (a *Atlas) TextWidth(text string) float32 {
	width := float32(0)
	for _, letter := range text {
		width += a.advance[known(letter)]
	}
	return width
}

// known replaces a letter that the atlas does not have.
func known(letter rune) rune {
	if letter < firstLetter || letter > lastLetter {
		return '?'
	}
	return letter
}

// TextWidth returns the width of a text in logical pixels.
func (f *Frame) TextWidth(text string) float32 { return f.atlas.TextWidth(text) }

// AddText writes a text with its top left corner at a logical pixel.
func (f *Frame) AddText(x, y float32, text string, color Color) {
	a := f.atlas
	width, height := float32(a.cellWidth), float32(a.cellHeight)
	for _, letter := range text {
		letter = known(letter)
		if letter != ' ' {
			u, v := a.cell(letter)
			f.addQuad(x-1/a.density, y-1/a.density, width/a.density, height/a.density,
				float32(u), float32(v), float32(u)+width, float32(v)+height, color)
		}
		x += a.advance[letter]
	}
}

// AddRect fills a rectangle.
func (f *Frame) AddRect(x, y, width, height float32, color Color) {
	// The middle of the full cell, so the filter reads no neighbor.
	u, v := float32(f.atlas.cellWidth)/2, float32(f.atlas.cellHeight)/2
	f.addQuad(x, y, width, height, u, v, u, v, color)
}

func (f *Frame) addQuad(x, y, width, height, u0, v0, u1, v1 float32, color Color) {
	w, h := float32(f.atlas.Width), float32(f.atlas.Height)
	corner := func(dx, dy, u, v float32) OverlayVertex {
		return OverlayVertex{X: x + dx, Y: y + dy, U: u / w, V: v / h, Color: color}
	}
	a, b := corner(0, 0, u0, v0), corner(width, 0, u1, v0)
	c, d := corner(width, height, u1, v1), corner(0, height, u0, v1)
	f.Overlay = append(f.Overlay, a, b, c, a, c, d)
}
