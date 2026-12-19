package b3

func traceFindIncidentFace(a *traceArgs) []float32 {
	normal := a.v3()
	hull := a.hull()
	if hull == nil {
		return []float32{0}
	}
	var out []float32
	for i := range hull.Points() {
		out = append(out, flat(findIncidentFace(hull, normal, i))...)
	}
	return out
}

func traceClipPolygon(a *traceArgs) []float32 {
	refPlane := a.plane()
	var planes [3]Plane
	for i := range planes {
		planes[i] = a.plane()
	}
	count := int(a.f())
	polygon := make([]clipVertex, count)
	for i := range polygon {
		position := a.v3()
		polygon[i] = clipVertex{
			position:   position,
			separation: planeSeparation(refPlane, position),
			pair:       makeFeaturePair(featureShapeB, 2*i, featureShapeB, 2*((i+1)%count)),
		}
	}

	var out []float32
	for i, plane := range planes {
		polygon = clipPolygon(nil, polygon, plane, 200+i, refPlane)
		out = append(out, flat(len(polygon))...)
		for _, v := range polygon {
			ids := uint64(v.pair.id())<<32 | uint64(v.pair.flip().id())
			out = append(out, flat(v.position, v.separation, ids)...)
		}
		if len(polygon) < 3 {
			break
		}
	}
	return out
}
