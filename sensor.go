package b3

import "slices"

// visitor is a shape that overlaps a sensor. The generation tells it apart from
// a later shape in the same slot.
type visitor struct {
	shapeId    int
	generation uint16
}

// sensor holds the overlaps of a sensor shape.
type sensor struct {
	shapeId int

	// hits holds the fast shapes that passed through the sensor in this step.
	hits []visitor

	// previous and current hold the overlaps of the last two steps, in the
	// order of the shape ids.
	previous []visitor
	current  []visitor
}

func (w *world) createSensor(s *shape) {
	s.sensorIndex = len(w.sensors)
	w.sensors = append(w.sensors, sensor{shapeId: s.id})
}

// destroySensor ends every overlap of a sensor.
func (w *world) destroySensor(s *shape) {
	for _, v := range w.sensors[s.sensorIndex].current {
		w.reportSensorEnd(s, v)
	}
	var movedIndex int
	w.sensors, movedIndex = removeSwap(w.sensors, s.sensorIndex)
	if movedIndex != nullIndex {
		w.shapes[w.sensors[s.sensorIndex].shapeId].sensorIndex = s.sensorIndex
	}
	s.sensorIndex = nullIndex
}

func (w *world) makeVisitorId(v visitor) ShapeId {
	return ShapeId{index1: int32(v.shapeId) + 1, world0: w.worldId, generation: v.generation}
}

func (w *world) reportSensorBegin(s *shape, v visitor) {
	w.sensorBeginEvents = append(w.sensorBeginEvents, SensorBeginTouchEvent{
		SensorShapeId:  w.makeShapeId(s),
		VisitorShapeId: w.makeVisitorId(v),
	})
}

func (w *world) reportSensorEnd(s *shape, v visitor) {
	events := &w.sensorEndEvents[w.endEventIndex]
	*events = append(*events, SensorEndTouchEvent{
		SensorShapeId:  w.makeShapeId(s),
		VisitorShapeId: w.makeVisitorId(v),
	})
}

// canVisit applies the filters of a sensor to a shape.
func (w *world) canVisit(sensorShape, s *shape) bool {
	if !s.isConvex() || s.flags&enableSensorEvents == 0 || s.bodyId == sensorShape.bodyId ||
		!shouldShapesCollide(&sensorShape.filter, &s.filter) {
		return false
	}
	if w.customFilterCallback != nil && (sensorShape.flags|s.flags)&enableCustomFiltering != 0 {
		return w.customFilterCallback(w.makeShapeId(sensorShape), w.makeShapeId(s))
	}
	return true
}

// sensorOverlaps tests a shape in the frame of the sensor.
func (w *world) sensorOverlaps(sensorShape *shape, sensorTransform Transform, s *shape) bool {
	transform := InvMulTransforms(sensorTransform, w.bodySim(&w.bodies[s.bodyId]).transform)
	var buffer [2]Vec3
	proxy := s.proxy(&buffer)
	var points [MaxHullVertices]Vec3
	for i, p := range proxy.Points {
		points[i] = TransformPoint(transform, p)
	}
	proxy.Points = points[:len(proxy.Points)]
	return sensorShape.overlaps(TransformIdentity(), &proxy)
}

// sensorMinRange is the smallest block of sensors for one worker.
const sensorMinRange = 16

// updateSensors finds the overlaps of every sensor and reports the changes.
// The events follow the order of the sensors.
func (w *world) updateSensors(context *stepContext) {
	if len(w.sensors) == 0 {
		return
	}
	workers := w.workerContexts[:w.executor.activeWorkerCount()]
	for i := range workers {
		workers[i].changedSensors.reset(len(w.sensors))
	}
	w.executor.parallelFor(len(w.sensors), sensorMinRange, sensorTask, context)

	changed := &workers[0].changedSensors
	for i := 1; i < len(workers); i++ {
		changed.union(&workers[i].changedSensors)
	}
	for i := range w.sensors {
		if changed.get(i) {
			sensor := &w.sensors[i]
			w.reportSensorChanges(sensor, &w.shapes[sensor.shapeId])
		}
	}
}

func sensorTask(startIndex, endIndex, workerIndex int, context *stepContext) {
	w := context.world
	changed := &w.workerContexts[workerIndex].changedSensors
	for i := startIndex; i < endIndex; i++ {
		sensor := &w.sensors[i]
		s := &w.shapes[sensor.shapeId]
		sensor.previous, sensor.current = sensor.current, append(sensor.previous[:0], sensor.hits...)
		sensor.hits = sensor.hits[:0]

		// A sensor that is off loses its overlaps.
		if w.bodies[s.bodyId].setIndex != disabledSet && s.flags&enableSensorEvents != 0 {
			w.findVisitors(sensor, s)
		}
		if !slices.Equal(sensor.previous, sensor.current) {
			changed.set(i)
		}
	}
}

func (w *world) findVisitors(sensor *sensor, s *shape) {
	transform := w.bodySim(&w.bodies[s.bodyId]).transform
	visit := func(_ int, shapeId uint64) bool {
		other := &w.shapes[shapeId]
		if w.canVisit(s, other) && w.sensorOverlaps(s, transform, other) {
			sensor.current = append(sensor.current, visitor{shapeId: other.id, generation: other.generation})
		}
		return true
	}
	for i := range w.broadPhase.trees {
		w.broadPhase.trees[i].Query(s.aabb, s.filter.MaskBits, false, visit)
	}

	// A hit can also be an overlap.
	slices.SortFunc(sensor.current, func(a, b visitor) int { return a.shapeId - b.shapeId })
	sensor.current = slices.Compact(sensor.current)
}

// reportSensorChanges compares the two sorted lists of a sensor.
func (w *world) reportSensorChanges(sensor *sensor, s *shape) {
	previous, current := sensor.previous, sensor.current
	for len(previous) > 0 && len(current) > 0 {
		old, now := previous[0], current[0]
		switch {
		case old == now:
			previous, current = previous[1:], current[1:]

		// Both can have the same slot, when a new shape took it.
		case old.shapeId <= now.shapeId:
			w.reportSensorEnd(s, old)
			previous = previous[1:]
		default:
			w.reportSensorBegin(s, now)
			current = current[1:]
		}
	}
	for _, v := range previous {
		w.reportSensorEnd(s, v)
	}
	for _, v := range current {
		w.reportSensorBegin(s, v)
	}
}

// GetSensorEvents returns the shapes that entered or left a sensor in the last
// step. The sensor and the shape both need [ShapeDef].EnableSensorEvents.
// The slices are valid until the next step or [WorldId.RestoreFromSnapshot].
func (id WorldId) GetSensorEvents() SensorEvents {
	w := getWorldFromId(id).mustBeUnlocked()
	return SensorEvents{
		BeginEvents: w.sensorBeginEvents,
		EndEvents:   w.sensorEndEvents[1-w.endEventIndex],
	}
}

// IsSensor reports whether the shape is a sensor.
func (id ShapeId) IsSensor() bool {
	_, s := readShape(id)
	return s.sensorIndex != nullIndex
}

// EnableSensorEvents turns the sensor events of the shape on or off. It works
// for a sensor and for a shape that visits one. The next step reports the
// overlaps that begin or end.
func (id ShapeId) EnableSensorEvents(enable bool) {
	w, s := readShape(id)
	w.mustBeUnlocked()
	w.record(opShapeEnableSensorEvents, &id, &enable)
	s.setFlag(enableSensorEvents, enable)
}

// AreSensorEventsEnabled reports whether the shape has sensor events.
func (id ShapeId) AreSensorEventsEnabled() bool {
	_, s := readShape(id)
	return s.flags&enableSensorEvents != 0
}

// GetSensorOverlaps returns the shapes that overlapped the sensor in the last step,
// or nothing when the shape is not a sensor. A shape can be gone since then, so
// check each id with IsValid.
func (id ShapeId) GetSensorOverlaps() []ShapeId {
	w, s := readShape(id)
	w.mustBeUnlocked()
	if s.sensorIndex == nullIndex {
		return nil
	}
	visitors := w.sensors[s.sensorIndex].current
	ids := make([]ShapeId, len(visitors))
	for i, v := range visitors {
		ids[i] = w.makeVisitorId(v)
	}
	return ids
}
