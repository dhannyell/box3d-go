package b3

import "encoding/binary"

// queryRecord collects the results of one query of the world, so that a viewer
// can show them. A nil queryRecord collects nothing.
type queryRecord struct {
	recording *Recording
	op        recordOp
	filter    QueryFilter
	writer    recordWriter

	// The place and the value of the number of results.
	countOffset int
	count       uint32
}

// recordQuery returns nil when the world has no recording.
func (w *world) recordQuery(op recordOp, filter *QueryFilter, values ...any) *queryRecord {
	if w.recording == nil {
		return nil
	}
	q := &queryRecord{recording: w.recording, op: op, filter: *filter}
	id := w.makeWorldId()
	q.writer.values(&id)
	q.writer.values(values...)
	q.writer.values(filter)
	return q
}

// results starts the list of results.
func (q *queryRecord) results() *queryRecord {
	if q != nil {
		q.countOffset = len(q.writer.data)
		q.writer.u32(0)
	}
	return q
}

func (q *queryRecord) hit(values ...any) {
	q.count++
	q.writer.values(values...)
}

// overlap calls the callback, and adds the shape and the answer. A nil callback
// accepts every shape.
func (q *queryRecord) overlap(shapeId ShapeId, callback func(ShapeId) bool) bool {
	answer := callback == nil || callback(shapeId)
	if q != nil {
		q.hit(&shapeId, &answer)
	}
	return answer
}

// cast returns a callback that also adds the hits and the answers.
func (q *queryRecord) cast(callback CastCallback) CastCallback {
	if q == nil {
		return callback
	}
	return func(hit CastHit) float32 {
		answer := callback(hit)
		q.hit(&hit, &answer)
		return answer
	}
}

// planes adds the planes of one shape.
func (q *queryRecord) planes(shapeId ShapeId, planes []PlaneResult, answer bool) {
	if q == nil || len(planes) == 0 {
		return
	}
	q.hit(&shapeId)
	q.writer.u32(uint32(len(planes)))
	for i := range planes {
		q.writer.values(&planes[i])
	}
	q.writer.bool(answer)
}

// finish writes the record. The values come after the results.
func (q *queryRecord) finish(values ...any) {
	if q == nil {
		return
	}
	q.writer.values(values...)
	if q.countOffset > 0 {
		binary.LittleEndian.PutUint32(q.writer.data[q.countOffset:], q.count)
	}

	r := q.recording
	r.mutex.Lock()
	defer r.mutex.Unlock()
	if q.filter.Id != 0 || q.filter.Name != "" {
		// The tag comes right before its query.
		key := r.tags.add(q.filter.Id, q.filter.Name)
		r.append(opQueryTag, &key)
	}
	start := r.begin(q.op)
	r.writer.data = append(r.writer.data, q.writer.data...)
	r.end(start)
}

// queryTags holds each pair of an id and a name once.
type queryTags struct {
	items []queryTag
	keys  map[uint64]bool
}

type queryTag struct {
	key  uint64
	id   uint64
	name string
}

// maxTagNameLength is the longest name of a query that a recording holds.
const maxTagNameLength = 64

func (t *queryTags) add(id uint64, name string) uint64 {
	key := queryTagKey(id, name)
	if !t.keys[key] {
		if t.keys == nil {
			t.keys = map[uint64]bool{}
		}
		t.keys[key] = true
		t.items = append(t.items, queryTag{key: key, id: id, name: name[:min(len(name), maxTagNameLength)]})
	}
	return key
}

// queryTagKey is never zero.
func queryTagKey(id uint64, name string) uint64 {
	var idBytes [8]byte
	binary.LittleEndian.PutUint64(idBytes[:], id)
	return max(hashBytes(hashBytes(fnvOffsetBasis, idBytes[:]), name), 1)
}

func (t *queryTags) write(w *recordWriter) {
	w.u32(uint32(len(t.items)))
	for i := range t.items {
		w.values(&t.items[i].key, &t.items[i].id, &t.items[i].name)
	}
}
