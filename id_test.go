package b3

import "testing"

func TestIdsSurviveStorage(t *testing.T) {
	world := WorldId{index1: 0xfffe, generation: 0xfffd}
	if got := LoadWorldId(StoreWorldId(world)); got != world {
		t.Errorf("world: got %v, want %v", got, world)
	}
	body := BodyId{index1: 0x7ffffffe, world0: 0xfffd, generation: 0xfffc}
	if got := LoadBodyId(StoreBodyId(body)); got != body {
		t.Errorf("body: got %v, want %v", got, body)
	}
	shape := ShapeId(body)
	if got := LoadShapeId(StoreShapeId(shape)); got != shape {
		t.Errorf("shape: got %v, want %v", got, shape)
	}
	joint := JointId(body)
	if got := LoadJointId(StoreJointId(joint)); got != joint {
		t.Errorf("joint: got %v, want %v", got, joint)
	}
	contact := ContactId{index1: 0x7ffffffe, world0: 0xfffd, generation: 0xfffffffc}
	if got := LoadContactId(StoreContactId(contact)); got != contact {
		t.Errorf("contact: got %v, want %v", got, contact)
	}
	if !(BodyId{}).IsNull() || body.IsNull() {
		t.Error("only the zero id is null")
	}
}
