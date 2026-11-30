- **Fixed: a 2D fillet's failure named the corner "VERTEX REVERSED"** (kernel decision 12301). `Operations.Fillet` with
  vertices, `Face.Fillet2D` and `Wire.Fillet2D` wrote a vertex into their messages as its own text, OCCT's shape type and
  orientation ("The corner at VERTEX REVERSED can't be filleted with a radius of 6."). They now name it by its point, in
  the object's own place, and say why: "The corner at (5, -5, 0) can't be filleted with a radius of 6: no arc of that
  radius touches both of its edges within their lengths, so the radius is too large for them…". The messages of a wire
  that isn't planar, a vertex not on the wire, `Plane.ShiftOrigin(Vertex)` off the plane and `new Axis(Edge)` of a
  degenerate edge, which did the same, are reworded too.
- **Breaking: `Wire.Fillet2D` at an open wire's end fails with `modeling.fillet-failed`** (kernel decision 12301), saying
  it is an end and not a corner, where it threw `ArgumentException` ("Vertex must connect exactly two edges"); so does a
  vertex the wire runs through more than once. `Operations.Fillet` skips an open wire's ends, as before.
  **What a caller does:** catch `ModelingException`, not `ArgumentException`, if it fillets an open wire's ends itself.
