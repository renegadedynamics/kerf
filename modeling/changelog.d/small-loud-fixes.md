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
- **Fixed: a 2D fillet given a closed edge's seam failed** (kernel decision 12304). A circle's, a whole ellipse's or a
  closed spline's one vertex was refused (an `ArgumentException`, "Vertex must connect exactly two edges"), so `Operations.Fillet` of a sketch with a round hole, given all its vertices, failed as a
  whole. A seam the edge runs smoothly through is no corner and is left as it is; the sketch has its corners rounded and
  the hole unchanged. A closed edge that turns a corner at its seam fails with `modeling.fillet-failed`, saying the
  fillet needs two edges there.
- **A 2D fillet's radius too small to build says what builds** (kernel decision 12304): it failed with
  `construction.disconnected-wire`, blaming the wire. It now fails with `modeling.fillet-failed`, saying why and naming a
  radius shown to build at that corner ("A radius of 2E-06 was shown to build there."), or that no larger radius tried
  built. The message of a fillet that would leave a closed wire open no longer says a smaller radius may build: at every
  corner of a 10 square 4.9999999 and 5.0000001 both give it, and 5 builds; it now names a larger radius shown to build
  there where one is found.
- **A 2D fillet that all but uses an edge up says so** (kernel decision 12304, round 4): 9.9999995 at a 10 square's corner
  built a wire with two edges 5e-7 long, under the tolerance; a 10 by 2 rectangle's right corners at 0.9999999 were
  said to be "so small". Each edge the fillet trims is now measured, and a radius that would leave a piece shorter than
  the tolerance, or bring an end of its arc within it of another vertex, fails with `modeling.fillet-failed` naming the
  edge; a radius is called too small only where a larger one was shown to build.
- **A 2D fillet past an edge's end says it overruns it** (kernel decision 12304, round 5): 10.0000001 at a 10 square's
  corner was said to fall "1E-07 from the vertex … all but used up"; it now says its arc would end past the edge's far
  end, by how much. The amounts in these messages are printed to six figures.
- **A 2D fillet's overrun of a curved edge is measured along it** (kernel decision 12304, round 6), with the kernel's
  `Edge.LengthAlong`, not the straight line, which on an arc falls short and past half a turn isn't monotone.
- **A 2D fillet whose kernel step fails says so plainly** (kernel decision 12304, round 7): `modeling.fillet-failed`,
  naming the corner, in place of the kernel engine's own words.
- **A fault in a kernel step of a 2D fillet reaches the caller** (kernel decision 12304, round 8): the fault's diagnostics
  follow `modeling.fillet-failed` in the failure, which says it was a fault in the kernel, where they were only the
  inner exception.
- **A fault met while a 2D fillet tries a larger radius is reported as that** (kernel decision 12304, round 9): the asked
  radius's own failure first, then a notice of the radius being tried, then the fault's details.
- **The notice of a fault met while a 2D fillet tries a larger radius has its own code, `modeling.fillet-interrupted`**
  (`ModelingDiagnostics.FilletInterrupted`, kernel decision 12304, round 10); a bug is classified by the kernel's one list,
  which takes an argument out of range as one too.
