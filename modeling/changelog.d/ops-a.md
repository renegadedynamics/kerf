### One shape for an operation (unit OPS-A)

- **Fixed: a chamfer by a distance and an angle has the angle asked on every edge** (decision 66002). It was made as
  a chamfer by two distances, the second `distance·tan(angle)`, which is the asked angle only where the edge's faces
  meet at 90°: on a 60° edge, asking 30° gave 35.1°. It is now the kernel's chamfer by an angle. **Results change on
  edges whose faces don't meet at a right angle**; on right-angled edges they are the same, bit for bit. A 2D chamfer of
  a corner by an angle is still `distance·tan(angle)`, so right only at a right-angled corner.
- **Breaking: a chamfer is one of three forms** (decision 66001, 66003). `Operations.Chamfer(target, edges, distance)`,
  `Chamfer(target, edges, distance, secondDistance, reference?)` and `Chamfer(target, edges, distance, angle,
  reference?)` replace the one form with `secondLength:`, `angle:` and `reference:`, which refused both at once at run
  time; the vertex forms are the same three with `Edge? reference`. `length` is `distance`, `secondLength` is
  `secondDistance`. A distance that isn't finite and above zero, an angle outside (0°, 90°), or an empty selection throws
  `ArgumentOutOfRangeException`.
- **Breaking: the vertex forms are typed by their target:** `Fillet`/`Chamfer` of a `Sketch`'s vertices is a
  `Result<Sketch>`, of a `Curve`'s a `Result<Curve>`, of any other `IShape` a `Result<ModelShape>` as before.
- **Breaking: a single edge or vertex form is gone:** `Fillet(part, edge, r)` is `Fillet(part, [edge], r)`.
- **Breaking: the shorthands are on objects only, and carry their warnings** (decision 66003).

| Before 0.11 | Now |
| --- | --- |
| `part.Fillet(r, edges)` (a kernel `Shape`) | `part.Fillet(edges, r)`, a `Part` |
| `part.Chamfer(d, d2, edges, face, options)` | `part.Chamfer(edges, d, options)`, `part.Chamfer(edges, d, d2, reference, options)` or `part.Chamfer(edges, d, angle, reference, options)`, a `Part` |
| `face.Fillet2D(r, vertices)`, `wire.Chamfer2D(…)` on kernel shapes | `sketch.Fillet2D(vertices, r)`, `sketch.Chamfer2D(vertices, d, d2?, reference?)`, a `Sketch`; on a `Curve`, a `Curve` |
| kernel `Shape`/`Solid`/`Face`/`Wire` `.Fillet`, `.Chamfer`, `.Fillet2D`, `.Chamfer2D` | internal: wrap the shape (`new Part(solid)`, `new Sketch(face)`, `new Curve(wire)`), or use the kernel's `FilletOperations` and `Fillet2DOperations`, which return a `Result` |
| a shorthand threw each warning as an error | its object carries the warnings; it throws only a failure, with that failure's warnings |
| `Operations.Chamfer(t, edges, length: 1, angle: Angle.FromDegrees(30))` | `Operations.Chamfer(t, edges, 1, Angle.FromDegrees(30))` |
