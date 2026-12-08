### Every public angle is an `Angle` (unit ANG)

**`Kerf.Geometry.Angle`** is new: an angle held as the number it was made from, with its unit (decision 41001). It is
made only by `Angle.FromDegrees(d)` and `Angle.FromRadians(r)`, and read only by `.Degrees` and `.Radians`; there is no
conversion to or from a number. It reads back exactly in the unit it was made in, equality and order go by radians, and
`ToString()` prints its own unit ("30°", "0.5 rad"). `Zero`, `RightAngle`, `HalfTurn` and `FullTurn`; `+`, `-`, `*`,
`/` (a result that isn't finite throws); `Wrapped()` and `WrappedSigned()`. `Zero` (and `default(Angle)`) is a
zero with no unit, which takes the unit of what it is added to or subtracted from, so `Zero + Angle.FromDegrees(30)` is
exactly 30°; it prints "0".

**Every public angle in the kernel is an `Angle`**, so a number can't be read in the wrong unit (decision 41002). Every
old call fails to compile rather than run with a wrong number: write `Angle.FromRadians(r)` where a radian number went,
and read `.Radians` where one came back. The numbers the kernel computes with are the same, to the bit:

- rotations: `Rotated(axis, angle)` on every point, vector, direction, axis, frame, coordinate system, conic, surface
  and `Geometry2D`/`Geometry3D`; `Transform3D.Rotation`/`WithRotation`, `Transform2D.Rotation`/`WithRotation`, the
  Euler form `Transform3D.Rotation(sequence, α, β, γ)`;
- measured angles: `AngleTo` on vectors, directions, axes, frames, coordinate systems and lines, `SignedAngleTo`
  (vectors and directions), `Transform2D.RotationAngle`, `ToEulerAngles` (a tuple of `Angle`), `Cone3D.SemiAngle` and
  `ConicalSurface.SemiAngle` (with their constructors and `WithSemiAngle`);
- angular tolerances: `IsParallel`, `IsNormal`, `IsOpposite`, `IsEqual`, `IsCoaxial`, `IsCoplanar`, `Plane3D.Contains`,
  `EdgeCurve.ContinuityWith`, `Tangents2D.Lines`/`LinesAtAngle` (null for `Tolerances.Angular`), `Tolerances.Angular`
  itself, `FilletTolerances.Angular`, `FilletOptions.AngularTolerance`, `FillOptions.AngularTolerance`,
  `SimplifyOptions.AngularTolerance`;
- the mesh and the writers: `MeshOptions.AngularDeflection` and the `AngularDeflection` of `StlWriteOptions`,
  `ThreeMfWriteOptions`, `GltfWriteOptions` (`Angle?`, null for the caller's default, as R1 made them) and
  `ObjWriteOptions` (`Angle`);
- construction: `Primitives.Cone`/`Cylinder`'s `sweepAngle` and `Revolve`'s `angle` (`Angle?`, null for a full turn),
  `SphereOptions` and `TorusOptions`, `ShapeFactory.Arc` and `GeometryOperations.Arc`'s start and end, `Draft` (and its
  `(Face, Angle)` pairs), `ExtrudeUntil`'s taper, `EdgeChamfer.Angle`;
- held in degrees, as before: `Font.ItalicAngle`, `TextOptions.Slant`, `NoteStyle.Rotation` and
  `RenderOptions.FeatureAngle` (`.Degrees` reads the number given).

| Kind | Old | New |
|---|---|---|
| Type | — | `Kerf.Geometry.Angle` |
| Member | `Kerf.Geometry.Tolerances.Angular` (`const double`) | `Tolerances.Angular` (`static Angle`) |
| Retype | every member above, a `double` of radians (or degrees, the last four) | the same member, an `Angle` |

The full list is `docs/name-map/renames/0.11.0.tsv` (`retype` rows); the call sites were rewritten by
`kerf-rename wrap-angles` with `docs/name-map/renames/0.11.0-angles.tsv`, which a program using Kerf can run too.
