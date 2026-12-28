# API review: offsets and features

*Unit 10D, draft; unit 10L2 implemented it (README.md, section 11, has what differs and what is left). Namespaces `Kerf.Offsets` and `Kerf.Features`, in ModelingAlgorithms. Engine: `Kerf.Engine.Offsets`
(BRepOffset, BRepOffsetAPI's offsets, BiTgte, MAT, MAT2d, BRepMAT2d, Bisector) and `Kerf.Engine.Features` (BRepFeat,
LocOpe, Draft, BRepOffsetAPI_DraftAngle).*

## Main types

New: `OffsetOperations`, `OffsetOptions`, `JoinKind` (Arc, Tangent, Intersection; from `GeomAbs_JoinType`),
`Offset2DOptions`; `FeatureOperations`, `DraftOptions`, `ExtrudeUntilOptions`,
`SplitFacesOptions`.

```csharp
public static class OffsetOperations   // extension members on Shape, Face, Wire
{
    // BRepOffset_MakeOffset / BRepOffsetAPI_MakeOffsetShape: every face moved by distance
    public static Result<ShapeWithHistory<Shape>> Offset(Shape shape, double distance, OffsetOptions? options = null,
                                              IProgress<double>? progress = null, CancellationToken cancellationToken = default);
    // BRepOffsetAPI_MakeThickSolid: a hollow solid, the given faces removed as openings
    public static Result<ShapeWithHistory<Solid>> Hollow(Solid solid, IEnumerable<Face> openings, double thickness, OffsetOptions? options = null, …);
    // BRepOffset_MakeOffset with thickening: a face or shell made a solid
    public static Result<ShapeWithHistory<Solid>> Thicken(Shape faceOrShell, double thickness, OffsetOptions? options = null, …);
    // No OCCT class: whether a shape's faces cross or touch away from what they share (decision 88806)
    public static Diagnostic? CheckFacesMeet(Shape shape);
    // BRepOffsetAPI_MakeOffset: planar wires and faces offset in their plane
    public static Result<ShapeWithHistory<Shape>> Offset2D(Shape wireOrFace, double distance, Offset2DOptions? options = null);
}

public sealed record OffsetOptions
{
    public static OffsetOptions Default { get; } = new();
    public double Tolerance { get; init; } = 1e-4;
    public JoinKind Join { get; init; } = JoinKind.Arc;
    public bool Intersection { get; init; }
    public bool RemoveInternalEdges { get; init; }
}

public sealed record Offset2DOptions { public JoinKind Join { get; init; } = JoinKind.Arc; public bool Open { get; init; } }

public static class FeatureOperations
{
    // BRepOffsetAPI_DraftAngle
    public static Result<ShapeWithHistory<Shape>> Draft(Shape shape, IEnumerable<Face> faces, Direction3D pull, Angle angle,
                                             in Plane3D neutralPlane, DraftOptions? options = null);
    // BRepFeat_MakeDPrism: a profile on a face extruded with a taper up to a face, or through all
    public static Result<ShapeWithHistory<Shape>> ExtrudeUntil(Shape shape, Face profile, Face sketchFace, double taper,
                                                    ExtrudeUntilOptions options);   // Until: Next, Last, Face; Fuse or Cut
    // BRepFeat_SplitShape: faces split by wires or edges lying on them
    public static Result<ShapeWithHistory<Shape>> SplitFaces(Shape shape, IEnumerable<(Face Face, Shape Splitter)> splits);
}
```

- **The side of a planar offset:** a closed wire, or a face's outer wire, goes outwards for a positive distance and
  inwards for a negative one, whichever way it winds; an open wire with `Open` goes to its right as it runs, seen from
  the side its plane (or face) faces, for a positive distance, and to its left for a negative one. One circle or arc
  follows the same rule (#1760, decision 2967). A wire offset on a plane face with no wire of its own (`Offset2D(wire,
  distance, plane)`) goes where the face made of the wire would send it; OCCT lost the sign there (decision 2967).
- **Diagnostics:** `offset.self-intersection`, `offset.unknown-error`, `offset.not-planar`, `offset.not-at-distance`,
  `offset.crosses-itself` and `offset.wrong-side` (2D),
  `offset.c0-geometry` (OCCT's `BRepOffset_Error` values, by name); `feature.draft-face-failed` (with the face),
  `feature.no-limit-face`; the warning `feature.history-incomplete` (an extrusion made by Kerf's own Boolean, decision 3139).

## Examples

```csharp
Solid shelled = OffsetOperations.Hollow(box, [topFace], thickness: -2).Value;   // negative: inwards
```

```csharp
var thick = OffsetOperations.Thicken(surfaceFace, 1.5, new OffsetOptions { Join = JoinKind.Intersection });
```

```csharp
Shape outline = sketchFace.Offset2D(3, new Offset2DOptions { Join = JoinKind.Intersection }).Value;
```

```csharp
var drafted = FeatureOperations.Draft(part, sideFaces, Direction3D.Z, angle: Angle.FromDegrees(3), basePlane);
```

```csharp
var boss = FeatureOperations.ExtrudeUntil(part, profileFace, sketchFace, taper: 0,
                                          new ExtrudeUntilOptions { Until = Until.Next, Fuse = true });
```

## From OCCT.NET

| Today | Kerf |
|---|---|
| `BRepOffset_MakeOffset.Initialize(shape, amount, tol, BRepOffset_Skin, inter, selfInter, join…)`, `MakeOffsetShape()` | `OffsetOperations.Offset` with `OffsetOptions`; no mode and no `selfInter`, which OCCT takes and doesn't use. A solid's face moved past the radius of a hollow bend in it, which OCCT returns folded over itself, has the fold cut away along its crease, or is refused with `offset.too-large` (decisions 87501 and 87502); a face or shell offset alone has it cut away too, so one face can become two, or is made folded with that code as a warning. A shape moved or turned is offset as where it was made (OCCT refused a moved pointed cone or sphere, and put a moved cone's offset apex unmoved: decision 2817); a shape placed by a reflection (a mirroring `Placement`, its own or a compound's part's) is offset by `Offset`, `Thicken`, `ThickSolid` and `Hollow` as its mirror image, as `Mirrored` makes it, its history and the faces a diagnostic names its own; a face placed by a reflection inside a shell or solid is refused with `kerf.invalid-input` (decision 2817) |
| `BRepOffsetAPI_MakeThickSolid.MakeThickSolidByJoin(…)` | `Hollow`, or `ThickSolid` for any shape; both checked for size, as `Offset` is (`OffsetVolumes.Check`, decisions 1918 and 1947), for a face moved past the centre it curves about and kept (`offset.too-large`, decision 2581), and for a face whose offset was left out (`offset.face-left-out`, `OffsetVolumes.CheckFaces`, decision 2901) |
| `BRepOffset_MakeOffset` with `MakeThickSolid` on a face | `Thicken`; a face thickened towards a centre it curves about by its radius or more is refused first, saying the most that fits (`offset.too-large`, decision 2578); the result is checked for size against a reach worked out from its geometry, and one wrong where a face comes to a cone's apex is built again with that cone split in two halves, failing with `offset.cone-apex` only where that is wrong too (decision 2709); a cone's side that comes to its apex, thickened towards its axis, is built in those halves too (part of a turn split through its middle), refused (`offset.too-large`) past where its wide end's rim reaches the axis, carrying that as `bound`, or (`offset.cone-apex`) where the halves fail (decision 2818). A thickening is the solid the face, its offset and the strips joining their edges bound, not every point its normals sweep (decision 2818); one across a cone's apex is checked for faces that cross (decision 2817) |
| `BRepOffsetAPI_MakeOffset` (`Init(join, open)`, `AddWire`, `Perform(amount)`) | `Offset2D` |
| `BRepOffset_Mode` | Nothing: only the skin is built (OCCT's offset takes a mode and uses none), so the options offer no mode; `OffsetMode` was public up to 0.9.0 (decision 2825) |
| `GeomAbs_JoinType` | `JoinKind` |
| `BRepOffsetAPI_DraftAngle` (`Add(face, dir, angle, plane)`, `Build`, `ProblematicShape`) | `FeatureOperations.Draft`; the failing face in the diagnostic |
| `BRepFeat_MakeDPrism` (`Perform(until)`, `PerformUntilEnd`, `PerformThruAll`) | `ExtrudeUntil` with `ExtrudeUntilOptions` |
| `BRepFeat_SplitShape` (`Add(wire, face)`, `Build`) | `SplitFaces` |

**Disappears:** `BRepOffset_Error` and `BRepOffset_MakeOffset.Error()`, `BRepFeat_Form`'s status methods,
`LocOpe` (engine only), BiTgte's pipe fillets (engine only).

## Open points

- Two namespaces for one review: offsets change every face; features are local edits. Merge into `Kerf.Features` if
  the owner prefers fewer namespaces.
- `Hollow` is build123d's "offset with openings" and OCCT's "thick solid"; the name follows the result.
