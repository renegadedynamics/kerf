# API review: properties and measurement

*Unit 10D, draft. Namespace `Kerf.Measurement`, in ModelingAlgorithms. Engine: `Kerf.Engine.Measurement` (BRepGProp,
GProp, BRepBndLib, BRepExtrema, CPnts, GCPnts, LocalAnalysis), `Kerf.Engine.Classification` (BRepClass3d,
BRepClass, TopClass) and `Kerf.Engine.Intersection.CurveSurface`.*

## Main types

New: `MeasureOperations`, `MassProperties`, `MassOptions`, `DistanceResult`, `DistanceSolution`, `ClosestFeatureKind`
(Vertex, Edge, Face), `LineHit`. Values from Geometry: `BoundingBox`, `OrientedBox`.

```csharp
public static class MeasureOperations   // extension members on Shape (and Edge, Face, Solid where they fit)
{
    // BRepGProp: Volume/Surface/LinearProperties
    public static double Volume(Shape shape, MassOptions? options = null);
    public static double Area(Shape shape, MassOptions? options = null);
    public static double Length(Shape shape, MassOptions? options = null);
    public static MassProperties MassProperties(Shape shape, Dimension dimension, MassOptions? options = null);
    // The centre of the faces' area alone: exact for one planar face bounded by lines and circles
    public static Point3D CentreOfArea(Shape shape, MassOptions? options = null);
    // BRepBndLib: Add, AddOptimal, AddOBB
    public static BoundingBox BoundingBox(Shape shape, bool optimal = false, bool useTriangulation = false);
    // The box as far as it is known (decisions 2679, 2798): Known, Measured (to a tolerance), Enclosure or Unknown, with
    // the reason; kept with the shape
    public static ShapeBox CheckedBoundingBox(Shape shape, bool optimal = false, bool useTriangulation = false);
    public static OrientedBox OrientedBox(Shape shape, bool optimal = false);
    // BRepExtrema_DistShapeShape
    public static Result<DistanceResult> Distance(Shape a, Shape b, DistanceOptions? options = null, CancellationToken cancellationToken = default);
    // BRepClass3d_SolidClassifier
    public static Containment Classify(Solid solid, Point3D point, double tolerance = Tolerances.Linear);
    // IntTools_FClass2d: a point of a face's surface, by its parameters (u, v), against the face
    public static Containment Classify(Face face, Point2D parameters, double tolerance = Tolerances.Linear);
    // The same for many points of one face, its wires sampled once for them all (decision 3025); safe between threads, and
    // kept only by its holder: hold one while asking a face many points, then let it go
    public static FaceParameterClassifier ParameterClassifier(Face face, double tolerance = Tolerances.Linear);
    // Kerf (decisions 3223 to 3228): every place an edge meets a face within T, each a crossing, touch or stretch with
    // its extent, certified by subdivision on the tolerance band, not sampled; never a partial answer (see below)
    public static Result<ImmutableArray<EdgeFaceMeeting>> FindMeetings(Edge edge, Face face, MeetingOptions? options = null);
    // BRepIntCurveSurface_Inter: where a line meets the faces, sorted along the line
    public static ImmutableArray<LineHit> Intersect(Shape shape, in Line3D line, double tolerance = Tolerances.Linear);
    // How far along an edge, from one of its vertices, the point of its curve nearest a point lies, along the curve
    // (for any curve), more than the edge's length past its far end, less than nought back past the vertex; null where
    // the edge has no curve (decision 2884: how much of an edge a 2D fillet or chamfer leaves)
    public static double? LengthAlong(this Edge edge, Vertex from, Point3D point);
}

public sealed record MassProperties
{
    public double Mass { get; init; }                         // volume, area or length, by Dimension (density 1)
    public Point3D CentreOfMass { get; init; }
    public Matrix3x3 Inertia { get; init; }                   // about the centre of mass
    public (double I1, double I2, double I3) PrincipalMoments { get; init; }
    public (Direction3D A1, Direction3D A2, Direction3D A3) PrincipalAxes { get; init; }
    public double RadiusOfGyration(in Axis3D axis);
    public double MomentOfInertia(in Axis3D axis);
}

public enum Dimension { Length = 1, Area = 2, Volume = 3 }
public sealed record MassOptions { public double Tolerance { get; init; } = 1e-6; public bool SkipShared { get; init; } public bool UseTriangulation { get; init; }
                                   public bool OnlyClosed { get; init; } public bool? ParallelVolumes { get; init; } }

public sealed record DistanceResult
{
    public double Value { get; init; }
    public ImmutableArray<DistanceSolution> Solutions { get; init; }   // each: points on a and b, their supports and parameters
    public bool IsInnerSolution { get; init; }                         // a point of one inside the other (a solid)
}
public readonly record struct DistanceSolution(Point3D OnA, Point3D OnB, ClosestFeatureKind SupportA, Shape SupportShapeA,
                                               ClosestFeatureKind SupportB, Shape SupportShapeB);
public readonly record struct LineHit(Point3D Point, double LineParameter, Face Face, double U, double V, Containment State);
```

- Volume, area and length are plain `double`s, not results: OCCT's integration can't fail on a valid shape; on an
  invalid one the number is what it is. Distance can fail (no solution, a degenerate input), so it is a `Result`.
- A distance's `Solutions` hold each place the minimum is reached, the first being the one OCCT gives first. Between
  two edges whose curves go to OCCT's curve–curve search (an offset curve, an ellipse against anything but a line or
  circle, a B-spline), that search can step past a place (OCCT #305: two crossings, one found); where it may have,
  the places the minimum could still be reached are bounded by the curves' speeds and each one it didn't reach is
  searched again, its minimum added after those found (decision 2643). Where the minimum is reached all along a
  stretch (parallel edges), the stretch's ends or one point of it stand for it, as natively.
- A point's (a vertex's) distance to a face whose extrema OCCT samples (a B-spline or Bézier surface, a revolution or
  extrusion of a spline, an offset surface) is searched to the end: OCCT's grid can step over a narrow basin (a rational
  curve revolved about an axis it touches gave 2.14 for 0.00046), so the face is searched by branch and bound over its
  parameters, with bounds from its poles, and a point nearer than OCCT's is put in place of OCCT's (decision 2735). A
  plane, cylinder, cone, sphere or torus, and a sweep of a line or conic, are solved in closed form and not searched.
  Where a face near enough to be nearer couldn't be searched to the end (its surface's derivatives can't be bounded, a
  periodic B-spline or an offset seen from between it and its basis, or the search didn't settle), the result carries
  the warning `measurement.distance-unproven` (`MeasurementDiagnostics.DistanceUnproven`), its value `found` the distance
  returned, which is real, and `lower` the least it may be (decision 2736). An edge's or face's distance to a face is
  OCCT's, not searched (decision 2739).
- `Uncertainty` is how far below `Value` the least distance may be, as the method that settled it proves (decision
  2795): the deflection (at least 1e-7) where the near pairs are settled in closed form (two planes; lines and circles
  but two skew circles; a line or circle against a plane, cylinder or sphere, a line not parallel to a plane by its
  ends; a whole sphere; cylinders by their axes; coaxial cylinders and cones, and a cone a plane can't face; a point
  against a face; a thread's flanks, crests and roots, ruled helicoids of one screw, and the helices, edges, coaxial
  cylinders and cones and planes square to the axis that meet them, by the screw that carries them into themselves,
  decision 2750), at least twice the model's tolerance (2e-7) where a solid was classified against (twice the solids'
  largest edge or vertex tolerance where the value is within that, decision 2751), and up to a thousandth of the value
  where a pair is proved only to that share (free-form faces, spline edges, a cone against most things, two skew
  circles, whose extrema OCCT iterates to, a distance reached all along a curve; threads of other pitches, hands or
  axes). A Ø5.6 pin in a Ø6 hole: 0.2, allowance 2e-7. An M8 bolt in its tapped hole, built as Swarf builds them with
  allowances of 0.2 on each diameter: 0.0998717, allowance 2e-7; with a lead-in and a chamfered tip the allowance is the
  distance the section edges keep from the flanks they lie on, proved (up to about 5e-6).
- A vertex of one shape inside a solid makes the distance 0, `IsInside` true, and the vertex the solution. The solid is the
  other shape itself or any one it holds, at any depth of a compound or in a composite solid, each looked in by itself, so
  against a part of Kerf.Modeling (a compound) the answer is its solid's (decision 82451). OCCT looks inside only a shape
  that is itself a solid, and in a composite solid finds only some of its solids' insides. A cavity is outside its solid;
  faces and shells that no solid holds have no inside. Nor has a solid held that bounds no finite region (turned inside out,
  its shell not closed, a half-space): it is only its faces, so one faulty solid doesn't put all that is round it inside,
  though given by itself it holds what is outside it. A solid held whose faces lie edge to edge but share no edges isn't
  closed: sew it. Only vertices
  are looked for: an edge or a face that runs into a solid with no vertex inside is 0 by the crossing, `IsInside` false. OCCT
  classifies the vertices with a tolerance of 0.001, so one up to that far inside was given its distance to the
  boundary, up to 0.00099; a vertex within 0.001 of the boundary is now classified again at the model's tolerance
  (1e-7, or an edge's or vertex's own where the point is within it), and inside by more is inside (decision 2792).
  One the classifier can't decide there gives its distance with `measurement.distance-unproven`, `lower` 0: the shapes
  may overlap.
- An area or volume with a `Tolerance` (the default, 1e-6) is right to it on every face and in the whole: each face that
  isn't a plane, cylinder, cone, sphere or torus is integrated again ten times finer and the finer kept where they differ
  by more than the tolerance (or 1e-10, where that's finer), its centre and inertia too where they're wanted; the
  integration breaks at every knot of the surface (an offset's, extrusion's or revolution's basis's too, whatever its
  continuity there), at points graded towards the ends of a rational span whose weights differ widely, and where a
  boundary crosses the surface's spans; and the whole is measured again ten times finer where the faces' differences from
  the figures that confirmed them could add up to more than half the tolerance of it (decisions 2455, 2456, 2978 to
  2980). A spline's short span (0.995 to 1 of a cubic, 1e-5 of a revolved polyline) or an extreme weight (1e8) was left
  out of the figure before, by up to 79%. With `UseTriangulation`, a face that carries a mesh is measured on it and any
  other as the tolerance says (decision 2981). Where nothing confirms a face, or a face's boundary can't be read, every
  measure fails with `measurement.accuracy-unconfirmed` (`MeasurementDiagnostics.AccuracyUnconfirmed`), naming the face and why:
  `IntegrateVolume`, `IntegrateArea`, `IntegrateLength` and `CenterOfArea` return a `Result` (decision 3008; before 0.11 they
  threw an `ArithmeticException`), as `Measure(dimension, options)` returns a failed `Result<MassProperties>` (decision 2460).
  So do `Bounds`, `OrientedBounds`, `Intersect`, `Classify` and `ClassifyPoint`, for what they can meet (a mesh that bounds
  no solid; a fit kept past its tolerance, their warning). The kernel's checks fail on it, never pass. `Tolerance = 0` still asks for
  OCCT's fixed points, unchecked, which miss a short span or an extreme weight's turn as the integration did (a conic
  of weight 1e8 measured 76% low; decision 2983). The figure is the same, but where a face measured so isn't a plane,
  cylinder, cone, sphere or torus, or is bounded by a B-spline or Bézier edge, the result carries the warning
  `measurement.accuracy-unchecked` (`MeasurementDiagnostics.AccuracyUnchecked`), with the values `faces` and `tolerance`
  and the faces (decision 3092). A tolerance of 1 or more is measured by the same fixed points and warns the same way.
  From 1e-3 up OCCT's integration isn't adaptive (its Gauss orders follow the tolerance), so every face, a plane, cylinder,
  cone, sphere or torus too, is confirmed there by an adaptive pass ten times finer (at 9e-4 at the coarsest), and the
  adaptive figure is kept where the two agree: a torus's volume at 0.1 was 12.7% out, a plane bounded by a Bézier's area
  at 0.1 nought, and an extruded ellipse's area from 0.05 up 20.6% out, silently (decision 3094).
- Volume, area, centre and moments are those the faces bound with every edge closed across its tolerance (decisions
  3407, 3408): a face is integrated within its curves on its surface, and where an edge's tolerance grew (above 1e-7,
  used by two faces) the ruled strip from each face's boundary along it to the edge's curve in space, and the tetrahedra
  at its ends to its vertices, are added, integrated to a hundredth of the tolerance of the whole. So the figure is the
  same about every point; the faces alone moved with it (a plate of holes at a scale of 1e-3 split by a tilted plane,
  edges 1.85e-5, measured 5e-4 to 9e-4 low). Edges within 1e-7 add nothing, and such shapes measure as before. A shape
  holding a solid or a closed shell beside faces that don't close (an edge one face uses and no other) fails
  `measurement.accuracy-unconfirmed` where they move the volume by more than the tolerance over its extent (decision
  3409: NIST's CTC-05 and its loose face, 1.06%); open faces or shells alone keep OCCT's convention, their cones about
  the origin of the shape's frame. The engine's own callers (the Boolean check, `IntegrateVolumeOrThrow`) read the faces'
  figure, as before.
- A frozen shape's volume with the default options, at no placement, is kept with its shape and read back by the next
  `IntegrateVolume` of it with those options, and by the Boolean check (decision 3020): the same integration of the same
  faces, so the same bits, and a Boolean's result, which its check measured, isn't integrated again. The check takes a
  solid moved or turned to have its shape's volume at home. A caller that sets `ParallelVolumes`, or a parallel scope, is
  given an integration as asked.
- Edge lengths along a parameter (`GCPnts_AbscissaPoint`) are on `EdgeCurve` (topology.md): `Length()`,
  `ParameterAtLength`. They break at every knot of the curve as the integration does (decision 2986), and
  `ParameterAtLength` gives a parameter within the range for any length that doesn't run past the end; a length past
  the end runs on along the curve, and where that search comes back within the curve it throws with
  `MeasurementDiagnostics.LengthPastEnd` (`measurement.length-past-end`, a kernel failure; decision 2988). A spline's search
  may be held at its end, and then the end itself is returned: a length past the end isn't sure to land past it. So in
  Kerf.Modeling, `Edge.PositionAt` past 1 can give the end (its full round reads the end there). `TrimToLength` past
  what the edge has beyond its start refuses with `measurement.length-past-end`, naming both lengths (decision 2970),
  where it gave the edge's whole rest, shorter than asked. From outside the range, or along a periodic curve, it walks as
  OCCT does.

## Where an edge meets a face (decisions 3223 to 3228, 3230 and 3231)

`edge.FindMeetings(face, options)` gives every place where the edge's curve comes within `MeetingOptions.Tolerance`
T of the face as trimmed, its edges included. Left unset, T is the caller's default: 1e-7 here, 1e-6 for Kerf.Modeling's
`ReferencePoints.Intersections`. The name keeps it apart from the Boolean `Intersect`, which makes a shape.

- **Complete and bounded.** Every place within T is in a meeting; no meeting reaches further than 1.1T from the face,
  except where `CountEdgeTolerances` (the default) lets the face reach an edge's or vertex's own larger tolerance, as the
  point classifier and the solid classifier take it: such a meeting is flagged `OnBoundary`. `CountEdgeTolerances = false`
  keeps strictly to T; then a run near the surface within such a tolerance of its edge fails `-undecided`, as the point
  classifier can't answer strictly there.
- **Distance.** A `MeetingEnd.Distance` is the surface's where the point's nearest place on it is in the face (inside a
  run the classifier put in the face, or, near the face's edges, where the classifier puts the point on the face within
  1% of T of that distance), else the nearest edge's or vertex's, which bounds it above. `NearTolerance` says no place
  of the meeting was found within T.
- **Kinds.** A run longer than `StretchLength` (1000 × T, measured along the curve) is a `Stretch`, with its nearest
  place and its side at its two ends: within T throughout, crossings inside it mean nothing. A shorter run is cut at
  each sign change of the signed distance that can be proved, one `Crossing` each; with none it is a `Touch`. An exact
  tangency, the signed distance within rounding of nought, is a `Touch` with its measured extent: two crossings less
  than about 1e-13 of the curve's size deep (1e-16 at a size of 1e-3; the rounding) can't be told from it. Where the depth limit stops
  the separation first, the touch carries `MayBeTwoCrossings` and the warning `measurement.intersection-may-be-two`.
  Where it stops with certain signs of opposite kinds at the two ends, the run crosses an odd number of times, and it is
  one plain `Crossing` with no warning: three or more crossings within the rounding read as one.
  `OnBoundary` is for the edges and vertices that bound the face: a seam, with the face on both sides, cuts a run but
  doesn't bound it.
- **How.** The curve is cut into exact rational Bézier pieces (lines, conics, Bézier and B-spline curves, a periodic
  one's range past its period included), each taken from a point of its own, so the rounding is that of its size, not
  of its distance from the origin. Each "within x of the surface" is a sign condition on polynomials of the piece's
  homogeneous coordinates (plane, cylinder, sphere, cone, ring torus), decided over the whole piece from its Bernstein
  coefficients, with their rounding bounded; a piece not yet decided is clipped to where its polynomials' hulls may still
  change sign, or halved. The face's edges and vertices give tubes the same way (an edge with only a curve on a plane
  by that curve's exact 3D form); between them, a run near the surface is wholly in the face or wholly out, and one call
  of the point classifier says which. A run along one of the face's own edges (or an edge shared with it) is in at
  once. Nothing is sampled, and OCCT's curve–surface intersection isn't used.
- **Freeform faces and offset curves** (decisions 3230 and 3231). B-spline, Bézier, extrusion and revolution faces
  and offset faces over them are taken as exact rational Bézier patches over the face's parameter box; a piece is out
  where every patch part is further than T from its hull, in where a straight track between its ends' feet on the
  surface keeps it within 1.03T by a second-order bound. Seams and poles are handled (a part at a pole is halved only
  across it). On a trimmed face, the classifier's one call per run needs the surface within 1.06T of the run to be one
  sheet: shown by convexity of the distance over the near parameters, else `-undecided` (a pole, crease or fold within
  about T inside a trimmed face). An offset curve is taken as rational approximations with a certified distance bound,
  made again closer for each halved part. Kinds are read by judging each piece apart from the surface (one sign) or
  transversal to it (one crossing at most); each run judges at most 256 pieces, so a curve lying along the surface (an
  iso curve) ends in milliseconds rather than at the work limit.
  Distances and sides here are from the nearest point found on the surface (Newton from the nearest patches): its
  distance is an upper bound. Freeform steps are counted at what they cost, and a freeform face's default work limit
  starts from 200,000 (about a quarter of a second on a small face) in place of 20,000, plus 200 per patch, still at
  most 2,000,000, which a call reaches in 2 to 3 s (a curve lying along a face of 30 × 30 to 60 × 60 bumpy patches may
  be refused at the default limit in about a second and answer at the most; one along 120 × 120 or more is refused there).
  The default limit ended within 2.5 s in every case tried; a limit of 2,000,000 set by the caller can take about 20 s (a curve beside a
  bicubic face far from the origin), so a UI thread should keep the default.
  A depth limit on a freeform face within the precision envelope says so: the surface there turns back on itself, comes
  to a point or lies along the curve within about T, or the curve runs beside one of the face's edges within that edge's
  own larger tolerance (named). A side is never read from a part of the surface not shown to be one sheet (the tip of a
  fold, or a part lying over itself): the call fails `-undecided` there, as it does, natural face or trimmed, where the
  curve passes between two sheets within about 2T of each other. A surface that winds round an axis within a few T of
  the curve (a feature about 1T to 3.5T across, such as a ramp of that radius with its turns within about 2T) is
  answered where the surface near each part of the curve can be shown one sheet over a plane, and refused
  (`measurement.intersection-unsettled` or `-undecided`) where it can't: a curve crossing two turns within T of each
  other is refused (decision 92801). An offset's surface near a pole is refused the same way. Nor is a side read across a
  part of the curve whose near surface reaches a natural (untrimmed) edge of the face, neither a seam nor a pole, unless
  the surface there is shown to lie on the inner side of every tangent of that edge: a natural edge that turns back on
  itself within about T (a notch, a re-entrant corner at a knot or at a pole, an inward bulge) could let the side jump
  with no surface between. Only straight edges pass in practice (a curved one's control points overshoot its tangents),
  so a crossing within about T of a curved natural edge is answered only where the walk's pieces come away from the
  edge. Where it isn't shown, that part is halved on, else refused (`-unsettled` or `-undecided`); an offset surface's
  natural edge is always treated so (decision 93701). **A known limit:** a notch is covered only where it is in a
  natural edge; where the near surface's region in parameters ends inside the face, that the surface goes on past it is
  decision 92801's argument, not checked, and a surface that folds away within about T just past it is not ruled out. A
  `Crossing` away from the face's bounding edges and vertices is never `NearTolerance`, and its distance is no more than
  its located crossing's reach. A curve lying along the surface is a `Stretch` where its run is longer than `StretchLength`; a shorter one,
  or one whose walk runs out of its budget, is a `Touch` with `MayBeTwoCrossings` and the warning.
- **Failures, never partial answers.** `measurement.intersection-unsettled` where the work limit (20,000 + 200 per
  piece, edge and vertex, at most 2,000,000, a few seconds; `WorkLimit`) or the depth limit (a tolerance finer than
  double precision can tell at the coordinates' size, past the precision envelope below) is reached, each named as
  such; `-undecided` where the point classifier can't decide (or, on a freeform face, where the surface near the
  curve can't be shown to be one sheet); `-unsupported` for a curve or surface not yet certified (a cone face across
  its apex; spindle tori; offsets of offsets; a face edge with no 3D curve on a face that isn't a plane; a freeform face
  whose edges' curves on it have no exact form).
- **Work.** Everything is counted: reading the face's edges and vertices (each once, even on a face of 40,000 holes),
  every halving or clipping, every lookup of the tubes a place is in, each call of the point classifier, which counts
  what it looked at (4 units and one for every 8 edges, vertices, polygon points and tree nodes: about 20 units, 3 to
  10 µs, for a point inside a plate of 40,000 holes, its trees finding those near the point; about a quarter of the
  edges inside a face bounded by one wire of many edges, each of whose polygon's points it tests), the classifier's
  making, once a call (a unit an edge and vertex, whether it was made in the call or kept), and each exact distance from
  the face, which counts in proportion to its edges (4 + a third of them), as its time is. So the default limit bounds a
  call to a few seconds, and a face of many holes costs its reading and a little a run: with the default limit,
  wobbles of 2,000 to 4,000 spans (1,001 to 2,001 runs inside the face) over plates of 4,900, 10,000, 19,881 and
  40,000 holes answer in 0.3 to 1.3 s, and a wobble inside a 50,000-gon or a 200,000-gon fails in 2 s or less. A
  call that reaches the limit fails, `-unsettled`, and the message says raising `WorkLimit` may let it answer.
- **Precision envelope.** Doubles decide where the coordinates of the curve and of the face's edges near it stay below
  about 1.5e13 T (T = 1e-7: coordinates to 1.5e6) and the curve and those edges are shorter than about 5e11 T (T = 1e-7: a
  length of 5e4). This is guidance, not a refusal: past it many cases still decide (a curve far from anything hard), and
  the rest reach the depth limit in milliseconds, `-unsettled`. The depth limit's message gives both ratios, and past the
  envelope names the cause, with values `tolerance` and `needed` (the least tolerance within it): "the tolerance 1E-07 is
  too fine for coordinates of size 3.89E+06 (…; T ≥ 2.6E-07 is within, or the shapes moved nearer the origin)".

## Examples

```csharp
double volume = part.IntegrateVolume().Value;                  // .Value throws the failure, with its code
Point3D centre = part.MassProperties(Dimension.Volume).CenterOfMass;
```

```csharp
BoundingBox box = part.Bounds(optimal: true);
Console.WriteLine($"{box.Size.X} × {box.Size.Y} × {box.Size.Z}");
```

A box Kerf can't give tightly is still a box (decision 2977): a face it can't bound is held by its loose box, or by the
whole space (±1e100) where nothing finite is proved (a damaged face with an edge it can't read, a spline continued
through a zero of its weight). Where the box is read as a size, ask `CheckedBounds`, which says what is known
(decision 2679): `Known`, the box; `Enclosure`, a finite box that holds the shape but may be larger by an amount not
known; or `Unknown`, where no finite box is known to hold it (and for a face on a whole plane, which reaches infinity).
`Reason` says why, with the code `measurement.box-fallback`. Where a face's box fell back, Kerf measures it from a fine
mesh of that face (decision 2798): `Measured`, a size to within `Tolerance` on each side (the deflection the mesh is kept
to, about a ten-thousandth of the face's size), holding the shape, its `Reason` the note `measurement.box-measured` saying
the tolerance and whether the mesh's distance from the surface is proven. It stays `Enclosure` or `Unknown` where the
mesh fails, misses its deflection, or can't be kept to a hundredth of the face's size (its edges' tolerances raise the
deflection the mesher keeps it to): a box looser than that is no usable size, so "unknown" is said instead. A face whose
mesh's distance is bounded by sampling rather than proven (an offset) is measured, its note saying "not proven". `Box` gives a known or measured box and throws `measurement.box-unknown`
otherwise, and `Enclosure` throws where no finite box is: an unknown box is never a figure. `Tolerance` is 0 for a known
box and infinite for an enclosure or unknown box. It is worked out once for a shape at a placement and kept with it, and
reading it reports nothing to a scope open round it.

```csharp
ShapeBox box = part.CheckedBounds(optimal: true);
if (box.IsKnown) Console.WriteLine(box.Box.Size);
else if (box.TryGetBox(out BoundingBox size)) Console.WriteLine($"{size.Size} to within {box.Tolerance}: {box.Reason!.Message}");
else if (box.TryGetEnclosure(out BoundingBox within)) Console.WriteLine($"within {within}: {box.Reason!.Message}");
else Console.WriteLine($"size unknown: {box.Reason!.Message}");
```

```csharp
var gap = MeasureOperations.Distance(a, b);
if (gap.TryGetValue(out var d) && d.Value < 0.1) Warn(d.Solutions[0].PointOnA);
```

```csharp
bool inside = MeasureOperations.Classify(solid, probe) == Containment.In;
```

Points asked one at a time of a frozen shape (anything an operation returned) share one classifier, kept with the
shape for the next point: asking many points in a loop costs about one classifier and the points, not a classifier
each. Each point gets what a new classifier would give it (decision 2110).

```csharp
var hits = part.Intersect(new Line3D(eye, viewDirection));      // the faces a ray meets, nearest first
```

## From OCCT.NET

| Today | Kerf |
|---|---|
| `GProp_GProps props; BRepGProp.VolumeProperties(shape, props); props.Mass()` | `shape.IntegrateVolume()` (a `Result<double>`), `MassProperties(Dimension.Volume)` |
| `SurfaceProperties`, `LinearProperties` | `Area`, `Length`, `MassProperties(Dimension.Area/Length)` |
| `props.CenterOfMass()`, `MatrixOfInertia()`, `PrincipalProperties()`, `GProp_PrincipalProps` | `MassProperties` record |
| `BRepGProp_Face` (normals for area integration in the modelling layer) | `FaceSurface.Normal` (topology.md) |
| `Bnd_Box box; BRepBndLib.Add(shape, box)`, `AddOptimal`, `AddOBB`, `Bnd_OBB` | `BoundingBox(…)`, `OrientedBox(…)` |
| `BRepExtrema_DistShapeShape` (`Value`, `NbSolution`, `PointOnShape1(i)`, `SupportTypeShape1`, `ParOnEdgeS1`…) | `Distance` → `DistanceResult` |
| `BRepExtrema_SupportType` (`IsVertex`, `IsOnEdge`, `IsInFace`) | `ClosestFeatureKind` |
| `BRepClass3d_SolidClassifier.Perform(point, tol)`, `State()` | `Classify` → `Containment` |
| `BRepIntCurveSurface_Inter` (`Init`, `More`, `Next`, `Pnt`, `Face`, `W`, `U`, `V`) | `Intersect(shape, line)` → `LineHit`s |
| `GCPnts_AbscissaPoint.Length`, `GCPnts_UniformDeflection` | `EdgeCurve.Length`, `Discretize` |

**Disappears:** `GProp_GProps` as a mutable accumulator, `Bnd_Box`'s `Add`/`Enlarge`/`IsVoid` protocol, the
`Init/More/Next` loops.

## Open points

- Mass properties use density 1 and the shape's own units; a `Density` option is easy to add if Bento wants mass.
- `BoundingBox(shape)` without `optimal` is OCCT's fast, loose box; build123d asks for `optimal` by default. Keep the
  kernel's default loose and fast, and let the modelling layer choose.
