using System.Collections.Immutable;
using Kerf.Construction;
using Kerf.Features;
using Kerf.Fillets;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;

namespace Kerf.Modeling;

/// <summary>The methods shared by solids and compounds (build123d's <c>Mixin3D</c>).</summary>
public static partial class Shape3DExtensions
{
    extension<TSelf>(TSelf self) where TSelf : IShape3D
    {

        /// <summary>As the other forms of <c>Center</c>.</summary>
        internal Point3D CenterOfShape3D(CenterOf centerOf)
        {
            self.NeedsGeometry("center");
            switch (centerOf)
            {
                case CenterOf.Geometry:
                    throw new LayerArgumentException("Center of GEOMETRY is not supported for this object");
                case CenterOf.Mass:
                    return (ShapeExtensions.MassPropertiesOf(self.AsShape())!.CenterOfMass);
                default:
                    return self.BoxWithWarnings().Center;
            }
        }

        /// <summary>
        /// The edges of this shape chamfered by <paramref name="length"/> and <paramref name="secondLength"/> on the other side
        /// (the same when null or zero), or at <paramref name="angle"/> from the face where given (decision 3104), measured on
        /// <paramref name="face"/> if given (which the edges must belong to), and past tight corners as <paramref name="options"/>
        /// say. The body of <c>Operations.Chamfer</c> and the objects' shorthand (internal since OPS-A, decision 3105: the
        /// public forms are on objects).
        /// </summary>
        /// <exception cref="ArgumentException">An edge isn't on the face.</exception>
        /// <exception cref="ModelingException">
        /// The chamfer can't be made, with the code <see cref="ModelingDiagnostics.ChamferFailed"/>, or
        /// <see cref="ModelingDiagnostics.ForeignSelection"/> when an edge or the face isn't this shape's own.
        /// </exception>
        internal Shape ChamferedOrThrow(double length, double? secondLength, Angle? angle, IEnumerable<Edge> edges, Face? face = null, Kerf.Fillets.ChamferOptions? options = null) =>
            Failures.Uncarried(() =>
            {
                var edgeItems = edges.ToList();
                // Edges or a face from another copy of the shape have no faces in this one, and the kernel would refuse them anyway
                if (Failures.Foreign(self.Edges().Select(e => (Shape)e), edgeItems, "edge", "to chamfer") is { } foreignEdges)
                    throw foreignEdges;
                if (face is { } reference && Failures.Foreign(self.Faces().Select(f => (Shape)f), [reference], "face", "to measure the chamfer on") is { } foreignFace)
                    throw foreignFace;
                if (face is { } onFace)
                {
                    var faceEdges = onFace.Edges();
                    if (edgeItems.Any(e => !faceEdges.Contains(e, ShapeComparer<Edge>.Same)))
                        throw new LayerArgumentException("Some edgeItems are not part of the face");
                }
                var graph = ShapeGraph.Of(self.AsShape());
                var distance2 = secondLength is { } l2 && l2 != 0 ? l2 : length;
                var specs = new List<EdgeChamfer>();
                var references = new List<Face>();
                foreach (var edge in edgeItems)
                {
                    Face topoFace;
                    if (face is { } given)
                        topoFace = given;
                    else
                        topoFace = (Face)graph.Ancestors(edge, ShapeKind.Face).First();
                    references.Add(topoFace);
                    // BRepFilletAPI_MakeChamfer's AddDA of a distance and an angle on the face, whatever angle the faces meet at
                    // (decision 3104; it was the second distance length·tan(angle), that angle only where they meet at 90°), or
                    // its Add of two distances on the face
                    specs.Add(angle is { } byAngle ? EdgeChamfer.DistanceAngle(edge, length, byAngle, topoFace)
                                                   : EdgeChamfer.Distances(edge, length, distance2, topoFace));
                }
                // An angle with the faces' opening, on two planes: the chamfer's triangle has the opening at the edge and the angle
                // at the reference face, so it closes only where the two make less than 180°, and its side on the other face is
                // length·sin(angle) / sin(opening + angle) (decision 3104). Refused before anything is built where it can't close
                double?[] openings = angle is { } asked ? [.. edgeItems.Select((e, i) => PlanarOpening(self.AsShape(), graph, e, references[i]))] : [];
                for (int i = 0; i < openings.Length; i++)
                {
                    if (openings[i] is { } opening && opening + angle!.Value.Radians >= Math.PI - ClosesNever)
                        throw Failures.Expected(ModelingDiagnostics.NoSolution,
                            $"A chamfer at {Formatting.Number(angle.Value.Degrees)}° from its face can't be built on this edge: its faces meet at "
                            + $"{Formatting.Number(Math.Round(opening * 180 / Math.PI, 6))}°, so a face cut at that angle from one never meets the other. The "
                            + $"angle has to be less than {Formatting.Number(Math.Round(180 - opening * 180 / Math.PI, 6))}° there.",
                            shapes: [edgeItems[i], references[i]]);
                }
                // The guide kept to the edges where the chamfer is built again along them: the tolerance given, or the
                // chamfer rule's for these edges on this shape (decision 3709), stated
                var kernelOptions = options ?? Kerf.Fillets.ChamferOptions.Default;
                if (kernelOptions.Tolerance is null)
                    kernelOptions = Shape3DExtensions.ChamferOptionsFor(self.AsShape(), edgeItems, state: true, kernelOptions);
                var chamfered = self.AsShape().Chamfer(specs, kernelOptions);
                // OCCT's AddDA builds some chamfers it should, not others: on an equilateral prism's upright edge at 30°, where the
                // chamfer's face is square to the other face, it gave an invalid shape at some lengths and not at others (OPS-A
                // review, B1). Where it fails, an edge between two planes is given as the two distances that are the same chamfer
                // exactly, and tried again; AddDA stays the first try, so that what it builds is as it was
                // Not where the kernel refused the length as too large: by two distances it's the same length on the same face, and
                // a distance and an angle whose contact runs off its face onto a tangent face (Kerf decision 3200) would come back
                // as the chamfer measured round that face, its face at another angle, without a word (lane FF review 4, B1)
                if (!chamfered.IsSuccess && chamfered.Error?.Code != FilletDiagnostics.TooLarge && openings.Any(o => o is not null))
                {
                    var byDistances = specs.Select((spec, i) => openings[i] is { } opening
                        ? EdgeChamfer.Distances(spec.Edge, length, length * Math.Sin(angle!.Value.Radians) / Math.Sin(opening + angle.Value.Radians), references[i])
                        : spec).ToList();
                    var again = self.AsShape().Chamfer(byDistances, kernelOptions);
                    if (again.IsSuccess)
                        chamfered = again;
                    else if (openings.All(o => o is not null))
                    {
                        // Its failure names the other side it was given, which the caller didn't ask for: said as the chamfer
                        // asked, with that side (OPS-A re-review, Rn2)
                        double longest = byDistances.Max(spec => spec.SecondDistance ?? spec.Distance);
                        throw Failures.Expected(ModelingDiagnostics.ChamferFailed,
                            // A feature in its way first, as for any other chamfer: neither way of asking gets past it
                            chamfered.Diagnostics.Concat(again.Diagnostics).FirstOrDefault(d => d.Code == FilletDiagnostics.ReachesFeature)?.Message ??
                            $"The chamfer with a length of {Formatting.Number(length)} at {Formatting.Number(angle!.Value.Degrees)}° couldn't be built: "
                            + $"OCCT's chamfer by an angle failed, and the same chamfer by its two distances, its other side "
                            + $"{(byDistances.Count > 1 ? "up to " : "")}{Formatting.Number(Math.Round(longest, 6))} long, failed too"
                            // A broken result's own error comes first, this after it (Failures.Expected); else the reason, here
                            + (again.TryGetInvalid(out _) ? "." : $": {again.Error?.Message}"),
                            again);
                    }
                }
                // A broken result's error already says the chamfer couldn't be built at its length (decision 1985)
                if (!chamfered.TryKeep(out var built))
                    throw Failures.Expected(ModelingDiagnostics.ChamferFailed,
                                            // A feature on a face beside the edges in its way, named, with the length that keeps clear of it (decision 86101)
                                            chamfered.Diagnostics.FirstOrDefault(d => d.Code == FilletDiagnostics.ReachesFeature)?.Message
                                            ?? Shape3DExtensions.TooLargeMessage(chamfered.Diagnostics)
                                            // Run on to a vertex whose faces meet smoothly, where another length is unlikely to help (unit 16D)
                                            ?? chamfered.Diagnostics.FirstOrDefault(d => d.Code == FilletDiagnostics.TangentEnd)?.Message
                                            // An edge it would leave sharp, named (decision 2972)
                                            ?? chamfered.Diagnostics.FirstOrDefault(d => d.Code == FilletDiagnostics.NotRounded)?.Message
                                            // A feature beside it removed, and the chamfer couldn't be cut in its place (lane FF round 2)
                                            ?? chamfered.Diagnostics.FirstOrDefault(d => d.Code == FilletDiagnostics.OffRound)?.Message
                                            // Its faces off the lengths asked, built along its edges or not (lane CHP's review)
                                            ?? chamfered.Diagnostics.FirstOrDefault(d => d.Code == FilletDiagnostics.OffDistance)?.Message
                                            ?? (chamfered.Diagnostics.FirstOrDefault(d => d.Code == FilletDiagnostics.WorkLimitReached) is { } spent
                                                ? $"The chamfer with a length of {Formatting.Number(length)} couldn't be built within its work budget of {Formatting.Number(spent.Values.Single(v => v.Name == "work-limit").Value)} steps; try another length, or raise ChamferOptions.WorkLimitScale."
                                                : chamfered.TryGetInvalid(out _) ? ""
                                                // At an angle on a face that isn't a plane, a smaller length isn't known to help: OCCT's AddDA
                                                // builds some lengths and not smaller ones (OPS-A review, B1)
                                                : angle is not null ? $"The chamfer with a length of {Formatting.Number(length)} at {Formatting.Number(angle.Value.Degrees)}° failed.{Shape3DExtensions.KernelReason(chamfered.Diagnostics)}"
                                                : $"The chamfer with a length of {Formatting.Number(length)} failed; try a smaller length.{Shape3DExtensions.KernelReason(chamfered.Diagnostics)}"),
                                            chamfered);
                var result = Shape3DExtensions.Make3DResult(built.Shape);
                return result.MadeBy(ModelHistory.FromAlgorithm(built.History, [self.AsShape()], result).KeepingMakers());
            });

        /// <summary>
        /// A prismatic feature, added or subtracted, from profiles (faces, or wires grouped into faces) on an optional basis
        /// face: through all, to a <paramref name="depth"/>, or up to a face, with an optional taper.
        /// </summary>
        public Shape DraftPrism(Face? basis, IReadOnlyList<IShape2D> bounds, double? depth = null, Angle taper = default, Face? upToFace = null,
                            bool throughAll = true, bool additive = true) =>
            self.DPrismCore(basis, bounds.SelectMany(b => b.Faces()), depth, taper.Degrees, upToFace, throughAll, additive);

        /// <summary>As the other forms of <c>DraftPrism</c>.</summary>
        public Shape DraftPrism(Face? basis, IReadOnlyList<Wire> bounds, double? depth = null, Angle taper = default, Face? upToFace = null,
                            bool throughAll = true, bool additive = true) =>
            self.DPrismCore(basis, TwoD.SortWiresByBuildOrder(bounds).Select(p => FaceExtensions.MakeFromWires(p[0], p.Skip(1), null)), depth, taper.Degrees, upToFace, throughAll, additive);

        private Shape DPrismCore(Face? basis, IEnumerable<Face> faces, double? depth, double taper, Face? upToFace, bool thruAll, bool additive)
        {
            // Its tangent has a period of half a turn: 365° was made as 5° (decision 87615)
            if (!(Math.Abs(taper) < 90))
                throw new LayerArgumentOutOfRangeException(nameof(taper), taper, $"A draft prism's taper must be between -90° and 90°; it was {Formatting.Number(taper)}°.");
            var shape = self.AsShape();
            var noBasis = new Face();
            // BRepFeat_MakeDPrism, its sketch face not modified
            var options = new ExtrudeUntilOptions
            {
                Until = upToFace is not null ? ExtrudeExtent.Face : thruAll || depth is null ? ExtrudeExtent.ThroughAll : ExtrudeExtent.Height,
                Face = upToFace?.TopoFace,
                Height = upToFace is null && !(thruAll || depth is null) ? depth!.Value : 0,
                AddMaterial = additive,
                ModifySketchFace = false,
            };
            foreach (var face in faces)
                shape = Failures.Get(shape.ExtrudeUntil(face, basis?.TopoFace ?? noBasis, Angle.FromDegrees(taper), options),
                                     () => "draft prism").Shape;
            return (shape);
        }

        // Some of the shape's faces moved along their normals (the kernel's OffsetFaces, decision 3599), the solid they're on
        // moved and any other kept: its failure thrown as it is, the kernel saying why
        internal Shape FacesOffsetOrThrow(IEnumerable<Face> faces, double distance) =>
            Failures.Uncarried(() =>
            {
                var faceItems = faces.ToList();
                if (Failures.Foreign(self.Faces().Select(f => (Shape)f), faceItems, "face", "to offset") is { } foreign)
                    throw foreign;
                var moved = self.AsShape().OffsetFaces(faceItems, distance);
                if (!moved.TryKeep(out var built))
                    // Two faces that meet say which and where already
                    throw moved.Error!.Code != OffsetDiagnostics.FacesMeet && Reasons.NothingUnder(self.AsShape(), faceItems, distance) is { } why
                        ? Failures.Expected(ModelingDiagnostics.OffsetFailed, why, moved.Diagnostics)
                        : Failures.Failed(moved.Diagnostics);
                var result = Shape3DExtensions.Make3DResult(built.Shape);
                return result.MadeBy(ModelHistory.FromReplacing(built!.History, [self.AsShape()], result));
            });

        /// <summary>
        /// The edges of this shape filleted with a radius: the body of <c>Operations.Fillet</c> and the objects' shorthand
        /// (internal since OPS-A, decision 3105: the public forms are on objects).
        /// </summary>
        /// <exception cref="ModelingException">
        /// The fillet can't be made, its message saying which edges failed and why, with the code
        /// <see cref="ModelingDiagnostics.FilletFailed"/> and the kernel's diagnostics, or <see cref="ModelingDiagnostics.ForeignSelection"/>
        /// when an edge isn't this shape's own.
        /// </exception>
        /// <param name="radius">The radius.</param>
        /// <param name="edges">The edges.</param>
        /// <param name="options">The kernel's options.</param>
        /// <param name="stated">States the rounds' figures where the kernel measured them, as <see cref="FilletedByOrThrow"/>'s does; none by default.</param>
        internal Shape FilletedOrThrow(double radius, IEnumerable<Edge> edges, Kerf.Fillets.FilletOptions? options = null,
                                       Action<Shape, ShapeWithHistory<Shape>, ImmutableArray<Diagnostic>>? stated = null) =>
            self.FilletedWithOrThrow([.. edges], $"a radius of {Formatting.Number(radius)}", items => self.AsShape().Fillet(items, radius, options), stated);

        /// <summary>As <see cref="FilletedOrThrow"/>, each edge as its spec says; the rounds' figures the kernel measured are handed on to be stated.</summary>
        /// <param name="specs">Each edge with its radius or law.</param>
        /// <param name="options">The kernel's options.</param>
        /// <param name="stated">States the figures: given this shape, what was made and the kernel's diagnostics.</param>
        internal Shape FilletedByOrThrow(IReadOnlyList<Kerf.Fillets.EdgeFillet> specs, Kerf.Fillets.FilletOptions options,
                                         Action<Shape, ShapeWithHistory<Shape>, ImmutableArray<Diagnostic>> stated) =>
            self.FilletedWithOrThrow([.. specs.Select(s => s.Edge)], specs.Any(s => s.Law is not null || s.EndRadius is not null) ? "a varying radius" : "these radii",
                                _ => self.AsShape().Fillet(specs, options), stated);

        private Shape FilletedWithOrThrow(List<Edge> edgeItems, string sized, Func<List<Edge>, Result<ShapeWithHistory<Shape>>> fillet,
                                          Action<Shape, ShapeWithHistory<Shape>, ImmutableArray<Diagnostic>>? stated = null) =>
            Failures.Uncarried(() =>
            {
                // As a chamfer's: said as the selection's fault, not as an argument the kernel refused
                if (Failures.Foreign(self.Edges().Select(e => (Shape)e), edgeItems, "edge", "to fillet") is { } foreign)
                    throw foreign;
                var filleted = fillet(edgeItems);
                if (!filleted.TryKeep(out var built))
                {
                    string details = "";
                    try
                    {
                        details = Shape3DExtensions.FilletFailureDetails(filleted.Diagnostics, edgeItems);
                    }
                    catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException)
                    {
                        // Diagnostics mustn't mask the kernel's failure (nor running out of memory, nor a cancel: decision 1943)
                    }
                    // What doesn't fit says so, and with several edgeItems, which of them the algorithm failed on
                    // A feature on a face beside the edges in its way comes first, named, with the radius that keeps clear of it (decision 86101)
                    // A curvature-continuous round the kernel doesn't build is said before all: a smaller radius mayn't help, a circular round may
                    string message = filleted.Diagnostics.FirstOrDefault(d => d.IsError && d.Code == FilletDiagnostics.SectionNotBuilt)?.Message is { } section ? section
                        : filleted.Diagnostics.FirstOrDefault(d => d.Code == FilletDiagnostics.ReachesFeature)?.Message is { } reaches ? reaches
                        : Shape3DExtensions.TooLargeMessage(filleted.Diagnostics) is { } tooLarge
                        ? edgeItems.Count > 1 && details.Length > 0 ? $"{tooLarge} It failed{details}." : tooLarge
                        // An edge it would leave sharp, named (decision 2972)
                        : filleted.Diagnostics.FirstOrDefault(d => d.Code == FilletDiagnostics.NotRounded)?.Message is { } notRounded ? notRounded
                        // Its surface off the edge's round, or a feature beside it removed, and the round couldn't be cut in its place:
                        // the kernel's reason is the headline, as a crossing's is (lane FF round 2, review 1's S3; decision 2123)
                        : filleted.Diagnostics.FirstOrDefault(d => d.Code == FilletDiagnostics.OffRound)?.Message is { } offRound ? offRound
                        // Convex and concave edges ending together where faces meet smoothly (kernel decision 88703)
                        : filleted.Diagnostics.FirstOrDefault(d => d.Code == FilletDiagnostics.TangentEnd)?.Message is { } tangentEnd ? tangentEnd
                        // A radius law's own reasons (lane VRF)
                        : filleted.Diagnostics.FirstOrDefault(d => d.Code == FilletDiagnostics.ConflictingRadii || d.Code == FilletDiagnostics.LawNotClosed
                                                                   || d.Code == FilletDiagnostics.RadiusChangesAtACorner)?.Message is { } law ? law
                        // A corner it could only fill wrongly: which, how far off and what to try (kernel decision 87301)
                        : filleted.Diagnostics.FirstOrDefault(d => d.IsError && d.Code == FilletDiagnostics.Failed && d.TryGetValue("radius", out _))?.Message is { } corner ? corner
                        : $"The fillet with {sized}{details} failed; try a smaller radius, "
                          + "or FindMaximumFilletRadius to find the largest that works."
                          // Which edges says why; where none are known, or the kernel knows more, its own reason (kernel decision 195902)
                          + (details.Length > 0 && filleted.Error!.Shapes.Any(s => s.Type == ShapeKind.Edge) ? "" : Shape3DExtensions.KernelReason(filleted.Diagnostics));
                    const string advice = "Try a smaller radius, or FindMaximumFilletRadius to find the largest that works.";
                    if (filleted.TryGetInvalid(out var invalid))
                        // A result that isn't valid is described from its own report; one the kernel failed for a reason of its own (its
                        // edgeItems cross, fillet.self-intersecting) keeps that error and its edgeItems, carrying the shape (decision 2123)
                        throw filleted.Error!.Code == DiagnosticCode.InvalidResult
                            ? Failures.Invalid(invalid.Shape, invalid.Shape.Validate(), $"The fillet with {sized}", advice)
                            : Failures.Expected(ModelingDiagnostics.FilletFailed, advice, filleted);
                    // The edgeItems at fault, for a program to show: those of the contours the kernel says failed. Where it names none
                    // ("there are no suitable edgeItems"), none: that the fillet concerns every edge given doesn't make each at fault, and a
                    // program would draw innocent edgeItems as failing. Empty means not known which
                    throw Failures.Expected(ModelingDiagnostics.FilletFailed, message, filleted.Diagnostics, Failures.Failed(filleted.Diagnostics),
                                            Shape3DExtensions.EdgesAtFault(filleted.Diagnostics));
                }
                var result = Shape3DExtensions.Make3DResult(built.Shape);
                stated?.Invoke(self.AsShape(), built, filleted.Diagnostics);
                return result.MadeBy(ModelHistory.FromAlgorithm(built!.History, [self.AsShape()], result).KeepingMakers());
            });

        /// <summary>
        /// The largest fillet radius the edgeItems take without cutting through a wall beside them or running past the end of a face beside
        /// them, or leaving an arc in a straight line past its end (which build, with a warning): for straight edgeItems between planes and circles between planes, cylinders and cones, what the geometry gives, if that can be
        /// built, or else that less what the shape's tolerance there needs, if that can; otherwise found by a binary search to within
        /// <paramref name="tolerance"/>, which doesn't try what the geometry says can't fit. It can be more than the size that keeps clear
        /// of a boss beside the edges, where the round can rest against the boss's foot. It's for the default options: a curvature-continuous round
        /// (<see cref="ModelFilletOptions.Section"/>) can be refused there, as where it uses a face up exactly or reaches a hole, and
        /// <see cref="ModelFilletOptions.TightCorners"/> builds past a corner's radius.
        /// </summary>
        /// <returns>
        /// The radius, or a failure: <see cref="ModelingDiagnostics.FilletFailed"/> where no radius that builds was found within
        /// <paramref name="maxIterations"/> halvings, <see cref="ModelingDiagnostics.ForeignSelection"/> where an edge isn't this
        /// shape's own, carrying it. The kernel's <c>FilletRadiusBound</c> (on a <see cref="Part"/>, its own) gives the geometry's
        /// upper bound without trying.
        /// </returns>
        /// <exception cref="ArgumentException">The shape isn't valid.</exception>
        public Result<double> FindMaximumFilletRadius(IEnumerable<Edge> edges, double? tolerance = null, int? maxIterations = null) =>
            Failures.Carrying(() =>
            {
                if (!self.IsValid)
                    throw new LayerArgumentException("Invalid Shape");
                var edgeItems = edges.Select(e => e).ToList();
                // No edgeItems is misuse, as for FilletSizeLimit, rather than the kernel's own argument error
                if (edgeItems.Count == 0)
                    throw new LayerArgumentException("No edgeItems are given.", nameof(edges));
                // As Fillet's: the selection's failure, where the kernel refused the argument
                if (Failures.Foreign(self.Edges().Select(e => (Shape)e), edgeItems, "edge", "to fillet") is { } foreign)
                    return Result<double>.Failure(foreign.Diagnostics);
                return Shape3DExtensions.Largest(self.AsShape().FilletRadiusBound(edgeItems).ValueOrFailure(), r => Shape3DExtensions.Fits(self.AsShape().Fillet(edgeItems, r, Shape3DExtensions.FilletOptionsFor(self.AsShape(), r, tolerance: null, state: false))),
                                                 2 * self.BoxWithWarnings().Diagonal, tolerance, maxIterations, ModelingDiagnostics.FilletFailed, "fillet radius");
            });

        /// <summary>
        /// The largest chamfer length the edgeItems take, as one length on both faces, without cutting through a wall beside them or running
        /// past the end of a face beside them, or leaving an arc in a straight line past its end (which build, with a warning): what the geometry gives (the tightest convex arc
        /// in a face beside them, or the width of a face beside straight edgeItems and rims), if that can be built, or else that less what
        /// the shape's tolerance there needs, if that can (an arc's radius, where the edge closes to a point, less twice its tolerance);
        /// otherwise found by the same binary search as <c>FindMaximumFilletRadius</c>, to within <paramref name="tolerance"/> (null for
        /// 1e-3 of the length found, as there), which doesn't try
        /// what the geometry says can't fit. build123d has no <c>max_chamfer</c>.
        /// </summary>
        /// <returns>
        /// The length, or a failure: <see cref="ModelingDiagnostics.ChamferFailed"/> where no length that builds was found within
        /// <paramref name="maxIterations"/> halvings, <see cref="ModelingDiagnostics.ForeignSelection"/> where an edge isn't this
        /// shape's own, carrying it. The kernel's <c>ChamferDistanceBound</c> (on a <see cref="Part"/>, its own) gives the geometry's
        /// upper bound without trying.
        /// </returns>
        /// <exception cref="ArgumentException">The shape isn't valid.</exception>
        public Result<double> FindMaximumChamferDistance(IEnumerable<Edge> edges, double? tolerance = null, int? maxIterations = null) =>
            Failures.Carrying(() =>
            {
                if (!self.IsValid)
                    throw new LayerArgumentException("Invalid Shape");
                var edgeItems = edges.Select(e => e).ToList();
                if (edgeItems.Count == 0)
                    throw new LayerArgumentException("No edgeItems are given.", nameof(edges));
                if (Failures.Foreign(self.Edges().Select(e => (Shape)e), edgeItems, "edge", "to chamfer") is { } foreign)
                    return Result<double>.Failure(foreign.Diagnostics);
                var options = Shape3DExtensions.ChamferOptionsFor(self.AsShape(), edgeItems, state: false);
                return Shape3DExtensions.Largest(self.AsShape().ChamferDistanceBound(edgeItems).ValueOrFailure(), d => Shape3DExtensions.Fits(self.AsShape().Chamfer(edgeItems, d, options)),
                                                 2 * self.BoxWithWarnings().Diagonal, tolerance, maxIterations, ModelingDiagnostics.ChamferFailed, "chamfer length");
            });

        /// <summary>
        /// This shape shelled to a <paramref name="thickness"/> (positive outwards, negative inwards), the given faces removed to
        /// open it; with no faces, a closed hollow solid. The shorthand of <see cref="Operations.Hollow"/>, which returns the
        /// failure this throws.
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="kind"/> is neither JoinKind.Arc nor JoinKind.Intersection, or
        /// <paramref name="thickness"/> is zero or not a number.</exception>
        /// <exception cref="InvalidOperationException">The shape is empty.</exception>
        /// <exception cref="ModelingException">The shell can't be built (<see cref="ModelingDiagnostics.OffsetFailed"/>, or the
        /// kernel's <c>offset.too-large</c> or <c>offset.faces-meet</c>, saying what fits); or a face isn't this shape's own
        /// (<see cref="ModelingDiagnostics.ForeignSelection"/>).</exception>
        public Shape Hollow(IEnumerable<Face>? faces, double thickness, double? tolerance = null, JoinKind kind = JoinKind.Arc) =>
            Failures.Uncarried(() =>
            {
                // Nothing to hollow, or a thickness that isn't one, is misuse, checked before any geometry
                self.NeedsGeometry("shell to hollow");
                if (!double.IsFinite(thickness) || thickness == 0)
                    throw new LayerArgumentOutOfRangeException(nameof(thickness), thickness, "A hollow's thickness must be a non-zero number.");
                var faceList = faces?.ToList() ?? [];
                if (kind is not (JoinKind.Arc or JoinKind.Intersection))
                    throw new LayerArgumentOutOfRangeException(nameof(kind), kind, "An offset's kind is JoinKind.Arc or JoinKind.Intersection.");
                var join = kind == JoinKind.Arc ? JoinKind.Arc : JoinKind.Intersection;
                // As Offset's openings: the selection's failure, where the kernel refused the argument
                if (Failures.Foreign(self.Faces().Select(f => (Shape)f), faceList, "face", "to leave open") is { } foreign)
                    throw foreign;
                // BRepOffsetAPI_MakeThickSolid by join (the skin, the only mode it builds), with intersections. An object holds its
                // solid in a compound, whose thick solid with no openings the kernel's check reads as "from a solid it made a
                // Shell": the one solid itself is hollowed, as a bare solid always was
                var target = self.AsShape();
                var solids = self.Solids();
                // Only solids are hollowed: a part holding loose faces, shells or curves beside them would lose them without a word
                if (target.Type != ShapeKind.Solid && solids.Count > 0 && TopoUtil.TopLevelShapes(TopoUtil.Downcast(target)).Any(t => t.Type != ShapeKind.Solid))
                    throw Failures.MixedDimensions("hollow", target);
                // An opening that is no solid's face (a loose face's) would open nothing
                var solidFaces = new HashSet<Shape>(solids.SelectMany(solid => solid.Faces()).Select(f => (Shape)f), ShapeComparer.Same);
                Shape[] stray = [.. faceList.Where(f => !solidFaces.Contains(f)).Select(f => (Shape)f)];
                if (stray.Length > 0)
                    throw Failures.Expected(ModelingDiagnostics.ForeignSelection,
                        stray.Length == 1 ? "The face to leave open isn't a face of any of the shape's solids, so it would open nothing."
                                          : $"{stray.Length} of the faces to leave open aren't faces of any of the shape's solids, so they would open nothing.",
                        shapes: stray);
                if (target.Type != ShapeKind.Solid && solids.Count > 1)
                {
                    // A part of several solids: each hollowed as it would be alone, with its own openings, the results together
                    return TopoUtil.MakeCompoundOf(Walled(solids, solid => solid.Hollow(faceList.Where(f => solid.Faces().Any(o => o.IsSame(f))), thickness, tolerance, kind)));
                }
                // The coincidence tolerance (decision 3704): the one given, or the offset rule's for this thickness on this solid
                tolerance ??= ToleranceSizes.OffsetTolerance(null, [target], thickness, "hollow");
                // ...which the shell is checked to (decision 3710: its pipes are fitted to it, so the 1e-4 kept before isn't needed)
                double check = tolerance.Value;
                var options = new OffsetOptions { Tolerance = tolerance.Value, IntersectAllFaces = true, Join = join };
                if (target.Type != ShapeKind.Solid && solids.Count == 1)
                    target = solids[0];
                // A tapered extrusion is shelled exactly, its other side its own sides moved, with no 3D offset (decision 2940);
                // any other solid as it always was
                if (TaperHollow.Shell((Solid)target, faceList, thickness, join) is { } exact)
                    return exact;
                var made = ThickSolid(target, faceList, thickness, options, "The hollow solid", out var bend);
                if (OffAFace(made, OtherJoin(target, faceList.Count > 0, join, "An alternative kind may resolve this error.")) is { } off)
                    throw off;
                if (made.TryGetInvalid(out _))
                    throw Failures.Expected(ModelingDiagnostics.OffsetFailed, PassedACentre(made) ? "" : Bent(bend) ?? KernelWhy(made) + OtherJoin(target, faceList.Count > 0, join, "An alternative kind may resolve this error."), made);
                if (made.IsFailure && PassedACentre(made))
                    throw Failures.Failed(made.Diagnostics);
                // OCCT can report success and still hand back a null shape
                if (!made.TryKeep(out var thick) || thick.Shape.IsDefault)
                {
                    // The kernel made nothing, or only "couldn't be built": where a round face would be moved past its center, say so,
                    // with the most that fits as the limit (Kerf's own, from the face's radius)
                    if (Shape3DExtensions.PastACentre(self.AsShape(), thickness) is { } past)
                        throw Failures.Failed([past, .. made.IsFailure ? made.Diagnostics : []]);
                    throw made.IsFailure
                        ? Failures.Expected(ModelingDiagnostics.OffsetFailed, Bent(bend) ?? KernelWhy(made) + OtherJoin(target, faceList.Count > 0, join, "An alternative kind may resolve this error."), made)
                        : Failures.Expected(ModelingDiagnostics.OffsetFailed, "The hollow solid couldn't be built: the kernel made no shape. " + OtherJoin(target, faceList.Count > 0, join, "An alternative kind may resolve this error."));
                }
                var shellShape = thick.Shape;
                if (faceList.Count > 0)
                    return Refereed(target, shellShape, thickness, join, faceList, check, bend, Several(made));
                // With no faces removed, make a watertight solid of the solid's shells and its offset's, the outer first. A room that a
                // neck narrower than two walls parts in two is a shell each (kernel decision 87903)
                var made1 = shellShape.Shells();
                var own = target.Shells();
                var solid = Failures.Get(Solid.FromShells(thickness > 0 ? [.. made1, .. own] : [.. own, .. made1], checkResult: false), () => "solid");
                // The kernel's repair can leave the two shells apart, not one solid: where a rounding's radius is the thickness itself, its
                // offset is a face of no width
                var isSound = solid.IsValid;
                if (!(isSound ? (Shape)solid : Failures.Uncarried(() => TopoUtil.Fix(solid))).TryAs(out Solid whole))
                    throw Failures.Expected(ModelingDiagnostics.OffsetFailed,
                        $"The hollow solid couldn't be built: its inner and outer sides don't bound one solid. Where the thickness is the radius of a rounding, one a little more or less than {Formatting.Number(Math.Abs(thickness))} may work.");
                // An offset whose sides miss one another can be closed inside out, and pass every other check: outwards the wall's volume
                // is then negative, and inwards more than the solid's
                double volume = TopoUtil.VolumeAtHome(whole);
                if (!(volume > 0) || thickness < 0 && volume > TopoUtil.VolumeAtHome(target) * (1 + 1e-6))
                    throw Failures.Expected(ModelingDiagnostics.OffsetFailed,
                        $"The hollow solid is wrong: it came out inside out, with a volume of {Formatting.Number(volume)}. " + OtherJoin(target, faceList.Count > 0, join, "An alternative kind may resolve this error."),
                        shapes: [whole]);
                // The repair can cut an edge short of the faces it bounds and give it a tolerance that hides it (kernel decision 189901). Nothing
                // else is asked: the rules of size are for walls with openings, and a closed one's room may be as small as it likes
                if (!isSound && OffsetVolumes.CheckEdges(target, thickness, whole, "The hollow solid") is { IsError: true } wrong)
                    throw Failures.Failed([wrong, .. made.Diagnostics]);
                return Refereed(target, Failures.Valid(whole, "The hollow solid", OtherJoin(target, faceList.Count > 0, join, "An alternative kind may resolve this error.")), thickness, join, faceList, check, bend);
            });

        /// <summary>
        /// Whether a point is inside the solid (or on its surface) within <paramref name="tolerance"/>; null, the default, for
        /// the query rule's for the solid and the point (<see cref="ModelingTolerances.Query"/>, decision 3706): 1e-6 under
        /// 1 m, 1e-9 of the size beyond.
        /// </summary>
        /// <exception cref="ModelingException">It couldn't be decided (<see cref="MeasurementDiagnostics.ClassificationUnknown"/>):
        /// every line the kernel's classifier tried from the point touches a curved face (B-spline, Bézier, revolved or extruded) too closely to prove
        /// where it crosses.</exception>
        public bool IsInside(Point3D point, double? tolerance = null)
        {
            // One classification: its state is ON exactly when the point is on a face (unit 15C)
            return Failures.Classified(self.AsShape(), point, tolerance ?? ToleranceSizes.Query(self.AsShape(), point)) is Containment.In or Containment.On;
        }

        /// <summary>
        /// This shape offset by <paramref name="thickness"/> (positive outwards), with <paramref name="openings"/> removed:
        /// <see cref="Operations.Offset(Part, double, ModelOffsetOptions?)"/>'s solids, which returns the failure this
        /// throws as a <see cref="ModelingException"/>.
        /// </summary>
        internal Shape Offset3D(IEnumerable<Face>? openings, double thickness, double? tolerance = null, JoinKind kind = JoinKind.Arc)
        {
            var faceList = openings?.ToList() ?? [];
            if (kind is not (JoinKind.Arc or JoinKind.Intersection))
                throw new LayerArgumentOutOfRangeException(nameof(kind), kind, "An offset's kind is JoinKind.Arc or JoinKind.Intersection.");
            var join = kind == JoinKind.Arc ? JoinKind.Arc : JoinKind.Intersection;
            // BRepOffsetAPI_MakeThickSolid by join (the skin, the only mode it builds), with intersections, internal edges removed
            var options = new OffsetOptions
            {
                // The coincidence tolerance (decision 3704): the one given, or the offset rule's for this thickness on this part
                Tolerance = tolerance ?? ToleranceSizes.OffsetTolerance(null, [self.AsShape()], thickness, "offset"),
                IntersectAllFaces = true,
                Join = join,
                RemoveInternalEdges = true,
            };
            // A tapered extrusion opened somewhere is shelled exactly, with no 3D offset (decision 2940); its record is the
            // Boolean's that cut its inside away, each wall kept and the opening's rim what is left of the opening
            if (faceList.Count > 0 && self.AsShape().TryAs(out Solid tapered) && TaperHollow.Shell(tapered, faceList, thickness, join) is { } exact)
                return exact;
            var made = ThickSolid(self.AsShape(), faceList, thickness, options, "The offset's result", out var bend);
            // Offset inwards by half of what it is across or more, no point of it is deep enough to be left, with any join: two
            // faces that meet say so with where, and anything else, a shape made too, is refused as this
            if (faceList.Count == 0 && thickness < 0 && !(made.IsFailure && made.Error!.Code == OffsetDiagnostics.FacesMeet))
            {
                var size = self.AsShape().BoxWithWarnings().Size;
                var across = Math.Min(size.X, Math.Min(size.Y, size.Z));
                if (-2 * thickness >= across - Tolerances.Linear)
                    throw Failures.Expected(ModelingDiagnostics.OffsetFailed,
                        $"The offset by {Formatting.Number(thickness)} leaves nothing: the solid is {Formatting.Number(across)} across at its narrowest, so inwards it must be less than half that.",
                        made.IsFailure ? made.Diagnostics : default);
            }
            if (OffAFace(made, OtherJoin(self.AsShape(), faceList.Count > 0, join, "Another kind of join may work.")) is { } off)
                throw off;
            // The kernel's account of faces that met, or of a face past its centre, is the failure as it stands
            if (!made.TryKeep(out var thick))
                throw PassedACentre(made) && !made.TryGetInvalid(out _)
                    ? Failures.Failed(made.Diagnostics)
                    : Failures.Expected(ModelingDiagnostics.OffsetFailed, PassedACentre(made) ? "" : "The offset failed. " + KernelWhy(made) + (bend?.Message ?? OtherJoin(self.AsShape(), faceList.Count > 0, join, "Another kind of join may work.")), made);
            var solid = thick.Shape;
            if (solid.IsDefault)
                throw Failures.Expected(ModelingDiagnostics.OffsetFailed, "The offset couldn't be built: the kernel made no shape. " + OtherJoin(self.AsShape(), faceList.Count > 0, join, "Another kind of join may work."));
            if (solid.Type == ShapeKind.Solid)
                solid = ThreeD.ForwardSolid((Solid)solid);
            var result = (solid);
            // The solid can be inverted: if so, reverse it
            result = result.Volume < 0 ? (result.Reversed()) : result;
            // A shell the kernel made is checked as a hollow's is (decision 2922), and so is a whole solid offset where the solid
            // has a cone's apex, which the kernel's offset can't move but has been seen to build all the same (decision 2925)
            if (faceList.Count > 0 || HasConeApex(self.AsShape()))
                result = Refereed(self.AsShape(), result, thickness, join, faceList, options.Tolerance, bend, Several(made));
            // Turning the solid forward or over keeps its faces. With openings the kernel's record names the faces the wall keeps
            // as modified into what stands for them (decision 2763); Operations.Offset checks that it names every one
            // An offset face, edge or vertex takes its source's place, unless the wall keeps that too
            return result.MadeFrom(thick.History, [self.AsShape()], replaces: true);
        }

        internal ShapeList<Shape>? IntersectCoreOfShape3D(object other, double tolerance, bool includeTouched)
        {
            var shape = ShapeExtensions.ShapeOfAny(other);
            var results = new List<Shape>();
            // Trim infinite edges before OCCT operations
            if (TopoUtil.Typed(shape) is Edge { IsInfinite: true } infinite)
            {
                var box = self.BoxWithWarnings(optimal: false);
                shape = infinite.TrimInfinite(box.Diagonal + (infinite.Center() - box.Center).Magnitude);
            }
            switch (TopoUtil.Typed(shape))
            {
                case Solid or Face or Shell or Edge or Wire:
                {
                    results.AddRange(ShapeExtensions.BoolOpList([self.AsShape()], [shape], BooleanKind.Common).Expand());
                    break;
                }
                case Vertex vertex:
                    if (self.IsInside(vertex.Point, tolerance))
                        results.Add(vertex);
                    break;
                default:
                    // Delegate to higher-order shapes (a compound); the outer caller handles touches
                    if (ShapeExtensions.IntersectOne(shape.AsShape(), self.AsShape(), tolerance, includeTouched: false) is { } found)
                        results.AddRange(found);
                    break;
            }
            if (includeTouched && self.AsShape().TryAs(out Solid solid))
            {
                results.AddRange(solid.Touch(shape, tolerance));
                results = Shape3DExtensions.FilterRedundantTouches(results.Distinct(ShapeComparer.Same).ToList(), tolerance);
            }
            return results.Count > 0 ? new ShapeList<Shape>(results) : null;
        }
    }

    /// <summary>
    /// A shell the kernel's 3D offset made, checked by <see cref="ShellReferee"/> (decision 2922): returned as it is where it
    /// passes, the failure thrown where it doesn't.
    /// </summary>
    private static Shape Refereed(Shape input, Shape shell, double thickness, JoinKind join, IReadOnlyCollection<Face> openings, double tolerance,
                                  Diagnostic? bend, int? several = null)
    {
        if (ShellReferee.Check(input, shell, thickness, join, openings, tolerance, several) is not { } wrong)
            return shell;
        // At a cone's apex, what may work instead, as the solid is (decision 2925); past a hollow bend, that
        if (!HasConeApex(input) && bend is null)
            throw wrong;
        var apex = bend?.Message ?? OtherJoin(input, openings.Count > 0, join, "");
        var first = wrong.Error;
        var said = first with { Message = first.Message.Replace("another kind of join may work.", apex, StringComparison.Ordinal) };
        var failure = Failures.Failed([said, .. wrong.Diagnostics.Where(d => !ReferenceEquals(d, first))]);
        failure.Invalid = wrong.Invalid;
        throw failure;
    }

    // The number of solids a wall falls into, as the kernel's warning says it (kernel decision 89307)
    private static int? Several<T>(Result<T> made) =>
        made.Diagnostics.FirstOrDefault(d => d.Code == OffsetDiagnostics.NotConnectedShell && d.Severity == Severity.Warning) is { } said
        && said.TryGetValue("solids", out double solids) ? (int)solids : null;

    /// <summary>
    /// Each solid's wall. One that falls into several solids says how many it is (kernel decision 89307); what is given is all of them, so where
    /// there is more than one solid the warning is raised once, with the number of them all.
    /// </summary>
    internal static List<Shape> Walled(IReadOnlyList<Solid> solids, Func<Solid, Shape> wall)
    {
        if (solids.Count < 2)
            return [.. solids.Select(wall)];
        // Where one can't be made nothing is given, and what the others warned of with it
        using var each = WarningLog.TryingAll();
        List<Shape> made = [.. solids.Select(wall)];
        int count = made.Sum(static m => m.Solids().Count);
        each.Replace(OffsetDiagnostics.NotConnectedShell, () => Diagnostic.Warning(OffsetDiagnostics.NotConnectedShell,
            $"The thick solids are {count} separate solids, of a part of {solids.Count}: with the openings taken away, the faces kept don't hang together.").WithValue("solids", count));
        each.Stands();
        return made;
    }

    // Why a wall past a hollow bend couldn't be built, and up to what it can, from the kernel's note
    private static string? Bent(Diagnostic? bend) => bend is null ? null : $"The hollow solid couldn't be built. {bend.Message}";

    /// <summary>
    /// The kernel's thick solid, which checks its size and makes it again with mitres if round joins failed at an apex
    /// (decisions 1918 and 1938), with an invalid one repaired only if the repair passes the same check of size; on success the
    /// kernel's warnings are raised (<c>offset.join-changed</c>). <paramref name="bend"/> is the kernel's note of a hollow bend tighter
    /// than the thickness, where it couldn't build the wall (kernel decision 87501), or null; null too at a cone's apex, which has advice of its own.
    /// </summary>
    private static Result<ShapeWithHistory<Shape>> ThickSolid(Shape shape, List<Face> openings, double thickness, OffsetOptions options, string what,
                                                              out Diagnostic? bend)
    {
        // With no openings the kernel's thick solid is the offset turned inside out when outwards. One that kept a face moved past
        // its centre is wrong however it's repaired (decision 2582)
        var thick = shape.ThickSolid(openings, thickness, options);
        bend = thick.IsSuccess || HasConeApex(shape) ? null : thick.Diagnostics.FirstOrDefault(d => d.Code == OffsetDiagnostics.TooLarge && d.Severity == Severity.Info);
        if (PassedACentre(thick))
            return thick;
        var made = TopoUtil.Repaired(thick,
                                     repaired =>
                                     {
                                         var outward = openings.Count == 0 && thickness > 0 ? repaired.Reversed() : repaired;
                                         // The repair can't put back a face's offset the kernel left out
                                         return OffsetVolumes.Check(shape, thickness, options.Join, outward, what, isWall: openings.Count > 0)
                                                ?? OffsetVolumes.CheckFaces(shape, thickness, options.Join, outward, openings, what);
                                     });
        if (made.IsSuccess)
            foreach (var warning in made.Diagnostics)
                WarningLog.Raise(warning);
        return made;
    }

    /// <summary>
    /// The kernel's <c>offset.too-large</c> for a shell of <paramref name="thickness"/> inwards that moves a convex cylindrical,
    /// spherical or toroidal face of <paramref name="shape"/> past its centre of curvature, the face as its shape and its
    /// radius (the most that fits) as its <see cref="DiagnosticValue.Limit"/>; or null if none would be.
    /// </summary>
    internal static Diagnostic? PastACentre(Shape shape, double thickness)
    {
        if (thickness >= 0 || !shape.TryAs(out Solid _) && shape.Solids().Count == 0)
            return null;
        Face? tightest = null;
        double most = double.PositiveInfinity;
        foreach (var face in shape.Faces())
        {
            double? radius = face.GeometryKind is GeometryKind.Cylinder or GeometryKind.Sphere ? face.Radius
                : face.GeometryKind == GeometryKind.Torus && face.Radii is { } radii ? radii.Minor : null;
            if (radius is not { } r || r >= most)
                continue;
            // Convex where its centre of curvature, a radius in from the face's middle, lies in the solid. A hollow one's centre is the other way, and its
            // wall grows from it: half a radius past where the centre would be is then further than half a radius from the surface
            var at = face.Center();
            var inward = face.NormalAt(at) * -r;
            if (face.AsSurface().TryProjectNearest(at + inward * 1.5, out var back) && back.Point.DistanceTo(at + inward * 1.5) < r && (global::Kerf.Measurement.MeasureOperations.ClassifyPoint(shape, at + inward, Constants.Tolerance).ValueOrFailure() is Containment.In or Containment.On))
                (tightest, most) = (face, r);
        }
        if (tightest is not { } bent || -thickness < most - Constants.Tolerance)
            return null;
        return Diagnostic.Error(OffsetDiagnostics.TooLarge, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                   $"The hollow solid is too thick: {Formatting.Number(-thickness)} inwards moves a face of radius {Formatting.Number(most)} to or past its centre of curvature; the most that fits is {Formatting.Number(most)}."))
               .WithShapes([bent])
               .WithValue(DiagnosticValue.Limit, most);
    }

    // An offset that failed because a face was moved past a centre it curves about, or faces moved inwards met those facing them,
    // whose message says what fits
    // What to suggest where the kernel's offset failed: another join, unless the solid has a cone whose apex is one of its
    // points (a rounded taper's corners are such cones, decision 2925; new Cone(5, 0, 5) is one), which the kernel's offset
    // can't move with either join
    private static string OtherJoin(Shape target, bool opened, JoinKind join, string otherwise)
    {
        if (!HasConeApex(target))
            return otherwise;
        // A rounded taper shelled with a cap open is built exactly with the intersection join (decision 2918), so where the arc
        // join failed that is the advice; offset whole it is the kernel's offset's with either join, which can't move its
        // rounds' apexes; any other solid with a cone's apex is said as that alone (decision 2925)
        var rounded = target.TryAs(out Solid solid) && TaperHollow.Candidate(solid) is { Rounding: not null };
        if (rounded && opened && join == JoinKind.Arc)
            return "The solid is a tapered extrusion with rounded corners, each a cone from a vertex, and the kernel's offset, which the arc "
                   + "join needs, can't move a cone at its apex; with the intersection join Kerf shells this taper exactly.";
        if (rounded)
            return "The solid is a tapered extrusion with rounded corners, each a cone from a vertex, and the kernel's offset can't move a cone "
                   + "at its apex, with either join; with sharp corners the taper can be offset.";
        return "The solid has a cone whose apex is one of its points, and the kernel's offset couldn't move it there.";
    }

    // Whether a solid has a cone whose apex is one of its points (a rounded taper's corners are such cones; new Cone(5, 0, 5)
    // is one)
    private static bool HasConeApex(Shape target)
    {
        var size = Math.Max(1, target.BoxWithWarnings().Diagonal);
        foreach (var face in target.Faces())
            if (face.GeometryKind == GeometryKind.Cone && face.TryGetSurface(out var surface) && surface is ConicalSurface cone
                && face.DistanceTo(cone.Apex) <= 1e-7 * size)
                return true;
        return false;
    }

    // The kernel's own reason, ahead of any advice. A fault inside its engine is none: it is among the failure's diagnostics. Nor is that of a shape it made
    // and refused, which the failure has already
    private static string KernelWhy<T>(Result<T> made) => made.Error is { } error && error.Code != DiagnosticCode.EngineFault && !made.TryGetInvalid(out _) ? error.Message + " " : "";

    // The failure where an edge lies off a face (kernel decision 189901): the kernel's account first, as it says where, then the advice, but not at a sharp corner
    // at a face's seam, where the account says what to do and another join fails as well
    private static ModelingException? OffAFace<T>(Result<T> made, string advice)
    {
        if (made.Error is not { } error || error.Code != DiagnosticCode.InvalidResult || !error.TryGetValue("gap", out _))
            return null;
        var said = error.Message.Contains("draw the curve as two edges", StringComparison.Ordinal) ? "" : advice;
        return made.TryGetInvalid(out _) ? Failures.Expected(ModelingDiagnostics.OffsetFailed, said, made)
            : Failures.Failed(made.Diagnostics.Replace(error, said.Length == 0 ? error : error with { Message = $"{error.Message} {said}" }));
    }

    // Where the kernel's own account of a failure is the one given: no other join would mend it. Besides a face past its centre, a wall that
    // would be several solids, and one that couldn't be checked (kernel decisions 89303 and 89307)
    private static bool PassedACentre<T>(Result<T> made) => made.Error?.Code is { } code
        && (code == OffsetDiagnostics.TooLarge || code == OffsetDiagnostics.FacesMeet || code == OffsetDiagnostics.FaceLeftOut
            || code == OffsetDiagnostics.NotConnectedShell || code == OffsetDiagnostics.Unverified);

    /// <summary>A 3D operation's result as topology rather than as the source's class: a Solid, or a Part of several.</summary>
    internal static Shape Make3DResult(Shape shape)
    {
        var result = TopoUtil.Downcast(shape);
        if (result.IsCompound())
            result = TopoUtil.Downcast(TopoUtil.UnwrapCompound((Compound)result));
        if (result.IsCompound())
            return ShapeExtensions.MakeComposite(TopoUtil.TopLevelShapes(result));
        return (Solid)result;
    }

    /// <summary>
    /// The largest size that works, to within <paramref name="tolerance"/>: the geometry's <paramref name="proved"/> limit if it works,
    /// then the largest size below it that isn't taken as the limit, if that works, and otherwise halving (0, <paramref name="windowMax"/>),
    /// without trying at or past the limit, which can't fit (decision 1900).
    /// </summary>
    internal static Result<double> Largest(SizeBound? proved, Func<double, bool> works, double windowMax, double? tolerance, int? iterations,
                                           DiagnosticCode failed, string what)
    {
        double? limit = proved?.Value;
        // The precision given, or the search rule's for the size reached (decision 3707): 1e-3 of it, at least 1e-6; with
        // none given, as many halvings as that takes, up to 40
        var rule = ModelingTolerances.Current.Search;
        double Precision(double size) => tolerance ?? rule.Apply(size).Value;
        int maxIterations = iterations ?? 40;
        double? Search(double windowMin, double windowMax, int iteration)
        {
            var windowMid = (windowMin + windowMax) / 2;
            // The last try failed, but the window has closed on one that worked
            if (iteration == maxIterations && windowMin > 0 && windowMid - windowMin <= Precision(windowMin))
                return windowMin;
            if (iteration == maxIterations)
                return null;
            // Do these numbers work? If not, try the smaller window. Past the limit they don't, so it isn't asked (decision 1900):
            // the same halving, so the same answer, without the tries that can't fit
            if (windowMid >= limit || !works(windowMid))
                return Search(windowMin, windowMid, iteration + 1);
            // They work: close enough, or try the larger window
            return windowMid - windowMin <= Precision(windowMid) ? windowMid : Search(windowMid, windowMax, iteration + 1);
        }
        if (proved is { } most)
        {
            if (works(most.Value))
                return Result<double>.Success(most.Value);
            // Where the limit itself can't be built, just below it often can: an arc's chamfer to a point, a fillet using up a face
            if (most.SafeMaximum > 0 && works(most.SafeMaximum))
                return Result<double>.Success(most.SafeMaximum);
        }
        // Where nothing was found in the whole window, the window up to the bound, halved as often: the bound's own size can stop
        // fitting before it (a round through a wall beside the edge, lane FF), and the whole window's halvings were too coarse for it.
        // Only after, so that every size found before is found the same
        return (Search(0.0, windowMax, 0) ?? (limit is { } bound && bound < windowMax ? Search(0.0, bound, 0) : null)) is { } found ? Result<double>.Success(found)
            : Result<double>.Failure(Diagnostic.Error(failed, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                  $"No {what} that builds was found to within {(tolerance is { } t ? Formatting.Number(t) : $"{rule.FeatureFactor:G3} of itself")} in {maxIterations} halvings: none may fit.")));
    }

    /// <summary>
    /// The edges the kernel's errors name (each faulty contour's, tangent edges not selected among them), each once in the order
    /// met: empty if they name none, which means the edges at fault aren't known, not that there are none.
    /// </summary>
    private static Shape[] EdgesAtFault(System.Collections.Immutable.ImmutableArray<Diagnostic> diagnostics)
    {
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        return [.. diagnostics.Where(d => d.IsError).SelectMany(d => d.Shapes).Where(s => s.Type == ShapeKind.Edge && seen.Add(s))];
    }

    /// <summary>The kernel's own account of a fillet or chamfer that doesn't fit, which says more than a general failure can.</summary>
    // Within this (radians) of 180°, an angle and the opening count as reaching it: the chamfer would be as long as the edges
    // are many times over, and the opening, read from the faces' normals, is itself rounded
    private const double ClosesNever = 1e-9;

    // The angle two planar faces make at an edge, on the side the chamfer cuts or fills: π less the angle of their outward normals,
    // the faces as the shape holds them. Null where either face isn't a plane, the edge hasn't two faces, or the faces are
    // tangent there
    private static double? PlanarOpening(Shape shape, ShapeGraph graph, Edge edge, Face reference)
    {
        var faces = graph.Ancestors(edge, ShapeKind.Face).Select(f => (Face)f)
                         .DistinctBy(f => f, ShapeComparer<Face>.Same).ToList();
        if (faces.Count != 2 || !faces.Any(f => f.IsSame(reference)))
            return null;
        // The faces' orientation in the shape, as its explorer gives them, so that both normals point out of the material
        var oriented = faces.Select(f => shape.Faces().FirstOrDefault(g => g.IsSame(f))).ToList();
        if (oriented.Any(f => f.IsEmpty) || !oriented.All(f => f.TryGetPlane(out _)))
            return null;
        Vector3D n1 = oriented[0].NormalAt(), n2 = oriented[1].NormalAt();
        double cosine = Math.Clamp(n1.Dot(n2) / (n1.Magnitude * n2.Magnitude), -1, 1);
        if (1 - Math.Abs(cosine) < 1e-12)
            return null;
        return Math.Acos(-cosine);
    }

    // The chamfer rule's tolerance for these edges on this shape. The search for the largest builds with it too (state false: nothing said), or
    // the size it found might not build (decision 86108)
    private static Kerf.Fillets.ChamferOptions ChamferOptionsFor(Shape shape, List<Edge> edges, bool state, Kerf.Fillets.ChamferOptions? options = null)
    {
        var (feature, _) = ToleranceSizes.Of(edges.Select(e => (Shape)e));
        var (part, extent) = ToleranceSizes.Of(shape);
        return (options ?? Kerf.Fillets.ChamferOptions.Default) with
        {
            Tolerance = ToleranceSizes.Applied(null, ModelingTolerances.Current.Chamfer, "chamfer", feature, part, extent, state, judged: !state).Value,
        };
    }

    // The kernel's options for a fillet of a radius: the tolerance given, or the rule's for this radius on this shape (decision 3704),
    // a default stated, but not by a search's tries (state false), which build with the same (decision 86108)
    internal static Kerf.Fillets.FilletOptions FilletOptionsFor(Shape shape, double radius, double? tolerance, bool state)
    {
        var (part, extent) = ToleranceSizes.Of(shape);
        var applied = ToleranceSizes.Applied(tolerance, ModelingTolerances.Current.Fillet, "fillet", Math.Abs(radius), part, extent, state, judged: !state);
        return new Kerf.Fillets.FilletOptions { Tolerances = new Kerf.Fillets.FilletTolerances { Approximation3D = applied.Value } };
    }

    // Whether a fillet or chamfer of a size fits, for the largest one's search: built, and not by cutting through a wall beside its
    // edges or running past the end of a face beside them, which build only with a warning (lane FF; decisions 3179 and 3183). Before them the search took the shelled box's whole side, 42, as the largest round of its 2 mm wall's edge
    private static bool Fits<T>(Result<T> made) =>
        made.IsSuccess && !made.Diagnostics.Any(d => d.Code == FilletDiagnostics.ThroughWall || d.Code == FilletDiagnostics.PastFaceEnd || d.Code == FilletDiagnostics.PastArcEnd);

    private static string? TooLargeMessage(System.Collections.Immutable.ImmutableArray<Diagnostic> diagnostics) =>
        diagnostics.FirstOrDefault(d => d.Code == FilletDiagnostics.TooLarge)?.Message;

    /// <summary>What the kernel says of a failed fillet or chamfer, to follow a sentence; empty where it says nothing.</summary>
    private static string KernelReason(System.Collections.Immutable.ImmutableArray<Diagnostic> diagnostics) =>
        diagnostics.FirstOrDefault(d => d.IsError && d.Message.Length > 0)?.Message is { } reason ? $" {reason}" : "";

    /// <summary>
    /// The faulty contours of a failed fillet, in terms of the caller's selected edges: the kernel reports each faulty contour
    /// after its first error, with the contour's status as its code and the contour's edges.
    /// </summary>
    private static string FilletFailureDetails(System.Collections.Immutable.ImmutableArray<Diagnostic> diagnostics, List<Edge> edges)
    {
        var faulty = new Dictionary<string, HashSet<Edge>>();
        var order = new List<string>();
        foreach (var contour in diagnostics.Where(d => d.IsError).Skip(1))
        {
            var reason = contour.Code.Value switch
            {
                "fillet.walking-failed" => "walking failure",
                "fillet.no-starting-solution" => "no starting solution",
                "fillet.twisted-surface" => "twisted surface",
                "fillet.too-large" => "too large",
                _ => "no surface could be made",
            };
            // A failure that names no edge isn't a contour's
            if (!contour.Shapes.Any(s => s.Type == ShapeKind.Edge))
                continue;
            if (!faulty.TryGetValue(reason, out var set))
            {
                faulty[reason] = set = new(ShapeComparer<Edge>.Same);
                order.Add(reason);
            }
            foreach (var edge in contour.Shapes.Where(s => s.Type == ShapeKind.Edge))
                set.Add((Edge)edge);
        }
        if (faulty.Count == 0)
            return "";
        var selected = edges.Select(e => e).ToList();
        var rejected = new HashSet<int>();
        var groups = new List<string>();
        foreach (var reason in order)
        {
            var set = faulty[reason];
            var entries = new List<string>();
            for (int i = 0; i < selected.Count; i++)
                if (set.Contains(selected[i]))
                {
                    rejected.Add(i);
                    entries.Add($"[{i}] at {selected[i].Center().Describe("G6")}");
                }
            var tangentCount = set.Count(e => !selected.Contains(e, ShapeComparer<Edge>.Same));
            if (tangentCount > 0)
                entries.Add($"{tangentCount} additional tangent {(tangentCount == 1 ? "edge" : "edges")}");
            groups.Add($"{reason}: {string.Join(", ", entries)}");
        }
        return $" on {rejected.Count} of {edges.Count} edges ({string.Join("; ", groups)})";
    }

    /// <summary>The results without vertices and edges that lie on higher-dimensional ones.</summary>
    private static List<Shape> FilterRedundantTouches(List<Shape> items, double tolerance)
    {
        var edges = items.OfKind<Edge>().ToList();
        var faces = items.OfKind<Face>().ToList();
        var solids = items.OfKind<Solid>().ToList();
        return items.Where(r =>
            !(r.TryAs(out Vertex v) && (edges.Any(e => e.DistanceTo(v) <= tolerance) || faces.Any(f => f.DistanceTo(v) <= tolerance)
                                || solids.SelectMany(s => s.Faces()).Any(sf => sf.DistanceTo(v) <= tolerance)))
            && !(r.TryAs(out Edge e2) && faces.Any(f => f.DistanceTo(e2.Center()) <= tolerance))).ToList();
    }
}

/// <summary>The module-level functions of build123d's topology/three_d.py.</summary>
internal static class ThreeD
{
    /// <summary>
    /// The same solid with FORWARD flags on itself and its shells. <c>BRepOffsetAPI_MakeThickSolid</c> can return a solid
    /// whose faces point inward under a REVERSED flag on the solid, which <c>BRepFilletAPI_MakeFillet</c> misreads as an
    /// inside-out solid; rebuilding it FORWARD, each face carrying the orientation it had in effect, keeps the geometry.
    /// </summary>
    internal static Shape ForwardSolid(Solid solid)
    {
        var flags = new List<Orientation> { solid.Orientation };
        foreach (var shell in solid.Children)
            flags.Add(shell.Orientation);
        if (flags.All(f => f == Orientation.Forward))
            return solid;
        var forwardShells = new List<Shell>();
        foreach (var shell in solid.Children)   // orientations composed
            forwardShells.Add(Shell.Create(shell.Children.Select(f => (Face)f)));
        return Solid.Create(forwardShells);
    }
}
