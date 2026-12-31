// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// The curvature-continuous round (<see cref="FilletSection.Curvature"/>; lane FSH, decisions 195401 to 195406): Kerf's circular fillet of the same radius, with
/// all its checks, and each of its round faces then replaced by the surface that <see cref="CurvatureSection"/> sweeps between the same two contact lines.
/// </summary>
/// <remarks>
/// <para><b>What makes a result right.</b> The circular round's solid is right. The new one differs from it only in the region between the arc and the new section, swept
/// along the edge and ended by the same two end faces: the lens. So the new solid is right where (1) the round's face is bounded by its two contact lines
/// and two ends, each on one face, or closes on itself; (2) the section meets each side with its curvature and stays off it in between, and doesn't cross itself;
/// (3) the ends don't reach each other; and (4) nothing else of the solid is in the lens or touches it. (1) and (3) are read, (2) is proved from the section's
/// polynomials (<see cref="CurvatureSection.Problem"/>), and (4) is measured. Where one doesn't hold, or can't be told, the round is refused.</para>
/// </remarks>
internal static partial class FilletLimits
{
    // A direction off parallel or square by more than this over the round's length isn't taken for it
    private const double SquareWithin = 1e-9;

    /// <summary>The fillet whose section is <see cref="FilletSection.Curvature"/>. <paramref name="circular"/> makes the circular fillet of the same specs on a shape.</summary>
    internal static Result<ShapeWithHistory<Shape>> CurvatureFillet(Shape shape, EdgeFillet[] given, FilletOptions options,
        Func<Shape, EdgeFillet[], FilletOptions, Result<ShapeWithHistory<Shape>>> circular, IProgress<double>? progress, CancellationToken cancellationToken)
    {
        // Built near the origin and moved back, a face is only as right as the digits of where it lies
        double far = 0;
        if (LocalFrame.Shift(shape) is { } shift)
        {
            Vertex corner = shape.AllVertices()[0];
            far = Math.Max(Math.Abs(corner.Point.X), Math.Max(Math.Abs(corner.Point.Y), Math.Abs(corner.Point.Z)));
            return Unwarned(InexactFits.Watched(() => LocalFrame.Run(shape, shift,
                (local, toLocal) => Here(local, [.. given.Select(s => s with { Edge = (Edge)toLocal(s.Edge) })]),
                () => Here(shape, given),
                static error => LocalFrame.AccuracyFailure(error, FilletDiagnostics.Failed, FilletDiagnostics.InterruptedByFault,
                    FilletDiagnostics.WalkingFailed, FilletDiagnostics.NoStartingSolution, FilletDiagnostics.ConnectionError,
                    FilletDiagnostics.TangencyError, FilletDiagnostics.TwistedSurface, FilletDiagnostics.NoFace),
                options.CheckResult)));
        }
        return Unwarned(InexactFits.Watched(() => Here(shape, given)));

        // Nothing is given that something warned of, whichever stage it was
        Result<ShapeWithHistory<Shape>> Unwarned(Result<ShapeWithHistory<Shape>> built) =>
            built.IsSuccess && built.Diagnostics.FirstOrDefault(static d => d.Severity == Severity.Warning) is { } warned
                ? Result<ShapeWithHistory<Shape>>.Failure(NotBuilt(given, $"it comes with a warning ({warned.Message})", builds: true))
                : built;

        Result<ShapeWithHistory<Shape>> Here(Shape solid, EdgeFillet[] specs)
        {
            // An edge given twice, either way round, is one
            specs = [.. specs.Where((s, i) => !specs.Take(i).Any(t => t.Edge.IsSame(s.Edge) && t.Radius == s.Radius && !t.Varies && !s.Varies))];
            // What can be told from the edges alone, before anything is built
            Diagnostic? early;
            using (Cancellation.Enter(Cancellation.Effective(cancellationToken)))
            {
                early = NotForCurvature(solid, specs, options);
            }
            if (early is not null)
            {
                return Refused(Result<ShapeWithHistory<Shape>>.Failure(early));
            }

            // The circular round with its checks, whatever the caller left out: this one stands on its being right. Never with a corner collapsed: what is over such a corner is no ball's
            // round. So where no corner is tight, TightCorners changes nothing
            FilletOptions beneath = options with { Section = FilletSection.Circular, TightCorners = TightCorners.Refuse, CheckResult = true, MeasureRounds = false };
            Result<ShapeWithHistory<Shape>> round = circular(solid, specs, beneath);
            if (!round.TryGetValue(out ShapeWithHistory<Shape>? made))
            {
                // The circular fillet fails on some sets of edges in the one order and builds them in the other
                Result<ShapeWithHistory<Shape>> back = specs.Length > 1 && round.Error?.Code == FilletDiagnostics.Failed
                    ? circular(solid, [.. specs.Reverse()], beneath)
                    : round;
                if (!back.TryGetValue(out made))
                {
                    return Refused(round);
                }
                round = back;
            }
            if (round.Diagnostics.FirstOrDefault(static d => d.Severity == Severity.Warning) is { } warned)
            {
                return Result<ShapeWithHistory<Shape>>.Failure(NotBuilt(specs, $"the circular round of that size, which it is made from, comes with a warning ({warned.Message})", builds: true));
            }
            ImmutableArray<Diagnostic> stated = [];
            Result<ShapeWithHistory<Shape>> done = EngineOperation.Run<Shape>(_ =>
            {
                try
                {
                    (EngineOutcome outcome, stated) = CurvatureFrom(solid, made, specs, far);
                    return outcome;
                }
                catch (NotBuiltException e)
                {
                    Diagnostic refused = e.OffRound ? OffSection(specs, e.Message) : NotBuilt(specs, e.Message, builds: true);
                    return new EngineOutcome(false, static () => default, Failure: refused, MoreFailures: [refused]);
                }
            }, Diagnostic.Error(FilletDiagnostics.Failed, "The curvature-continuous round couldn't be built."), progress, cancellationToken, "The fillet's result", Check);
            return done.TryGetValue(out ShapeWithHistory<Shape>? value)
                ? Result<ShapeWithHistory<Shape>>.Success(value, [.. round.Diagnostics, .. done.Diagnostics, .. stated])
                : done;

            // A refusal where TightCorners.Collapse was asked for and may build the circular round says that the two options don't go together; one that offers it says that it takes the circular section
            Result<ShapeWithHistory<Shape>> Refused(Result<ShapeWithHistory<Shape>> refused)
            {
                if (options.TightCorners == TightCorners.Collapse)
                {
                    using Cancellation.Scope heeded = Cancellation.Enter(Cancellation.Effective(cancellationToken));
                    return TightestCorner(solid, specs, options) is not { } fits ? refused
                        : Result<ShapeWithHistory<Shape>>.Failure(NotBuilt(specs, string.Create(CultureInfo.InvariantCulture,
                            $"the radius is more than the tightest corner beside those edges fits ({fits:G6}), and TightCorners.Collapse, which would use that corner up, isn't made together with FilletSection.Curvature; with the circular section (FilletSection.Circular) and TightCorners.Collapse it may be built"), builds: null));
                }
                return refused.Error is { } error && error.Message.Contains(WithCollapse, StringComparison.Ordinal)
                    ? Result<ShapeWithHistory<Shape>>.Failure(error with { Message = error.Message.Replace(WithCollapse, WithCollapse + " and Section to Circular", StringComparison.Ordinal) })
                    : refused;
            }

            Diagnostic? Check(Shape result)
            {
                var reaches = new Lazy<IReadOnlyList<(Edge Edge, double Reach)>>(() => FilletReaches(solid, specs, options), LazyThreadSafetyMode.None);
                return Validity.ToleranceProblem(result, Math.Max(specs.Max(static s => s.Radius), Validity.LargestTolerance(solid)), "The fillet's result")
                       ?? EdgeCrossings.Problem(solid, result, "The fillet's result", FilletDiagnostics.SelfIntersecting, () => reaches.Value)
                       ?? VolumeChangeProblem(solid, result, reaches.Value, "The fillet's result", "a fillet of these radii");
            }
        }
    }

    /// <summary>Why a curvature-continuous round can't be given: thrown where it is found, said as one refusal.</summary>
    private sealed class NotBuiltException(string message, bool offRound = false) : Exception(message)
    {
        /// <summary>Whether something was built that didn't measure up, rather than not tried.</summary>
        public bool OffRound { get; } = offRound;
    }

    // builds: whether the circular round of that size was made there, or null where the reason says what to do. Kerf.Modeling's own checks of a result may still refuse it, so it isn't said to do
    private static Diagnostic NotBuilt(EdgeFillet[] specs, string why, bool? builds)
    {
        string circular = builds is null ? "" : builds.Value ? " The circular round of the same radius (FilletSection.Circular, the default) was made on the way, and may do." : " A circular round (FilletSection.Circular, the default) may do.";
        return Diagnostic.Error(FilletDiagnostics.SectionNotBuilt, string.Create(CultureInfo.InvariantCulture,
                $"The curvature-continuous round (FilletSection.Curvature) of {specs.Max(static s => s.Largest):G6} on {Edges([.. specs.Select(static s => s.Edge)])} isn't built: {why}.{circular}"))
            .WithShapes(specs.Select(static s => (Shape)s.Edge));
    }

    private const string Instead = "round them with the circular section, or choose edges that don't meet";

    private static Diagnostic OffSection(EdgeFillet[] specs, string why) =>
        Diagnostic.Error(FilletDiagnostics.OffRound, string.Create(CultureInfo.InvariantCulture,
                $"The curvature-continuous round of {specs.Max(static s => s.Largest):G6} on {Edges([.. specs.Select(static s => s.Edge)])} was built and didn't measure up: {why}. The circular round of the same radius (FilletSection.Circular, the default) was made on the way, and may do."))
            .WithShapes(specs.Select(static s => (Shape)s.Edge));

    // The most that the tightest corner beside these edges fits, where their radius is more: what the circular fillet refuses, saying that a collapse may build it (JudgeBends and
    // Chains, as SayingCollapse). Null where none is too tight, where the edges aren't what a collapse is for, as a whole rim, which has no corner, or it can't be told
    private static double? TightestCorner(Shape solid, EdgeFillet[] specs, FilletOptions options)
    {
        if (specs.Any(static s => s.Varies))
        {
            return null;
        }
        try
        {
            var fillet = new MakeFillet(solid, options.SurfaceForm);
            FilletTolerances t = options.Tolerances;
            fillet.SetParams(t.Angular.Radians, t.EdgeChain, t.Parametric, t.Approximation3D, t.Approximation2D, t.Deflection);
            fillet.SetContinuity(options.InternalContinuity, options.AngularTolerance.Radians);
            foreach (EdgeFillet spec in specs)
            {
                fillet.Add(spec.Radius, spec.Edge);
            }
            return FilletBends(solid, fillet) is { Count: > 0 } bends && JudgeBends(bends, fillet, specs, [], out _) is { } bent && Chains(solid, specs, fillet, out _, out _, out _) is not null
                ? bent.TryGetValue(DiagnosticValue.Limit, out double fits) ? fits : specs.Max(static s => s.Radius)
                : null;
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return null;
        }
    }

    // What the edges asked, and those they run on into, say before anything is built
    private static Diagnostic? NotForCurvature(Shape solid, EdgeFillet[] specs, FilletOptions options)
    {
        if (specs.Any(static s => s.Varies))
        {
            return NotBuilt(specs, "a radius that varies along the edge isn't built with this section yet", builds: false);
        }
        if (specs.Where((s, i) => specs.Take(i).Any(t => t.Edge.IsSame(s.Edge))).Select(static s => (EdgeFillet?)s).FirstOrDefault() is { } twice)
        {
            return NotBuilt(specs, $"{Edges([twice.Edge])} is given two radii", builds: false);
        }
        var asked = new HashSet<Shape>(specs.Select(static s => (Shape)s.Edge), ShapeHasher.Instance);
        var neighbours = new Neighbours(solid);
        IReadOnlyList<(Edge Edge, double Reach)> reaches = FilletReaches(solid, specs, options);
        // The end of a round of this section runs on smoothly from the edges it met at a corner. There the circular round of the same size is refused too, and of 0.75 to 1.1 of it (all of 126
        // tried at each, corners of 45 to 150 degrees). Of 0.6 of it 27 were built, of 0.4 and of 0.2 about 50: no rule was found for which, so a smaller one may do and no size is given
        foreach ((Edge edge, _) in reaches)
        {
            if (!asked.Contains(edge) && neighbours.Faces(edge).Any(IsCurvatureRound))
            {
                Edge meets = specs.Select(static s => s.Edge).FirstOrDefault(e => e.AllVertices().Any(v => edge.AllVertices().Any(w => w.IsSame(v))));
                return NotBuilt(specs, $"{(meets.IsDefault ? "an edge asked runs on to" : Edges([meets]) + " meets")} a curvature-continuous round made before, at a sharp corner, where this section can't meet it, nor can the circular one at that round's size or near it; a clearly smaller circular one may build, or round all the edges at that corner with the circular section, starting from the part without that round, or keep curvature-continuous rounds to edges that stand alone", builds: null);
            }
        }
        foreach ((Edge edge, _) in reaches)
        {
            if (!asked.Contains(edge))
            {
                return NotBuilt(specs, $"edges that join smoothly, or turn by less than about 5.7 degrees, aren't made with FilletSection.Curvature yet, and an edge asked runs on into {Edges([edge])}; {Instead}", builds: null);
            }
            IReadOnlyList<Face> beside = neighbours.Faces(edge);
            if (Tool.Degenerated(edge) || beside.Count != 2)
            {
                return NotBuilt(specs, "an edge asked isn't between two faces", builds: false);
            }
            CurveKind curve = new EdgeCurveAdaptor(edge).GetType();
            if (curve is not (CurveKind.Line or CurveKind.Circle))
            {
                return NotBuilt(specs, $"{Edges([edge])} is neither straight nor an arc of a circle, and only those are built with this section yet", builds: false);
            }
            SurfaceKind[] kinds = [.. beside.Select(static f => new FaceSurfaceAdaptor(f, false).GetType())];
            if (kinds.Any(static k => k is not (SurfaceKind.Plane or SurfaceKind.Cylinder)))
            {
                return NotBuilt(specs, $"a face beside {Edges([edge])} is neither flat nor a cylinder, and only those are built with this section yet", builds: false);
            }
            if (curve == CurveKind.Line && kinds.All(static k => k == SurfaceKind.Cylinder))
            {
                return NotBuilt(specs, $"{Edges([edge])} is between two cylinders, where the circular round this one is made from is a fitted surface, and that isn't built with this section yet", builds: false);
            }
        }
        // Where the edges a fillet runs on along can't be found, or how far its round reaches, only the first is given, without a bound
        if (specs.FirstOrDefault(s => !reaches.Any(r => r.Edge.IsSame(s.Edge) && double.IsFinite(r.Reach))) is { Edge.IsDefault: false } untold)
        {
            return NotBuilt(specs, $"how far the round on {Edges([untold.Edge])} reaches couldn't be told", builds: false);
        }
        foreach (EdgeFillet spec in specs)
        {
            foreach (Vertex end in spec.Edge.AllVertices())
            {
                if (specs.FirstOrDefault(s => !s.Edge.IsSame(spec.Edge) && s.Edge.AllVertices().Any(v => v.IsSame(end))) is { Edge.IsDefault: false } other)
                {
                    bool smooth = FilletReaches(solid, [spec], options).Any(r => r.Edge.IsSame(other.Edge));
                    return NotBuilt(specs, $"edges that {(smooth ? "join smoothly, or turn by less than about 5.7 degrees," : "meet at a corner")} aren't made with FilletSection.Curvature yet, and two of those asked {(smooth ? "join" : "meet")} at {LocalFrame.Said(Tool.Pnt(end), Tidy)}; {Instead}", builds: null);
                }
            }
        }
        return null;
    }

    // Whether a face is a round of this section made before, from any file too: swept or turned from a rational Bézier curve with the weights that only such a section has
    private static bool IsCurvatureRound(Face face)
    {
        Surface? surface = Tool.Surface(face);
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        return surface is SweptSurface { BasisCurve: BSplineCurve3D { KnotCount: 2, IsPeriodic: false } curve } && CurvatureSection.HasWeights(curve.Weights);
    }

    // One end of a round: the edge that ends it, the face it lies on, and how far along the edge each point of the section is ended
    private sealed class RoundEnd
    {
        public required Edge Old { get; init; }

        public required Face Beside { get; init; }

        /// <summary>How far along the round (a length on a straight edge, an angle on an arc) the section's point is ended, and its first two derivatives
        /// for the section's.</summary>
        public required Func<Point2D, Vector2D, Vector2D, (double At, double First, double Second)> Along { get; init; }

        /// <summary>Whether that is a linear function of the point.</summary>
        public required bool Flat { get; init; }

        /// <summary>The other place a line along the edge from the section's point meets a cylinder it ends on; null for a plane.</summary>
        public Func<Point2D, double>? Other { get; init; }

        /// <summary><see cref="Along"/> beside a contact where the line along the edge only touches the cylinder, for the section's point moved from that contact: the
        /// square root in it is then of a number near nought, and is taken from the move itself. Null for a plane.</summary>
        public Func<int, Vector2D, Vector2D, Vector2D, (double At, double First, double Second)>? Touching { get; init; }

        /// <summary>
        /// What to say of a cylinder that the round ends on, if the end isn't built: a side of the edge runs into it very nearly tangent, or the line where the round meets a side does, while the
        /// side itself cuts it. The place where the round ends moves by the square root of how far off that is, so an error in the last digits of a file's numbers is enough to move it beyond
        /// the tolerance. Null if neither.
        /// </summary>
        public string? NearlyTangent { get; init; }

        public Edge Made { get; set; }
    }

    // A side of the edge is all but tangent to the cylinder at the end. By how much is given, as drawn exactly tangent it is built
    private static string SideNearlyTangent(double off) => string.Create(CultureInfo.InvariantCulture,
        $"a face beside the edge runs into the cylinder that the round ends on very nearly tangent, but {Math.Abs(off):G2} off; the same part drawn exactly tangent is built");

    // No side is: the line where the round meets one is. Drawn exactly so it isn't built either, and it is the size that puts the line there: a smaller one puts it
    // nearer the edge, which the cylinder cuts, so inside it
    private const string BorderNearlyTouches =
        "the line where the round meets a face beside the edge only just touches the cylinder that the round ends on, or runs very close to touching it; a somewhat smaller size, or the circular section, may do";

    // One face of the circular fillet and what takes its place. Points are in the frame of the section: X and Y in its plane, at the start of the round
    private sealed class CurvatureRound
    {
        public required Face Old { get; init; }

        public required Edge[] Contacts { get; init; }

        public required Face[] Beside { get; init; }

        /// <summary>The axis of an arc's round; null for a straight one.</summary>
        public required bool Turned { get; init; }

        public required Point3D Origin { get; init; }

        public required Vector3D X { get; init; }

        public required Vector3D Y { get; init; }

        public required Vector3D Run { get; init; }

        public required CurvatureSection Section { get; init; }

        public required RoundEnd[] Ends { get; init; }

        /// <summary>The material on the ball's side: the round of a convex edge.</summary>
        public required bool Convex { get; init; }

        public Surface Surface { get; set; } = null!;

        public Face Made { get; set; }

        public Edge[] NewContacts { get; } = new Edge[2];

        /// <summary>The section's point p, that far along.</summary>
        public Point3D At(Point2D p, double along) => Origin.Translated(From(p, along));

        /// <summary>The same with the round's origin moved to the model's, where what is measured against it is taken by <see cref="Home"/>: far away, rounding can
        /// keep a distance from being proved.</summary>
        public Point3D Near(Point2D p, double along) => Point3D.Origin.Translated(From(p, along));

        public Placement Home => Placement.Translation(Point3D.Origin - Origin);

        private Vector3D From(Point2D p, double along) => Direction(new Vector2D(p.X, p.Y), along) + (Turned ? Vector3D.Zero : Run * along);

        /// <summary>The section's direction v, that far along.</summary>
        public Vector3D Direction(Vector2D v, double along) => Turned ? (X * Math.Cos(along) + Run.Cross(X) * Math.Sin(along)) * v.X + Y * v.Y : X * v.X + Y * v.Y;

        /// <summary>A point as the section's point and how far along it is.</summary>
        public (Point2D P, double Along) Place(Point3D at)
        {
            Vector3D from = new(Origin, at);
            if (!Turned)
            {
                return (new Point2D(from.Dot(X), from.Dot(Y)), from.Dot(Run));
            }
            double x = from.Dot(X), z = from.Dot(Run.Cross(X));
            double angle = Math.Atan2(z, x);
            return (new Point2D(Math.Sqrt(x * x + z * z), from.Dot(Y)), angle < -1e-9 ? angle + 2 * Math.PI : angle);
        }

        public (double Low, double High) Extent(Point2D p, Vector2D d = default)
        {
            if (Ends.Length == 0)
            {
                return (0, 2 * Math.PI);
            }
            return (Ends[0].Along(p, d, default).At, Ends[1].Along(p, d, default).At);
        }
    }

    // The circular fillet with each of its round faces replaced
    private static (EngineOutcome Outcome, ImmutableArray<Diagnostic> Stated) CurvatureFrom(Shape solid, ShapeWithHistory<Shape> filleted, EdgeFillet[] specs, double far)
    {
        Shape before = filleted.Shape;
        var neighbours = new Neighbours(before);
        var rounds = new List<(EdgeFillet Spec, CurvatureRound Round)>();
        foreach (EdgeFillet spec in specs)
        {
            Face[] made = [.. filleted.History.Generated(spec.Edge).Where(static s => s.Type == ShapeKind.Face).Select(static s => ShapeCasts.Face(s))];
            if (made.Length != 1)
            {
                throw new NotBuiltException(made.Length == 0 ? "an edge asked has no round, as its faces meet smoothly there" : "an edge's round is in more than one piece, and that isn't built with this section yet");
            }
            Face face = before.AllFaces().FirstOrDefault(f => f.IsSame(made[0]));
            if (face.IsDefault || rounds.Any(r => r.Round.Old.IsSame(face)))
            {
                throw new NotBuiltException("the edges' rounds run into one another");
            }
            if (neighbours.Edges(face).SelectMany(e => neighbours.Faces(e)).Any(f => !f.IsSame(face) && specs.Any(s => filleted.History.Generated(s.Edge).Any(g => g.IsSame(f)))))
            {
                throw new NotBuiltException("two edges' rounds meet, or use up the face between them, and that isn't built with this section yet");
            }
            rounds.Add((spec, ReadRound(neighbours, face, spec.Radius)));
        }
        Face[] old = [.. rounds.Select(static r => r.Round.Old)];

        // Nothing else rounded: any other face of the circular solid is one of the faces given, whole or cut back
        var kept = new HashSet<Shape>(solid.AllFaces().SelectMany(f => filleted.History.Modified(f).Append(f)), ShapeHasher.Instance);
        HashSet<(Surface, Placement)> given = [.. solid.AllFaces().Select(Lying)];
        if (before.AllFaces().FirstOrDefault(f => !old.Any(o => o.IsSame(f)) && !kept.Contains(f) && !given.Contains(Lying(f))) is { IsDefault: false } extra)
        {
            throw new NotBuiltException($"the circular round also made a face, at {LocalFrame.Said(Tool.Pnt(extra.AllVertices()[0]), "G6")}, that is no asked edge's round");
        }

        var builder = new BrepBuilder();
        var reshape = new ReShape();
        reshape.ModeConsiderLocation(true);
        foreach ((_, CurvatureRound round) in rounds)
        {
            MakeRound(builder, round);
            for (int i = 0; i < 2; i++)
            {
                reshape.Replace(round.Contacts[i].Oriented(Orientation.Forward), round.NewContacts[i]);
            }
            foreach (RoundEnd end in round.Ends)
            {
                // The new edge runs from the first side's contact to the second's; the old one either way
                bool same = Tool.Pnt(FirstVertex(end.Old)).DistanceTo(round.At(round.Section.Contact(0), end.Along(round.Section.Contact(0), default, default).At))
                            < Tool.Pnt(FirstVertex(end.Old)).DistanceTo(round.At(round.Section.Contact(1), end.Along(round.Section.Contact(1), default, default).At));
                reshape.Replace(end.Old.Oriented(Orientation.Forward), end.Made.Oriented(same ? Orientation.Forward : Orientation.Reversed));
            }
            reshape.Replace(round.Old.Oriented(Orientation.Forward), round.Made.Oriented(OutwardAlike(round)));
        }
        Shape result = reshape.Apply(before);
        if (result.IsDefault || result.AllFaces().Length != before.AllFaces().Length || result.AllSolids().Length != before.AllSolids().Length)
        {
            throw new NotBuiltException("the round's face couldn't be put in the place of the circular one's");
        }
        History history = new(filleted.History.ToEngine());
        history.Merge(reshape.History(), keepsMakers: true);
        Shape[] coded = [.. rounds.SelectMany(static r => r.Round.NewContacts).Select(static e => (Shape)e)];
        result = BrepLibrary.RegularityEncoded(result, coded, out History smooth);
        history.Merge(smooth, keepsMakers: true);

        // On the solid as it came out: nothing in the lens, the volume the lens's, and the surfaces measured
        var after = new Neighbours(result);
        var stated = ImmutableArray.CreateBuilder<Diagnostic>();
        double lens = 0;
        var still = new HashSet<Shape>(before.AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance);
        Face[] gone = [.. solid.AllFaces().Where(f => !still.Contains(f) && !filleted.History.Modified(f).Any(still.Contains))];
        foreach ((EdgeFillet spec, CurvatureRound round) in rounds)
        {
            Face now = result.AllFaces().FirstOrDefault(f => ReferenceEquals(Tool.Surface(f, out _), round.Surface));
            if (now.IsDefault)
            {
                throw new NotBuiltException("the round's face couldn't be found in the result");
            }
            List<Face> rest = ClearLens(solid, gone, result, after, round, now, spec.Edge);
            ClearFill(result, round, now, spec.Edge, rest);
            lens += LensVolume(round);
            (double off, double bend) = MeasuredRound(after, round, now);
            double allowed = Math.Max(1e-7, 1e-9 * spec.Radius);
            if (!(off <= allowed))
            {
                throw new NotBuiltException(string.Create(CultureInfo.InvariantCulture, $"it is {off:G3} from its section, where {allowed:G3} is allowed"), offRound: true);
            }
            if (!(bend * spec.Radius <= 1e-6))
            {
                throw new NotBuiltException(string.Create(CultureInfo.InvariantCulture, $"its curvature is {bend:G3} from a face's where they join"), offRound: true);
            }
            double extent = new[] { round.At(round.Section.Contact(0), 0) }.Max(static p => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
            Figure figure = Figure.Measured(off, Math.Max(Math.Max(extent, far), spec.Radius));
            stated.Add(Diagnostic.Info(FilletDiagnostics.RoundMeasured, string.Create(CultureInfo.InvariantCulture,
                    $"The curvature-continuous round on {Edges([spec.Edge])}, between the contacts of a ball of radius {spec.Radius:G6}, is within {figure.Value:G3} of its section, swept along the edge, and its curvature within {bend:G3} of the faces' along both joins (measured on the face as built and along its boundary)."))
                .WithShapes([(Shape)now]).WithValue("deviation", figure.Value).WithValue("curvature-deviation", bend));
        }
        (double change, Func<double> error) = VolumeApart(result, before, [.. rounds.Select(static r => r.Round)]);
        double rough = rounds.Sum(static r => LensScale(r.Round));
        if (!(Math.Abs(change - lens) <= 1e-6 * rough) && !(Math.Abs(change - lens) <= 1e-6 * rough + error()))
        {
            // Of several rounds it isn't known which one's volume is out
            if (rounds is [(_, { Ends: var ends })] && ends.FirstOrDefault(static e => e.NearlyTangent is not null) is { NearlyTangent: { } nearly })
            {
                throw new NotBuiltException(nearly);
            }
            throw new NotBuiltException(string.Create(CultureInfo.InvariantCulture, $"its volume is {change - lens:G3} from what its section gives"), offRound: true);
        }
        return (new EngineOutcome(true, () => result, history), stated.ToImmutable());
    }

    private static Vertex FirstVertex(Edge edge) => Exploration.FirstVertex(ShapeCasts.Edge(edge.Oriented(Orientation.Forward)));

    private const string UsedUp = "the round of that size uses up a face beside the edge, and leaves none of it to be continuous with; a smaller one leaves some";

    // The round's section, frame and ends read from the circular fillet's face
    private static CurvatureRound ReadRound(Neighbours neighbours, Face face, double radius)
    {
        var adaptor = new FaceSurfaceAdaptor(face, false);
        bool turned = adaptor.GetType() == SurfaceKind.Torus;
        if (adaptor.GetType() == SurfaceKind.Sphere)
        {
            throw new NotBuiltException(UsedUp); // round a boss's top at the boss's own radius
        }
        if (!turned && adaptor.GetType() != SurfaceKind.Cylinder)
        {
            throw new NotBuiltException("only a round whose section is the same all along the edge is built with this section yet (a straight edge along its faces, or an arc about their axis)");
        }
        double minor = turned ? adaptor.Torus().MinorRadius : adaptor.Cylinder().Radius;
        if (!(Math.Abs(minor - radius) <= 1e-7 + 1e-9 * radius))
        {
            throw new NotBuiltException("the circular round came out at another radius");
        }
        Axis3D axis = turned ? adaptor.Torus().Axis : adaptor.Cylinder().Axis;
        Vector3D run = new(axis.Direction);

        // The contact lines run along the axis, or about it; the other edges end the round
        var contacts = new List<(Edge Edge, Face Beside)>();
        var ends = new List<(Edge Edge, Face Beside)>();
        foreach (Edge edge in neighbours.Edges(face))
        {
            Face[] beside = [.. neighbours.Faces(edge).Where(f => !f.IsSame(face))];
            if (beside.Length == 0 && turned && Tool.IsClosed(edge, face))
            {
                continue; // the seam of a round that goes all the way
            }
            if (beside.Length != 1 || Tool.Degenerated(edge))
            {
                throw new NotBuiltException("an edge of the circular round isn't between it and one other face");
            }
            var curve = new EdgeCurveAdaptor(edge);
            bool along = turned
                ? curve.GetType() == CurveKind.Circle && curve.Circle() is var circle && new Vector3D(circle.Axis.Direction).Cross(run).Magnitude < SquareWithin
                  && new Vector3D(axis.Origin, circle.Origin).Cross(run).Magnitude < Tolerance
                : curve.GetType() == CurveKind.Line && new Vector3D(curve.Line().Direction).Cross(run).Magnitude < SquareWithin;
            (along ? contacts : ends).Add((edge, beside[0]));
        }
        if (contacts.Count != 2)
        {
            // A third face at the line is one that begins where a face beside the edge ends, as a shell's hollow does at its rim
            throw new NotBuiltException(contacts.Count > 2 && contacts.Where((c, i) => !contacts.Take(i).Any(o => o.Beside.IsSame(c.Beside))).Count() > 2
                ? "the round of that size reaches all the way across a face beside the edge, and leaves none of it there to be continuous with; a smaller one leaves some"
                : "something beside the edge cuts into the line where the round meets a face, or the round uses that face up");
        }
        if (ends.Count != 2 && !(turned && ends.Count == 0))
        {
            throw new NotBuiltException("the round ends on more than one face");
        }

        // The frame: on the axis, X and Y across a straight round, or X out to the arc's start and Y the axis
        Point3D from = Tool.Pnt(FirstVertex(contacts[0].Edge));
        Point3D origin;
        Vector3D x, y;
        if (turned)
        {
            origin = axis.Origin;
            Point3D start = from;
            if (ends.Count == 2)
            {
                // Which of the ends the arc runs up from, about the axis: the way the first contact runs
                var arc = new EdgeCurveAdaptor(contacts[0].Edge);
                bool forward = new Vector3D(arc.Circle().Axis.Direction).Dot(run) > 0;
                start = arc.Value(forward ? arc.FirstParameter() : arc.LastParameter());
            }
            Vector3D radial = new(origin, start);
            radial -= run * radial.Dot(run);
            x = radial * (1 / radial.Magnitude);
            y = run;
        }
        else
        {
            origin = axis.Origin.Translated(run * new Vector3D(axis.Origin, from).Dot(run));
            CoordinateSystem frame = adaptor.Cylinder().CoordinateSystem;
            x = new Vector3D(frame.XDirection);
            y = run.Cross(x);
        }
        Point2D near = turned ? new Point2D(adaptor.Torus().MajorRadius, 0) : new Point2D(0, 0);
        double length = contacts.Max(static c => c.Edge.AllVertices().Max(v => c.Edge.AllVertices().Max(w => v.Point.DistanceTo(w.Point)))) + radius;
        CurvatureSection.Side[] sides = [SideAt(contacts[0].Beside), SideAt(contacts[1].Beside)];
        // At a size that fits exactly the round uses a face up, and its contact line lies on the face beyond, which it isn't tangent to
        if (!sides.All(s => Math.Abs(Math.Min(Math.Abs(s.Off(near, true)), Math.Abs(s.Off(near, false))) - radius) <= 1e-6 * Math.Max(1, radius)))
        {
            throw new NotBuiltException(UsedUp);
        }
        if (CurvatureSection.Of(sides[0], sides[1], radius, near) is not { } section || !(section.Centre.DistanceTo(near) <= 1e-6 * Math.Max(1, radius)))
        {
            throw new NotBuiltException("the faces beside the edge meet too nearly flat, or too sharply, for this section");
        }
        if (section.Problem() is { } unsound)
        {
            throw new NotBuiltException(unsound);
        }

        var round = new CurvatureRound
        {
            Old = face,
            Contacts = [contacts[0].Edge, contacts[1].Edge],
            Beside = [contacts[0].Beside, contacts[1].Beside],
            Turned = turned,
            Origin = origin,
            X = x,
            Y = y,
            Run = run,
            Section = section,
            Ends = new RoundEnd[ends.Count],
            Convex = OutwardFromBall(face, turned),
        };

        // The contacts found are the circular round's own lines
        for (int i = 0; i < 2; i++)
        {
            var curve = new EdgeCurveAdaptor(round.Contacts[i]);
            for (int k = 0; k <= 4; k++)
            {
                (Point2D p, _) = round.Place(curve.Value(curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * k / 4));
                if (!(p.DistanceTo(section.Contact(i)) <= Math.Max(Tolerance, 1e-9 * length)))
                {
                    throw new NotBuiltException("the circular round's own contact isn't where a ball between the two faces touches them");
                }
            }
        }
        if (ends.Count == 2)
        {
            RoundEnd one = EndOf(round, ends[0].Edge, ends[0].Beside), other = EndOf(round, ends[1].Edge, ends[1].Beside);
            Point2D at = section.Contact(0);
            bool swap = one.Along(at, default, default).At > other.Along(at, default, default).At;
            (round.Ends[0], round.Ends[1]) = swap ? (other, one) : (one, other);
        }
        return round;

        // A face as the section sees it
        CurvatureSection.Side SideAt(Face beside)
        {
            var surface = new FaceSurfaceAdaptor(beside, false);
            if (surface.GetType() == SurfaceKind.Plane)
            {
                Plane3D plane = surface.Plane();
                Vector3D normal = new(plane.Axis.Direction);
                double lean = turned ? normal.Cross(run).Magnitude : Math.Abs(normal.Dot(run));
                if (lean * length < Tolerance && lean < 1e-6)
                {
                    var flat = new Vector2D(normal.Dot(x), normal.Dot(y));
                    flat *= 1 / flat.Magnitude;
                    double offset = new Vector3D(origin, plane.Origin).Dot(normal);
                    return flat.X * near.X + flat.Y * near.Y > offset ? new(flat, offset, default, 0) : new(-flat, -offset, default, 0);
                }
            }
            else if (surface.GetType() == SurfaceKind.Cylinder)
            {
                Cylinder3D cylinder = surface.Cylinder();
                Vector3D direction = new(cylinder.Axis.Direction);
                double lean = direction.Cross(run).Magnitude;
                Vector3D to = new(origin, cylinder.Axis.Origin);
                to -= direction * to.Dot(direction);
                if (lean * length < Tolerance && lean < 1e-6)
                {
                    if (!turned)
                    {
                        return new(default, 0, new Point2D(to.Dot(x), to.Dot(y)), cylinder.Radius);
                    }
                    if (to.Magnitude < Tolerance)
                    {
                        return near.X > cylinder.Radius ? new(new Vector2D(1, 0), cylinder.Radius, default, 0) : new(new Vector2D(-1, 0), -cylinder.Radius, default, 0);
                    }
                }
            }
            throw new NotBuiltException("a face beside the edge is neither a plane nor a cylinder that keeps the section the same all along it");
        }
    }

    // Whether the solid lies on the ball's side of the circular round's face: its outward normal points away from the ball's centre
    private static bool OutwardFromBall(Face face, bool turned)
    {
        var surface = new FaceSurfaceAdaptor(face);
        double u = 0.5 * (surface.FirstUParameter() + surface.LastUParameter()), v = 0.5 * (surface.FirstVParameter() + surface.LastVParameter());
        surface.D1(u, v, out Point3D at, out Vector3D du, out Vector3D dv);
        Point3D centre;
        if (turned)
        {
            Torus3D torus = surface.Torus();
            Vector3D axis = new(torus.Axis.Direction), from = new(torus.Origin, at);
            Vector3D radial = from - axis * from.Dot(axis);
            centre = torus.Origin.Translated(radial * (torus.MajorRadius / radial.Magnitude));
        }
        else
        {
            Axis3D axis = surface.Cylinder().Axis;
            centre = axis.Origin.Translated(new Vector3D(axis.Direction) * new Vector3D(axis.Origin, at).Dot(new Vector3D(axis.Direction)));
        }
        double outward = du.Cross(dv).Dot(new Vector3D(centre, at));
        return outward > 0 != (face.Orientation == Orientation.Reversed);
    }

    // The new face turned as the circular one it replaces, which is taken forward: its outward normal away from the ball, or towards it, alike
    private static Orientation OutwardAlike(CurvatureRound round)
    {
        bool away = OutwardFromBall(ShapeCasts.Face(round.Old.Oriented(Orientation.Forward)), round.Turned);
        (Point2D p, _, _) = round.Section.At(0.5);
        (double low, double high) = round.Extent(p);
        double along = 0.5 * (low + high);
        round.Surface.D1(round.Turned ? along : 0.5, round.Turned ? 0.5 : along, out Point3D at, out Vector3D du, out Vector3D dv);
        bool now = du.Cross(dv).Dot(new Vector3D(round.At(round.Section.Centre, along), at)) > 0;
        return now == away ? Orientation.Forward : Orientation.Reversed;
    }

    // An end of the round, on a plane or a cylinder
    private static RoundEnd EndOf(CurvatureRound round, Edge edge, Face beside)
    {
        var surface = new FaceSurfaceAdaptor(beside, false);
        CurvatureSection section = round.Section;
        string? nearly = null;
        if (surface.GetType() == SurfaceKind.Plane)
        {
            Plane3D plane = surface.Plane();
            Vector3D normal = new(plane.Axis.Direction);
            if (!round.Turned)
            {
                double across = normal.Dot(round.Run);
                if (Math.Abs(across) < 0.05) // the sine of 2.9 degrees
                {
                    throw new NotBuiltException("the round ends on a flat face that runs nearly along it, at less than about 2.9 degrees to the edge");
                }
                double at = new Vector3D(round.Origin, plane.Origin).Dot(normal) / across, a = -normal.Dot(round.X) / across, b = -normal.Dot(round.Y) / across;
                (a, b) = (Math.Abs(a) < SquareWithin ? 0 : a, Math.Abs(b) < SquareWithin ? 0 : b);
                return End(true, (p, d, dd) => (at + a * p.X + b * p.Y, a * d.X + b * d.Y, a * dd.X + b * dd.Y));
            }
            if (Math.Abs(normal.Dot(round.Run)) * (round.Section.Contact(0).X + round.Section.Radius) < Tolerance && plane.DistanceTo(round.Origin) < Tolerance)
            {
                (_, double angle) = round.Place(new EdgeCurveAdaptor(edge) is var c ? c.Value(0.5 * (c.FirstParameter() + c.LastParameter())) : default);
                angle = Math.Abs(angle - 2 * Math.PI) < 1e-9 || Math.Abs(angle) < 1e-9 ? 0 : angle;
                return End(true, (_, _, _) => (angle, 0, 0));
            }
            throw new NotBuiltException("an arc's round that ends on a face not through the arc's axis isn't built with this section yet");
        }
        if (surface.GetType() == SurfaceKind.Cylinder && !round.Turned)
        {
            Cylinder3D cylinder = surface.Cylinder();
            Vector3D axis = new(cylinder.Axis.Direction);
            Vector3D e = round.Run - axis * round.Run.Dot(axis);
            double a = e.Dot(e), radius = cylinder.Radius;
            if (a < 0.05) // the square of the sine of 12.9 degrees
            {
                throw new NotBuiltException("the round ends on a cylinder that runs nearly along it, its axis at less than about 12.9 degrees to the edge");
            }
            Vector3D Square(Vector3D v) => v - axis * v.Dot(axis);
            Vector3D o = Square(new Vector3D(cylinder.Axis.Origin, round.Origin));
            Vector3D ex = Square(round.X), ey = Square(round.Y);

            // The number under the root is twice the radius times how far inside the wall the line passes: within 1e-9 of touching it, it touches it, as rounding
            // leaves that much where the part lay far from the origin
            double noise = 2 * a * radius * (1e-9 + 1e-12 * radius);

            // Which of the two places a line along the edge meets the cylinder: the one where the circular round ends
            Point3D end = new EdgeCurveAdaptor(edge) is var mid ? mid.Value(0.5 * (mid.FirstParameter() + mid.LastParameter())) : default;
            double side = Math.Sign(Square(new Vector3D(cylinder.Axis.Origin, end)).Dot(e));
            double Places(Point2D p, int which)
            {
                Vector3D q = o + ex * p.X + ey * p.Y;
                double b = q.Dot(e);
                return (Math.Sqrt(Math.Max(b * b - a * (q.Dot(q) - radius * radius), 0)) * which * side - b) / a;
            }
            // A line along the edge touches the cylinder where the square from the axis to it is the radius; the side it lies on touches there too if it is square to that
            (double Off, bool Side)[] touches = [.. new[] { 0, 1 }.Select(i =>
            {
                Point2D at = section.Contact(i);
                Vector3D q = o + ex * at.X + ey * at.Y, square = q - e * (q.Dot(e) / a);
                Vector3D normal = round.X * (at.X - section.Centre.X) + round.Y * (at.Y - section.Centre.Y);
                return (square.Magnitude - radius, normal.Cross(square).Magnitude <= 1e-5 * normal.Magnitude * square.Magnitude);
            })];
            nearly = touches.Where(t => t.Side && Math.Abs(t.Off) <= 1e-5 && Math.Abs(t.Off) > 1e-12 * Math.Max(1, radius)).Select(static t => SideNearlyTangent(t.Off)).FirstOrDefault()
                ?? (touches.Any(static t => !t.Side && Math.Abs(t.Off) <= 1e-5) ? BorderNearlyTouches : null);
            return End(false, (p, d, dd) =>
            {
                Vector3D q = o + ex * p.X + ey * p.Y;
                double b = q.Dot(e), under = b * b - a * (q.Dot(q) - radius * radius);
                under = Math.Abs(under) < noise ? 0 : under;
                double root = Math.Sqrt(Math.Max(under, 0)) * side, s = (root - b) / a;
                Vector3D n = q + e * s, q1 = ex * d.X + ey * d.Y, q2 = ex * dd.X + ey * dd.Y;
                double s1 = -q1.Dot(n) / root;
                Vector3D n1 = q1 + e * s1;
                return (under < -1e-9 * radius * radius ? double.NaN : s, s1, -(n1.Dot(n1) + n.Dot(q2)) / root);
            }, p => Places(p, -1), (contact, moved, d, dd) =>
            {
                Point2D at = section.Contact(contact);
                Vector3D q = o + ex * at.X + ey * at.Y, by = ex * moved.X + ey * moved.Y;
                Vector3D square = q - e * (q.Dot(e) / a); // from the axis square to the line along the edge
                double under = -a * (2 * square.Dot(by) + by.Dot(by)) + by.Dot(e) * by.Dot(e), start = a * (radius * radius - square.Dot(square));
                under += Math.Abs(start) < noise ? 0 : start;
                double root = Math.Sqrt(Math.Max(under, 0)) * side;
                Vector3D q1 = ex * d.X + ey * d.Y, q2 = ex * dd.X + ey * dd.Y;
                double s = (root - by.Dot(e) - q.Dot(e)) / a;
                if (root == 0)
                {
                    return (s, -q1.Dot(e) / a, -q2.Dot(e) / a);
                }
                Vector3D n = square + by + e * ((root - by.Dot(e)) / a);
                double s1 = -q1.Dot(n) / root;
                Vector3D n1 = q1 + e * s1;
                return (s, s1, -(n1.Dot(n1) + n.Dot(q2)) / root);
            });
        }
        throw new NotBuiltException("the round ends on a face that isn't flat or a cylinder, as another round, and that isn't built with this section yet");

        RoundEnd End(bool flat, Func<Point2D, Vector2D, Vector2D, (double, double, double)> along, Func<Point2D, double>? other = null,
                     Func<int, Vector2D, Vector2D, Vector2D, (double, double, double)>? touching = null)
        {
            // It meets the circular round's end at both contacts
            var curve = new EdgeCurveAdaptor(edge);
            (Point3D At, double Tolerance)[] was = [.. new[] { curve.FirstParameter(), curve.LastParameter() }.Select(curve.Value)
                .Select(p => (p, edge.AllVertices().Where(v => v.Point.DistanceTo(p) <= 2 * Tool.Tolerance(v)).Select(static v => Tool.Tolerance(v)).DefaultIfEmpty(0).Max()))];
            for (int i = 0; i < 2; i++)
            {
                Point2D contact = section.Contact(i);
                Point3D now = round.At(contact, along(contact, default, default).Item1);
                (Point3D nearest, double tolerance) = was.MinBy(w => w.At.DistanceTo(now));
                if (!(nearest.DistanceTo(now) <= Math.Max(Math.Max(Tolerance, 1e-9 * section.Radius), Math.Min(tolerance, 1e-5 * section.Radius))))
                {
                    throw new NotBuiltException(nearly ?? string.Create(CultureInfo.InvariantCulture, $"its section meets the face it ends on {nearest.DistanceTo(now):G3} from where the circular round's does"));
                }
            }
            return new RoundEnd { Old = edge, Beside = beside, Along = along, Flat = flat, Other = other, Touching = touching, NearlyTangent = nearly };
        }
    }
}
