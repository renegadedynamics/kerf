// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// A sheet carried on along its own surface past one of its edges, and a face's holes filled along its surface (decisions 89502 and 89503).
/// </summary>
public static class SurfaceExtend
{
    // ---- extend ----

    /// <summary>
    /// <paramref name="sheet"/> with <paramref name="edge"/>, a free edge of one of its faces, moved out by <paramref name="distance"/>,
    /// measured along the face's surface square to the edge; the face goes on along that surface to it.
    /// </summary>
    /// <remarks>
    /// The strip added is the points reached from the edge along the surface's lines across it, so it is right where those are square to the edge,
    /// alike for all its points and inside the surface's range. That holds for a straight edge of a plane; an edge round a cylinder,
    /// cone, sphere, torus or surface of revolution, along its meridians; one along a cylinder, round it; and an end or a side of
    /// an extruded surface whose section is square to it. Any other is refused. The strip may meet the sheet in the edge only.
    /// </remarks>
    /// <returns>The sheet, with a history in which the edge generated the one it moved to; or a failure,
    /// <see cref="ConstructionDiagnostics.ExtendFailed"/>.</returns>
    /// <exception cref="ArgumentException">A shape is null, the edge isn't the sheet's, or the distance isn't finite and more than 1e-7.</exception>
    public static Result<ShapeWithHistory<Shape>> ExtendSheet(Shape sheet, Edge edge, double distance)
    {
        MakerOutcome.NotNull(sheet, nameof(sheet));
        MakerOutcome.NotNull(edge, nameof(edge));
        if (!double.IsFinite(distance) || !(distance > Tolerances.Linear))
        {
            throw new KernelArgumentOutOfRangeException(nameof(distance), distance, "The distance to extend a sheet by must be a number more than 1e-7.");
        }
        List<(Face Face, Edge Edge)> uses = Uses(sheet, edge);
        if (uses.Count == 0)
        {
            throw new KernelArgumentException("The edge isn't one of the sheet's.", nameof(edge));
        }
        return InexactFits.Watched(() => Extended(sheet, uses, distance));
    }

    private static Result<ShapeWithHistory<Shape>> Extended(Shape sheet, List<(Face Face, Edge Edge)> uses, double distance)
    {
        (Face face, Edge edge) = uses[0];
        if (uses.Count > 1)
        {
            return NotExtended(uses.All(u => u.Face.IsSame(face))
                ? "The edge is its face's seam, with the face on both sides of it, so there is no way out from it."
                : "The edge has a face on each side, so there is no way out from it: only a free edge of a sheet can be extended.", edge);
        }
        if (edge.IsDegenerate || !edge.TryGetCurve(out _, out _))
        {
            return NotExtended("The edge is a single point of the surface (a pole or a tip), so there is no way out from it.", edge);
        }
        Face plain = face.AsShape().Oriented(Orientation.Forward).As<Face>();
        List<Wire> holes = Holes(plain, out List<Wire> all);
        if (holes.Any(w => w.AllEdges().Any(e => e.IsSame(edge)))
            || all.Where(w => !holes.Any(h => h.IsSame(w))).SelectMany(w => Windows(Walk(w, plain), plain)).Any(w => w.Edges.Any(e => e.IsSame(edge))))
        {
            return NotExtended("The edge is a hole's: past it is the hole, not the outside of the sheet. A hole can be filled by untrimming the face.", edge, face);
        }
        (Face? made, Diagnostic? why) = Strip(face, edge, distance);
        if (made is not { } strip)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(why!.WithShapes([edge, face]));
        }
        if (SurfaceFolds.Problem(strip, ConstructionDiagnostics.ExtendFailed, "extended face", "Extend it by less.") is { } folds && !IsSimple(face))
        {
            return Result<ShapeWithHistory<Shape>>.Failure(folds.WithShapes([edge, face]));
        }

        var apart = new BooleanOptions { Simplify = false };
        Result<ShapeWithHistory<Shape>> joining = BooleanOperations.Fuse([sheet], [strip], apart);
        if (!joining.TryGetValue(out ShapeWithHistory<Shape>? joined))
        {
            return joining;
        }

        // The strip meets the sheet in the edge and nowhere else: every face comes through as one, and only the edge and its
        // ends are common to the strip and the rest
        Face[] old = [.. sheet.AllFaces()], now = [.. joined.Shape.AllFaces()];
        Face? One(Face from)
        {
            Face[] images = [.. now.Where(n => n.IsSame(from) || joined.History.Modified(from).Any(m => m.IsSame(n)))];
            return images.Length == 1 ? images[0] : null;
        }
        Face?[] kept = [.. old.Select(One)];
        Face? added = One(strip);
        int own = Array.FindIndex(old, f => f.IsSame(face));
        if (added is not { } patch || kept.Any(static k => k is null) || now.Length != old.Length + 1
            || kept.Any(k => k!.Value.IsSame(patch)))
        {
            return Crossing(edge, face, distance);
        }
        IReadOnlyList<Shape> images = joined.History.Modified(edge);
        Edge[] patchEdges = [.. patch.AllEdges()];
        Edge[] common = [.. patchEdges.Where(e => kept.Any(k => k!.Value.AllEdges().Any(o => o.IsSame(e))))];
        if (common.Length != 1 || !(images.Count == 0 ? common[0].IsSame(edge) : images.Any(i => i.IsSame(common[0]))))
        {
            return Crossing(edge, face, distance);
        }
        Vertex[] ends = [.. common[0].AllVertices()];
        if (patch.AllVertices().Any(v => !ends.Any(e => e.IsSame(v)) && kept.Any(k => k!.Value.AllVertices().Any(o => o.IsSame(v)))))
        {
            return Crossing(edge, face, distance);
        }

        // The strip and its face made one, and the sides beside the edge with the strip's where they run on from them and no other
        // face uses them. Everything else is kept as it is
        Face grown = kept[own]!.Value;
        Edge[] sides = [.. joined.Shape.AllEdges().Where(e => !e.IsSame(common[0]) && e.AllVertices().Any(v => ends.Any(x => x.IsSame(v)))
            && now.All(f => f.IsSame(grown) || f.IsSame(patch) || !f.AllEdges().Any(o => o.IsSame(e))))];
        bool Freed(Vertex end) => joined.Shape.AllEdges().All(e => e.IsSame(common[0]) || sides.Any(s => s.IsSame(e)) || !e.AllVertices().Any(v => v.IsSame(end)));
        Shape pair = Compound.Create([(Shape)grown, patch]);
        Shape[] stay = [.. pair.AllEdges().Where(e => !e.IsSame(common[0]) && !sides.Any(s => s.IsSame(e))).Select(static e => (Shape)e),
                        .. pair.AllVertices().Where(v => !ends.Any(e => e.IsSame(v)) || !Freed(v)).Select(static v => (Shape)v)];
        Edge? outer = patchEdges.Where(e => !e.IsDegenerate && !e.IsSame(common[0]) && !e.IsSeam(patch)
                                            && (ends.Length == 1 || !e.AllVertices().Any(v => ends.Any(x => x.IsSame(v)))))
                                .Select(static e => (Edge?)e).FirstOrDefault();
        Result<ShapeWithHistory<Shape>> merging = pair.Simplify(new SimplifyOptions { KeptShapes = [.. stay], ConcatBSplines = false, CheckResult = false });
        if (!merging.TryGetValue(out ShapeWithHistory<Shape>? merged))
        {
            return merging;
        }
        Face[] one = [.. merged.Shape.AllFaces()];
        if (one.Length != 1)
        {
            return NotExtended("The face and what is added past its edge couldn't be made one face.", edge, face);
        }
        // The one face in its place, and any edge or corner of it that was made anew, in the faces beside it too
        var reshape = new ReShape();
        Shape Now(Shape from) => merged.History.Modified(from) is [var to] ? to : from;
        foreach (Shape bound in (Shape[])[.. pair.AllEdges().Select(static e => (Shape)e), .. pair.AllVertices().Select(static v => (Shape)v)])
        {
            if (stay.Any(s => s.IsSame(bound)) && Now(bound) is var to && !to.IsSame(bound))
            {
                reshape.Replace(bound.Oriented(Orientation.Forward), to.Oriented(Orientation.Forward));
            }
        }
        reshape.Replace(grown, one[0].AsShape().Oriented(grown.Orientation));
        reshape.Remove(patch);
        Shape result = reshape.Apply(joined.Shape);
        ShapeHistory history = joined.History.Then(merged.History);
        if (outer is { } moved && Now(moved) is var there && result.AllEdges().Any(e => e.IsSame(there)))
        {
            history = MovedTo(history, edge, there.As<Edge>());
        }
        var built = new ShapeWithHistory<Shape>(result, history);
        // Edges that two faces share, which a face put in for another could leave apart
        static int Shared(Shape s)
        {
            var uses = new Dictionary<Shape, int>(ShapeComparer.Same);
            foreach (Face f in s.AllFaces())
            {
                foreach (Edge e in f.AllEdges())
                {
                    uses[e] = uses.GetValueOrDefault(e) + 1;
                }
            }
            return uses.Values.Count(static n => n > 1);
        }
        double expected = sheet.IntegrateAreaOrThrow() + strip.IntegrateAreaOrThrow(), area = result.IntegrateAreaOrThrow();
        if (Validity.Problem(result, "The extended sheet") is { } invalid)
        {
            return Result<ShapeWithHistory<Shape>>.Invalid(built, invalid, joining.Diagnostics);
        }
        if (result.AllFaces().Length != old.Length || Shared(result) != Shared(sheet) || Math.Abs(area - expected) > 1e-6 * expected + 10 * Tolerances.Linear * edge.ToCurve().Length)
        {
            return Result<ShapeWithHistory<Shape>>.Invalid(built, Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"The extended sheet is wrong: it has {result.AllFaces().Length} faces measuring {area:G9}, where the sheet and what was added are {old.Length} measuring {expected:G9}, or its faces came apart.")),
                joining.Diagnostics);
        }
        return Result<ShapeWithHistory<Shape>>.Success(built, joining.Diagnostics);
    }

    // The history, with the edge gone and the one it was moved to made from it
    private static ShapeHistory MovedTo(ShapeHistory history, Edge edge, Edge moved)
    {
        var entries = history.Entries.Where(e => !e.Initial.IsSame(edge)).ToList();
        entries.Add(new ShapeHistoryEntry(edge, ShapeHistoryKind.Removed, []));
        entries.Add(new ShapeHistoryEntry(edge, ShapeHistoryKind.Generated, [moved]));
        // Removals first: one said after a relation takes it back
        return ShapeHistory.Create([.. entries.Where(static e => e.Kind == ShapeHistoryKind.Removed), .. entries.Where(static e => e.Kind != ShapeHistoryKind.Removed)]);
    }

    private static Result<ShapeWithHistory<Shape>> Crossing(Edge edge, Face face, double distance) => Result<ShapeWithHistory<Shape>>.Failure(
        Diagnostic.Error(ConstructionDiagnostics.ExtendFailed, string.Create(CultureInfo.InvariantCulture,
            $"The sheet can't be extended by {distance:G6} at this edge: what is added would meet the sheet away from the edge, crossing it or running along another of its edges."))
            .WithShapes([edge, face]));

    private static Result<ShapeWithHistory<Shape>> NotExtended(string message, params ReadOnlySpan<Shape> shapes) =>
        Result<ShapeWithHistory<Shape>>.Failure(Diagnostic.Error(ConstructionDiagnostics.ExtendFailed, message).WithShapes([.. shapes]));

    // The strip past an edge, on the face's surface and facing as it does; or why there is none
    private static (Face? Strip, Diagnostic? Why) Strip(Face face, Edge used, double distance)
    {
        // The face forward, and the edge as it runs there: the face is on its left in the surface's parameters
        Face forward = face.AsShape().Oriented(Orientation.Forward).As<Face>();
        Edge edge = Uses(forward, used)[0].Edge;
        if (!forward.TryGetSurface(out Surface? surface) || !edge.CurveOnFace(forward).TryGetValue(out var on) || on is not { } onFace)
        {
            return No("The face has no surface to carry on along.");
        }
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        const int samples = 32;
        var uv = new Point2D[samples + 1];
        for (int k = 0; k <= samples; k++)
        {
            double part = edge.Orientation == Orientation.Reversed ? 1 - (double)k / samples : (double)k / samples;
            uv[k] = onFace.Curve.Evaluate(onFace.Range.Minimum + (onFace.Range.Maximum - onFace.Range.Minimum) * part);
        }
        double near = Math.Max(edge.Tolerance, Tolerances.Linear);
        Point3D On(double u, double v) => surface.Evaluate(u, v);

        if (surface is PlaneSurface plane)
        {
            Point3D from = On(uv[0].X, uv[0].Y), to = On(uv[samples].X, uv[samples].Y);
            Vector3D run = to - from;
            if (!(run.Magnitude > near) || uv.Any(p => (On(p.X, p.Y) - from).Cross(run).Magnitude > near * run.Magnitude))
            {
                return No("The edge isn't straight, and a plane is extended past a straight edge only: nothing says how its sides would go on.");
            }
            // Its normal by its parameters, as a plane's axes may be left-handed
            SurfaceDerivatives at = surface.Derivatives(uv[0].X, uv[0].Y, 1);
            Vector3D step = run.Cross(at.DerivativeU.Cross(at.DerivativeV)).Normalized() * distance;
            Result<Face> flat = Wire.Polygon([from + step, to + step, to, from], closed: true)
                .TryGetValue(out Wire outline) ? Face.FromSurface(plane, boundary: outline) : throw new InvalidOperationException("A rectangle's outline couldn't be made.");
            return Turned(flat);
        }

        // Along a line of the surface's parameters, all one way
        bool alongU = uv.All(p => On(p.X, uv[0].Y).DistanceTo(On(p.X, p.Y)) <= near), alongV = !alongU && uv.All(p => On(uv[0].X, p.Y).DistanceTo(On(p.X, p.Y)) <= near);
        double first = alongU ? uv[0].X : uv[0].Y, last = alongU ? uv[samples].X : uv[samples].Y;
        if (!(alongU || alongV) || Enumerable.Range(0, samples).Any(k => ((alongU ? uv[k + 1].X - uv[k].X : uv[k + 1].Y - uv[k].Y) > 0) != last > first))
        {
            return No($"The edge runs at a slant over its {Word(surface)}, which can be extended only past an edge square to its lines.");
        }
        // The parameter across the edge, and which way is out: away from the left
        double start = alongU ? uv[0].Y : uv[0].X;
        int way = alongU ? (last > first ? -1 : 1) : (last > first ? 1 : -1);

        (double end, double most)? reached = alongU ? surface switch
        {
            CylindricalSurface => (start + way * distance, double.PositiveInfinity),
            ConicalSurface cone => (start + way * distance, ToTip(cone, start, way)),
            SphericalSurface sphere => (start + way * distance / sphere.Radius, (Math.PI / 2 - way * start) * sphere.Radius),
            ToroidalSurface torus => (start + way * distance / torus.MinorRadius, RoundIn(forward, false) * torus.MinorRadius),
            ExtrusionSurface => (start + way * distance, double.PositiveInfinity),
            RevolutionSurface turned => Along(turned.BasisCurve, turned.IsVPeriodic ? RoundIn(forward, false) : null, start, way, distance),
            _ => null,
        } : surface switch
        {
            CylindricalSurface cylinder => (start + way * distance / cylinder.Radius, RoundIn(forward, true) * cylinder.Radius),
            ExtrusionSurface drawn => Along(drawn.BasisCurve, drawn.IsUPeriodic ? RoundIn(forward, true) : null, start, way, distance),
            _ => null,
        };
        if (reached is not { } go)
        {
            return No(surface is ConicalSurface or SphericalSurface or ToroidalSurface or RevolutionSurface
                ? $"The edge runs along its {Word(surface)}, where a turn about the axis moves its points by different distances: only an edge round the axis can be extended."
                : $"The face's surface is a {Word(surface)}, which has no lines of one length across its edge: planes, cylinders, cones, spheres, tori, extruded and revolved surfaces can be extended.");
        }
        if (!(distance < go.most - 10 * Tolerances.Linear))
        {
            string limit = go.most > 20 * Tolerances.Linear ? string.Create(CultureInfo.InvariantCulture, $"it goes on for {go.most:G6} from this edge") : "it ends at this edge";
            string what = surface switch
            {
                ConicalSurface => "the cone's tip",
                SphericalSurface => "the sphere's pole",
                CylindricalSurface or ToroidalSurface => "the face again, all the way round",
                _ => "the end of the surface's own curve",
            };
            return (null, Diagnostic.Error(ConstructionDiagnostics.ExtendFailed, string.Create(CultureInfo.InvariantCulture,
                $"The face can't be extended by {distance:G6} at this edge: that reaches {what}; {limit}.")).WithValue("limit", Math.Max(0, go.most)));
        }
        double low = Math.Min(first, last), high = Math.Max(first, last), near0 = Math.Min(start, go.end), far = Math.Max(start, go.end);
        // The lines across are square to those along, everywhere on the strip, and don't run into the axis
        for (int i = 0; i <= 8; i++)
        {
            for (int j = 0; j <= 8; j++)
            {
                double a = low + (high - low) * i / 8, b = near0 + (far - near0) * j / 8;
                SurfaceDerivatives d = alongU ? surface.Derivatives(a, b, 1) : surface.Derivatives(b, a, 1);
                double du = d.DerivativeU.Magnitude, dv = d.DerivativeV.Magnitude;
                if (!(du > 1e-9 && dv > 1e-9))
                {
                    return No("The face can't be extended so far at this edge: its surface comes to a point there.");
                }
                if (Math.Abs(d.DerivativeU.Dot(d.DerivativeV)) > 1e-7 * du * dv)
                {
                    return No($"The {Word(surface)}'s lines aren't square to the edge, so moving the edge along them isn't moving it by the distance.");
                }
            }
        }
        var (along, across) = (new Interval(low, high), new Interval(near0, far));
        return Turned(Face.FromSurface(surface, alongU ? (along, across) : (across, along)));

        (Face?, Diagnostic?) Turned(Result<Face> made) => made.TryGetValue(out Face strip)
            ? (strip.AsShape().Oriented(face.Orientation).As<Face>(), null)
            : (null, Diagnostic.Error(ConstructionDiagnostics.ExtendFailed, "What is to be added past the edge couldn't be built: " + made.Error!.Message));

        static (Face?, Diagnostic?) No(string message) => (null, Diagnostic.Error(ConstructionDiagnostics.ExtendFailed, message));
    }

    // How much of the turn about a face's surface, in one of its parameters, the face leaves free
    private static double RoundIn(Face face, bool inU) =>
        face.UVBounds().TryGetValue(out var bounds) ? 2 * Math.PI - (inU ? bounds.U.Maximum - bounds.U.Minimum : bounds.V.Maximum - bounds.V.Minimum) : 0;

    private static double ToTip(ConicalSurface cone, double from, int way)
    {
        double tip = -cone.ReferenceRadius / Math.Sin(cone.SemiAngle.Radians);
        return (tip - from) * way > 0 ? Math.Abs(tip - from) : double.PositiveInfinity;
    }

    // The parameter a length further along a curve, and the most there is: to its end, or the free part of its period
    private static (double End, double Most) Along(Curve3D curve, double? free, double from, int way, double length)
    {
        var adaptor = new CurveAdaptor(curve);
        double most;
        if (free is { } turn)
        {
            most = turn > 0 ? Math.Abs(CurveMeasures.Length(adaptor, from, from + way * turn)) : 0;
        }
        else
        {
            double bound = way > 0 ? curve.LastParameter : curve.FirstParameter;
            most = Precision.IsInfinite(bound) ? double.PositiveInfinity : Math.Abs(CurveMeasures.Length(adaptor, from, bound));
        }
        return length < most ? (CurveMeasures.ParameterAtLength(adaptor, way * length, from), most) : (from, most);
    }

    private static string Word(Surface surface) => surface switch
    {
        PlaneSurface => "plane",
        CylindricalSurface => "cylinder",
        ConicalSurface => "cone",
        SphericalSurface => "sphere",
        ToroidalSurface => "torus",
        ExtrusionSurface => "extruded surface",
        RevolutionSurface => "revolved surface",
        _ => "free-form surface",
    };

    // Whether a face's surface can't cross itself or fold wherever a face lies on it
    private static bool IsSimple(Face face)
    {
        face.TryGetSurface(out Surface? surface);
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        return surface is PlaneSurface or CylindricalSurface or ConicalSurface or SphericalSurface;
    }

    // ---- untrim ----

    /// <summary>
    /// <paramref name="shape"/> with holes of <paramref name="face"/>, one of its faces, filled along the face's surface: all of them, or, with
    /// <paramref name="holes"/>, those with one of these edges. The face's outline and everything else stay as they are.
    /// </summary>
    /// <remarks>
    /// A loop is a hole where it closes in the surface's parameters and runs clockwise there with the face outside it, a seam
    /// across it or not. One that goes round the surface, or round a pole or a tip, is an outline.
    /// </remarks>
    /// <returns>The shape and its history, or a failure, <see cref="ConstructionDiagnostics.UntrimFailed"/>.</returns>
    /// <exception cref="ArgumentException">A shape is null, the face isn't the shape's, or <paramref name="holes"/> is empty.</exception>
    public static Result<ShapeWithHistory<Shape>> UntrimFace(Shape shape, Face face, IEnumerable<Edge>? holes = null)
    {
        MakerOutcome.NotNull(shape, nameof(shape));
        MakerOutcome.NotNull(face, nameof(face));
        Edge[]? named = holes is null ? null : [.. holes];
        if (named is { Length: 0 })
        {
            throw new KernelArgumentException("There are no edges: leave holes out to fill every hole.", nameof(holes));
        }
        foreach (Edge edge in named ?? [])
        {
            MakerOutcome.NotNull(edge, nameof(holes));
        }
        Face own = shape.AllFaces().FirstOrDefault(f => f.IsSame(face));
        if (own.IsDefault)
        {
            throw new KernelArgumentException("The face isn't one of the shape's.", nameof(face));
        }
        return InexactFits.Watched(() => Untrimmed(shape, own, named));
    }

    private static Result<ShapeWithHistory<Shape>> Untrimmed(Shape shape, Face face, Edge[]? named)
    {
        Face forward = face.AsShape().Oriented(Orientation.Forward).As<Face>();
        List<Wire> filled = Holes(forward, out List<Wire> loops);
        // Each outline as its edges run, and the holes in it that the seam crosses
        List<Wire> outlines = [.. loops.Where(l => !filled.Any(f => f.IsSame(l)))];
        List<Edge>[] walks = [.. outlines.Select(w => Walk(w, forward))];
        List<Window> windows = [.. walks.SelectMany(w => Windows(w, forward))];
        if (filled.Count + windows.Count == 0)
        {
            return NotUntrimmed(loops.Count > 1
                ? "The face has no holes to fill: each of its loops goes round its surface, so each is part of its outline."
                : "The face has no holes to fill.", face);
        }
        if (named is not null)
        {
            Edge[] strangers = [.. named.Where(e => !filled.Any(w => w.AllEdges().Any(o => o.IsSame(e))) && !windows.Any(w => w.Edges.Any(o => o.IsSame(e))))];
            if (strangers.Length > 0)
            {
                return NotUntrimmed($"{(strangers.Length == 1 ? "An edge given isn't" : $"{strangers.Length} of the edges given aren't")} on a hole of the face.",
                                    [.. strangers.Select(static e => (Shape)e), face]);
            }
            filled.RemoveAll(w => !w.AllEdges().Any(o => named.Any(e => e.IsSame(o))));
        }

        // The seam made whole across the holes it crosses, and what fills each of those, half on each side of it
        var halves = new List<Face>();
        var seams = new List<(Edge From, Edge To)>();
        var goneEdges = filled.SelectMany(static w => w.AllEdges()).ToList();
        var goneVertices = filled.SelectMany(static w => w.AllVertices()).ToList();
        for (int i = 0; i < walks.Length; i++)
        {
            while (Windows(walks[i], forward).FirstOrDefault(w => named is null || w.Edges.Any(o => named.Any(e => e.IsSame(o)))) is { } window)
            {
                if (Closed(window, walks[i], forward) is not { } closed)
                {
                    return NotUntrimmed("A hole of the face can't be filled: its surface's seam crosses it, and the seam's edges either side of it aren't pieces of one.", face);
                }
                walks[i] = closed.Walk;
                halves.AddRange(closed.Halves);
                seams.Add((window.Before, closed.Seam));
                seams.Add((window.After, closed.Seam));
                goneEdges.AddRange(window.Edges);
                goneVertices.AddRange(window.Edges.SelectMany(static e => e.AllVertices()));
            }
        }

        Face[] others = [.. shape.AllFaces().Where(f => !f.IsSame(face))];
        Edge[] left = [.. shape.AllEdges().Where(e => !goneEdges.Any(g => g.IsSame(e)) && !seams.Any(s => s.From.IsSame(e)))];
        Face? user = others.Where(o => o.AllEdges().Any(e => goneEdges.Any(g => g.IsSame(e)))).Select(static f => (Face?)f).FirstOrDefault();
        if (user is { } beside || (user = others.Where(o => o.AllVertices().Any(v => goneVertices.Any(g => g.IsSame(v)))).Select(static f => (Face?)f).FirstOrDefault()) is not null)
        {
            return NotUntrimmed("A hole of the face can't be filled in place: another face uses its edge, and would be left hanging. "
                                + "Untrim a copy of the face on its own, given without the shape it is part of.", face, user!.Value);
        }
        if (left.Any(e => e.AllVertices().Any(v => goneVertices.Any(g => g.IsSame(v)))))
        {
            return NotUntrimmed("A hole of the face can't be filled: another edge starts from its corner.", face);
        }

        // The face with those loops left out
        var builder = new BrepBuilder();
        Face whole = ShapeCasts.Face(forward.EmptyCopied());
        foreach (Wire loop in loops.Where(l => !filled.Any(f => f.IsSame(l))))
        {
            int i = outlines.FindIndex(o => o.IsSame(loop));
            builder.Add(whole, Windows(Walk(loop, forward), forward).Count > 0 && seams.Count > 0 ? Joined(builder, walks[i]) : loop);
        }
        whole.TShape()?.FreezeGraph();
        var patches = new List<Face>(halves);
        foreach (Wire loop in filled)
        {
            Face patch = ShapeCasts.Face(forward.EmptyCopied());
            builder.Add(patch, loop.Reversed());
            patch.TShape()?.FreezeGraph();
            patches.Add(patch);
        }
        double added = 0;
        foreach (Face patch in patches)
        {
            added += patch.IntegrateAreaOrThrow();
            if (others.FirstOrDefault(o => Meets(patch, o)) is { IsDefault: false } met)
            {
                return NotUntrimmed("A hole of the face can't be filled in place: another face of the sheet passes through it, lies in it or touches it.", face, met);
            }
        }
        if (!IsSimple(face) && SurfaceFolds.Problem(whole, ConstructionDiagnostics.UntrimFailed, "untrimmed face", "The face was cut round where its surface does that.") is { } folds)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(folds.WithShapes([face]));
        }

        Shape result;
        if (shape.IsSame(face))
        {
            result = whole.AsShape().Oriented(shape.Orientation);
        }
        else
        {
            var reshape = new ReShape();
            reshape.Replace(forward, whole);
            result = reshape.Apply(shape);
        }
        // A seam joined across one hole may be joined again across the next
        Edge Last(Edge edge)
        {
            while (seams.Where(s => s.From.IsSame(edge)).Select(static s => (Edge?)s.To).FirstOrDefault() is { } next)
            {
                edge = next;
            }
            return edge;
        }
        Edge[] own = [.. face.AllEdges()];
        ShapeHistoryEntry[] entries =
        [
            .. goneEdges.Select(static e => new ShapeHistoryEntry(e, ShapeHistoryKind.Removed, [])),
            .. goneVertices.Distinct().Select(static v => new ShapeHistoryEntry(v, ShapeHistoryKind.Removed, [])),
            .. seams.Where(s => own.Any(e => e.IsSame(s.From))).Select(s => new ShapeHistoryEntry(s.From, ShapeHistoryKind.Modified, [Last(s.From)])),
            new ShapeHistoryEntry(face, ShapeHistoryKind.Modified, [whole]),
        ];
        var built = new ShapeWithHistory<Shape>(result, ShapeHistory.Create(entries));
        if (Validity.Problem(result, "The untrimmed face") is { } invalid)
        {
            return Result<ShapeWithHistory<Shape>>.Invalid(built, invalid);
        }
        double area = whole.IntegrateAreaOrThrow(), expected = face.IntegrateAreaOrThrow() + added;
        return Math.Abs(area - expected) <= 1e-6 * expected + 1e-12
            ? Result<ShapeWithHistory<Shape>>.Success(built)
            : Result<ShapeWithHistory<Shape>>.Invalid(built, Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"The untrimmed face is wrong: it measures {area:G9}, where the face and its holes measure {expected:G9}.")));
    }

    private static Result<ShapeWithHistory<Shape>> NotUntrimmed(string message, params ReadOnlySpan<Shape> shapes) =>
        Result<ShapeWithHistory<Shape>>.Failure(Diagnostic.Error(ConstructionDiagnostics.UntrimFailed, message).WithShapes([.. shapes]));

    // The loops of a forward face that are holes, and all its loops; none are where no loop would be left as the outline
    private static List<Wire> Holes(Face forward, out List<Wire> loops)
    {
        loops = [];
        for (var wires = new Explorer(forward, ShapeKind.Wire); wires.More(); wires.Next())
        {
            loops.Add(ShapeCasts.Wire(wires.Current()));
        }
        List<Wire> holes = [.. loops.Where(w => IsHole(Walk(w, forward), forward))];
        return holes.Count < loops.Count ? holes : [];
    }

    // A loop's edges in the order they join
    private static List<Edge> Walk(Wire loop, Face face)
    {
        var edges = new List<Edge>();
        for (var walk = new Kerf.Engine.Topology.Tools.WireExplorer(loop, face); walk.More(); walk.Next())
        {
            edges.Add(walk.Current());
        }
        return edges;
    }

    // A hole that the surface's seam crosses, so that it is part of the outline: its edges on the one side of the seam and on the
    // other, and the seam's edges before and after it as the first side runs
    private sealed record Window(List<Edge> Side, List<Edge> Other, Edge Before, Edge After)
    {
        internal IEnumerable<Edge> Edges => Side.Concat(Other);
    }

    private static List<Window> Windows(List<Edge> walk, Face face)
    {
        bool Bounds(Edge e) => e.IsDegenerate || e.IsSeam(face);
        int from = walk.FindIndex(Bounds);
        var runs = new List<(Edge Before, List<Edge> Edges, Edge After)>();
        for (int k = 0; from >= 0 && k < walk.Count; k++)
        {
            Edge edge = walk[(from + k) % walk.Count];
            if (Bounds(edge))
            {
                continue;
            }
            var run = (Before: walk[(from + k - 1) % walk.Count], Edges: new List<Edge>());
            while (!Bounds(edge = walk[(from + k) % walk.Count]))
            {
                run.Edges.Add(edge);
                k++;
            }
            runs.Add((run.Before, run.Edges, edge));
        }
        static Vertex Start(List<Edge> run) => Exploration.FirstVertex(run[0], true);
        static Vertex End(List<Edge> run) => Exploration.LastVertex(run[^1], true);
        var windows = new List<Window>();
        for (int i = 0; i < runs.Count; i++)
        {
            for (int j = i + 1; j < runs.Count; j++)
            {
                var (a, b) = (runs[i], runs[j]);
                if (!a.Before.IsDegenerate && !a.After.IsDegenerate && !a.Before.IsSame(a.After) && a.Before.IsSame(b.After) && a.After.IsSame(b.Before)
                    && End(a.Edges).IsSame(Start(b.Edges)) && End(b.Edges).IsSame(Start(a.Edges)) && IsHole([.. a.Edges, .. b.Edges], face))
                {
                    windows.Add(new Window(a.Edges, b.Edges, a.Before, a.After));
                }
            }
        }
        return windows;
    }

    // An outline with a hole the seam crosses closed: the seam's edges either side of it made one, and the hole's halves; or null where
    // they aren't pieces of one curve
    private static (List<Edge> Walk, Edge Seam, Face[] Halves)? Closed(Window window, List<Edge> walk, Face face)
    {
        var (before, after) = (window.Before.AsShape().Oriented(Orientation.Forward).As<Edge>(), window.After.AsShape().Oriented(Orientation.Forward).As<Edge>());
        bool turned = window.Before.Orientation == Orientation.Reversed;
        var (low, high) = turned ? (after, before) : (before, after);
        if (window.Before.Orientation != window.After.Orientation || !low.TryGetCurve(out Curve3D? curve, out Interval one) || !high.TryGetCurve(out Curve3D? other, out Interval two)
            || !(one.Maximum < two.Minimum)
            || new[] { 0, 0.5, 1 }.Any(t => curve.Evaluate(two.Minimum + (two.Maximum - two.Minimum) * t).DistanceTo(other.Evaluate(two.Minimum + (two.Maximum - two.Minimum) * t))
                                            > Math.Max(low.Tolerance, high.Tolerance)))
        {
            return null;
        }
        var builder = new BrepBuilder();
        Edge Piece(Vertex first, Vertex last, double start, double end)
        {
            Edge piece = ShapeCasts.Edge(low.EmptyCopied());
            builder.Add(piece, first.Oriented(Orientation.Forward));
            builder.Add(piece, last.Oriented(Orientation.Reversed));
            builder.Range(piece, start, end);
            return piece;
        }
        Edge whole = Piece(Exploration.FirstVertex(low), Exploration.LastVertex(high), one.Minimum, two.Maximum);
        Edge gap = Piece(Exploration.LastVertex(low), Exploration.FirstVertex(high), one.Maximum, two.Minimum);
        Edge As(Edge edge, bool reversed) => edge.AsShape().Oriented(reversed ? Orientation.Reversed : Orientation.Forward).As<Edge>();
        var joined = new List<Edge>();
        foreach (Edge edge in walk)
        {
            if (edge.IsSame(low))
            {
                joined.Add(As(whole, edge.Orientation == Orientation.Reversed));
            }
            else if (!edge.IsSame(high) && !window.Edges.Any(e => e.IsSame(edge)))
            {
                joined.Add(edge);
            }
        }
        Face Half(List<Edge> run, bool reversed)
        {
            Face half = ShapeCasts.Face(face.EmptyCopied());
            builder.Add(half, Joined(builder, [.. Enumerable.Reverse(run).Select(static e => e.Reversed()), As(gap, reversed)]));
            half.TShape()?.FreezeGraph();
            return half;
        }
        return (joined, whole, [Half(window.Side, turned), Half(window.Other, !turned)]);
    }

    private static Wire Joined(BrepBuilder builder, List<Edge> edges)
    {
        var wire = new Wire();
        builder.MakeWire(ref wire);
        foreach (Edge edge in edges)
        {
            builder.Add(wire, edge);
        }
        wire.Closed(true);
        return wire;
    }

    // Whether edges of a forward face, in the order they join, bound a hole: closed in the surface's parameters, and clockwise there
    private static bool IsHole(List<Edge> loop, Face face)
    {
        face.TryGetSurface(out Surface? surface);
        double periodU = surface!.IsUPeriodic ? surface.UPeriod : 0, periodV = surface.IsVPeriodic ? surface.VPeriod : 0;
        double area = 0;
        Point2D? begun = null;
        Point2D before = default;
        // A loop with a pole, a seam or a stray edge is an outline
        foreach (Edge edge in loop)
        {
            if (edge.IsDegenerate || edge.IsSeam(face) || edge.Orientation is not (Orientation.Forward or Orientation.Reversed)
                || !edge.CurveOnFace(face).TryGetValue(out var on) || on is not { } c)
            {
                return false;
            }
            Vector2D shift = default;
            const int steps = 64;
            for (int k = 0; k <= steps; k++)
            {
                double part = edge.Orientation == Orientation.Reversed ? 1 - (double)k / steps : (double)k / steps;
                Point2D p = c.Curve.Evaluate(c.Range.Minimum + (c.Range.Maximum - c.Range.Minimum) * part);
                if (k == 0 && begun is not null)
                {
                    // The same place a period on is the same place
                    shift = new Vector2D(Nearest(before.X - p.X, periodU), Nearest(before.Y - p.Y, periodV));
                }
                p += shift;
                if (begun is { } origin)
                {
                    area += ((before.X - origin.X) * (p.Y - origin.Y) - (p.X - origin.X) * (before.Y - origin.Y)) / 2;
                }
                else
                {
                    begun = p;
                }
                before = p;
            }
        }
        return begun is { } first && Math.Abs(Nearest(before.X - first.X, periodU)) < 1e-9 && Math.Abs(Nearest(before.Y - first.Y, periodV)) < 1e-9 && area < 0;

        static double Nearest(double gap, double period) => period > 0 ? Math.Round(gap / period) * period : 0;
    }

    // Whether two faces with no edge or corner in common meet anywhere; an answer that can't be had counts as yes
    private static bool Meets(Face a, Face b)
    {
        BoundingBox one = a.BoundsOrThrow(optimal: false), other = b.BoundsOrThrow(optimal: false);
        if (!one.Enlarged(10 * Tolerances.Linear).Intersects(other))
        {
            return false;
        }
        if (!a.Distance(b).TryGetValue(out DistanceResult? apart) || apart.Value <= 2 * Tolerances.Linear)
        {
            return true;
        }
        Result<ShapeWithHistory<Shape>> section = BooleanOperations.Section([a], [b]);
        return section.TryGetValue(out ShapeWithHistory<Shape>? met) ? met.Shape.AllVertices().Length > 0 : section.Error!.Code != BooleanDiagnostics.EmptyResult;
    }

    // Each use of an edge by a shape's faces: the face, and the edge as it runs there
    private static List<(Face Face, Edge Edge)> Uses(Shape shape, Edge edge)
    {
        var uses = new List<(Face, Edge)>();
        for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            for (var edges = new Explorer(faces.Current(), ShapeKind.Edge); edges.More(); edges.Next())
            {
                if (edges.Current().IsSame(edge))
                {
                    uses.Add((ShapeCasts.Face(faces.Current()), ShapeCasts.Edge(edges.Current())));
                }
            }
        }
        return uses;
    }
}
