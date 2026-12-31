// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// A sheet carried on along its own surface past one of its edges, and a face's holes filled along its surface (decisions 189502 and 189503).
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
        Face forward = FaceLoops.Forward(face);
        List<Wire> holes = FaceLoops.Holes(forward, out List<Wire> loops);
        Wire loop = loops.First(w => w.AllEdges().Any(e => e.IsSame(edge)));
        List<Edge> walk = FaceLoops.Walk(loop, forward);
        if (holes.Any(h => h.IsSame(loop)) || FaceLoops.Windows(walk, forward).Any(w => w.Edges.Any(e => e.IsSame(edge))) || FaceLoops.Tangled(walk, forward).Any(e => e.IsSame(edge)))
        {
            return NotExtended("The edge is a hole's: past it is the hole, not the outside of the sheet. A hole can be filled by untrimming the face.", edge, face);
        }
        int at = walk.FindIndex(e => e.IsSame(edge));
        if (at < 0)
        {
            return NotExtended("The edge is no part of its face's outline.", edge, face);
        }
        (Reach? found, Diagnostic? why) = Reached(forward, walk[at], distance);
        if (found is not { } reach)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(why!.WithShapes([edge, face]));
        }
        // Neighboring numbers of that size are further apart than points may be
        if (Math.BitIncrement(distance) - distance > Tolerances.Linear)
        {
            return NotExtended(string.Create(CultureInfo.InvariantCulture, $"The face can't be extended by {distance:G6}: so far out, places can't be told apart to within {Tolerances.Linear:G1}. Extend it by less than 5E+08."), edge, face);
        }

        // The edge moved out, and the sides from its ends to the moved one's: one edge, a seam, where the edge goes all the way round
        var builder = new BrepBuilder();
        double tolerance = Math.Max(edge.Tolerance, Tolerances.Linear);
        forward.TryGetSurface(out Surface? surface);
        Vertex first = Exploration.FirstVertex(walk[at], true), last = Exploration.LastVertex(walk[at], true);
        bool round = first.IsSame(last);
        Vertex New(Point2D p)
        {
            var vertex = new Vertex();
            builder.MakeVertex(ref vertex, surface!.Evaluate(p.X, p.Y), tolerance);
            return vertex;
        }
        Vertex movedFirst = New(reach.First + reach.Way), movedLast = round ? movedFirst : New(reach.Last + reach.Way);
        Edge moved = FaceLoops.EdgeBetween(builder, forward, reach.First + reach.Way, reach.Last + reach.Way, movedFirst, movedLast, tolerance) ?? throw Astray();
        var replaced = new List<(Edge From, Edge To)>();
        var goneVertices = new List<Vertex>();
        var outline = new List<Edge>(walk);

        // A side goes on from the edge beside it, as one edge, where that runs along the same line and nothing else starts between them
        Edge before = walk[(at + walk.Count - 1) % walk.Count], after = walk[(at + 1) % walk.Count];
        (Point2D From, Vertex Corner)? GoesOn(Edge beside, bool isBefore)
        {
            Vertex corner = isBefore ? first : last;
            Point2D from = isBefore ? reach.First : reach.Last;
            // The edge beside as it runs to the corner
            Edge towards = isBefore ? beside : beside.Reversed();
            if (beside.IsSame(edge) || beside.IsDegenerate || FaceLoops.Sampled(towards, forward, 16) is not { } points
                || points[^1].DistanceTo(from) > 1e-6 * (1 + Math.Abs(from.X) + Math.Abs(from.Y))
                || !points.All(p => FaceLoops.OnLine(p, from, reach.Way)) || !((points[^1] - points[0]).Dot(reach.Way) > 0)
                || Exploration.FirstVertex(towards, true).IsSame(corner)
                || Uses(sheet, beside).Any(u => !u.Face.IsSame(face))
                || (walk.Count(e => e.IsSame(beside)) > 1) != round
                || sheet.AllEdges().Any(e => !e.IsSame(edge) && !e.IsSame(beside) && e.AllVertices().Any(v => v.IsSame(corner)))
                || points.Any(p => DistanceTo(beside, surface!.Evaluate(p.X, p.Y)) > Math.Max(beside.Tolerance, Tolerances.Linear)))
            {
                return null;
            }
            return (points[0], Exploration.FirstVertex(towards, true));
        }
        if (round)
        {
            // Up one side of the seam and down the other
            Vector2D across = reach.Last - reach.First;
            bool goes = walk.Count > 1 && before.IsSame(after) && GoesOn(before, true) is not null;
            var from = goes ? GoesOn(before, true)!.Value : (From: reach.First, Corner: first);
            Edge side = FaceLoops.EdgeBetween(builder, forward, from.From, reach.First + reach.Way, from.Corner, movedFirst, tolerance, across) ?? throw Astray();
            if (walk.Count == 1)
            {
                // A loop of its own, with no seam: so is the moved one
                outline = [moved];
                goneVertices.Add(first);
            }
            else
            {
                outline[at] = moved;
                if (goes)
                {
                    outline[(at + walk.Count - 1) % walk.Count] = side;
                    outline[(at + 1) % walk.Count] = side.Reversed();
                    replaced.Add((before, side));
                    goneVertices.Add(first);
                }
                else
                {
                    outline.Insert(at + 1, side.Reversed());
                    outline.Insert(at, side);
                }
            }
        }
        else
        {
            var one = GoesOn(before, true);
            var two = GoesOn(after, false);
            Edge up = FaceLoops.EdgeBetween(builder, forward, one?.From ?? reach.First, reach.First + reach.Way, one?.Corner ?? first, movedFirst, tolerance) ?? throw Astray();
            Edge down = FaceLoops.EdgeBetween(builder, forward, reach.Last + reach.Way, two?.From ?? reach.Last, movedLast, two?.Corner ?? last, tolerance) ?? throw Astray();
            outline[at] = moved;
            if (one is not null)
            {
                outline[(at + walk.Count - 1) % walk.Count] = up;
                replaced.Add((before, up));
                goneVertices.Add(first);
            }
            if (two is not null)
            {
                outline[(at + 1) % walk.Count] = down;
                replaced.Add((after, down));
                goneVertices.Add(last);
            }
            else
            {
                outline.Insert(at + 1, down);
            }
            if (one is null)
            {
                outline.Insert(at, up);
            }
        }

        // The strip meets the sheet in the edge and nowhere else. The face itself is asked in its own parameters, and from a little way out. Another
        // face that has a corner of the edge meets the strip there: it is asked of all the strip but a small box at that corner
        double loose = Math.Max(tolerance, Math.Max(first.Tolerance, last.Tolerance));
        double little = Math.Min(distance / 2, Math.Max(Math.Max(1e-5, 4 * loose), 1e-3 * distance)), near = Math.Min(MeetingGap, little / 100);
        double box = Math.Min(distance / 2, Math.Max(1e-5, 4 * loose));
        Face strip = Patch(forward, reach, 0), beyond = Patch(forward, reach, little / distance);
        if (OutlineIn(forward, reach, edge))
        {
            return Crossing(edge, face, distance);
        }
        foreach (Face other in sheet.AllFaces())
        {
            bool atFirst = other.AllVertices().Any(v => v.IsSame(first)), atLast = other.AllVertices().Any(v => v.IsSame(last)), own = other.IsSame(face);
            // Within a few tolerances of the edge there is no telling what meets what
            if ((atFirst || atLast) && distance < 10 * loose)
            {
                if (own || distance < 1e-5)
                {
                    continue;
                }
                return Result<ShapeWithHistory<Shape>>.Failure(Diagnostic.Error(ConstructionDiagnostics.ExtendFailed, string.Create(CultureInfo.InvariantCulture,
                    $"The face can't be extended by {distance:G6} at this edge: its corners are known only to within {loose:G3}, and whether the sheet's other face there is met can't be told. Extend it by {10 * loose:G3} or more.")).WithShapes([edge, face, other]));
            }
            // The face itself lies in the strip's surface, so there it is only how near it comes
            if (own ? Nears(Patch(forward, reach, box / distance), other, box / 1000) || (!IsSimple(face) && Meets(beyond, other, near))
                : atFirst || atLast ? Meets(beyond, other, near) : Meets(strip, other, MeetingGap))
            {
                return Crossing(edge, face, distance);
            }
            if (!own && (atFirst || atLast) && (Nears(Patch(forward, reach, box / distance), other, box / 1000)
                || Nears(Patch(forward, reach, 0, atFirst ? Little(forward, reach.First, reach.Last, box) : 0, atLast ? 1 - Little(forward, reach.Last, reach.First, box) : 1), other, box / 1000)))
            {
                return Crossing(edge, face, distance);
            }
        }

        Face grown = ShapeCasts.Face(forward.EmptyCopied());
        builder.NaturalRestriction(grown, false);
        foreach (Wire bound in loops)
        {
            builder.Add(grown, bound.IsSame(loop) ? FaceLoops.WireOf(builder, outline) : bound);
        }
        grown.TShape()?.FreezeGraph();
        if (!IsSimple(face) && Folds(grown, ConstructionDiagnostics.ExtendFailed, "extended face", "Extend it by less.") is { } folds)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(folds.WithShapes([edge, face]));
        }
        Shape result = Put(sheet, forward, grown);
        ShapeHistoryEntry[] entries =
        [
            new ShapeHistoryEntry(edge, ShapeHistoryKind.Removed, []),
            .. goneVertices.Select(static v => new ShapeHistoryEntry(v, ShapeHistoryKind.Removed, [])),
            new ShapeHistoryEntry(face, ShapeHistoryKind.Modified, [grown]),
            .. replaced.Select(static r => new ShapeHistoryEntry(r.From, ShapeHistoryKind.Modified, [r.To])),
            new ShapeHistoryEntry(edge, ShapeHistoryKind.Generated, [moved]),
        ];
        var built = new ShapeWithHistory<Shape>(result, ShapeHistory.Create(entries));
        if (Validity.Problem(result, "The extended sheet") is { } invalid)
        {
            return Result<ShapeWithHistory<Shape>>.Invalid(built, invalid);
        }
        double expected = face.IntegrateAreaOrThrow() + strip.IntegrateAreaOrThrow(), area = grown.IntegrateAreaOrThrow();
        return Math.Abs(area - expected) <= 1e-6 * strip.IntegrateAreaOrThrow() + 1e-9 * expected + 2 * tolerance * edge.ToCurve().Length
            ? Result<ShapeWithHistory<Shape>>.Success(built)
            : Result<ShapeWithHistory<Shape>>.Invalid(built, Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"The extended sheet is wrong: its face measures {area:G9}, where the face and what was added measure {expected:G9}.")));

        static InvalidOperationException Astray() => new("An edge along a surface's line couldn't be made.");
    }

    // Whether any other edge of a face runs into what is added to it, or along its sides, in the surface's parameters
    private static bool OutlineIn(Face forward, Reach reach, Edge edge)
    {
        Vector2D along = reach.Last - reach.First;
        double across = along.X * reach.Way.Y - along.Y * reach.Way.X;
        foreach (Edge other in FaceLoops.Loops(forward).SelectMany(w => FaceLoops.Walk(w, forward)).Where(e => !e.IsSame(edge)))
        {
            foreach (Point2D p in FaceLoops.Sampled(other, forward, 32) ?? [])
            {
                Vector2D from = p - reach.First;
                double a = (from.X * reach.Way.Y - from.Y * reach.Way.X) / across, b = (along.X * from.Y - along.Y * from.X) / across;
                if (a > -1e-6 && a < 1 + 1e-6 && b > 1e-3 && b < 1 + 1e-6)
                {
                    return true;
                }
            }
        }
        return false;
    }

    // Whether a face's surface folds or crosses itself. That is asked of whole patches of a surface, so of a face with any other outline
    // it is asked of the patch round it, which refuses a fold inside that and outside the face too
    private static Diagnostic? Folds(Face face, DiagnosticCode code, string what, string advice)
    {
        if (SurfaceFolds.Problem(face, code, what, advice) is { } own)
        {
            return own;
        }
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        if (SurfaceFolds.Natural(face, u0, u1, v0, v1) || !face.TryGetSurface(out Surface? surface))
        {
            return null;
        }
        return Face.FromSurface(surface, (new Interval(u0, u1), new Interval(v0, v1))).TryGetValue(out Face round)
            ? SurfaceFolds.Problem(round, code, what, advice + " (Its surface was searched as a whole patch round the face, so that may lie outside it, or in a hole left open.)") : null;
    }

    // How near faces count as meeting: the tolerances of the two
    private const double MeetingGap = 2 * Tolerances.Linear;

    // The shape with a face, turned forward, in place of one of its own
    private static Shape Put(Shape shape, Face from, Face to)
    {
        if (shape.IsSame(from))
        {
            return to.AsShape().Oriented(shape.Orientation);
        }
        var reshape = new ReShape();
        reshape.Replace(from, to);
        return reshape.Apply(shape);
    }

    // What is added past the edge, from a part of the way out
    private static Face Patch(Face forward, Reach reach, double from, double start = 0, double end = 1)
    {
        forward.TryGetSurface(out Surface? surface);
        Vector2D along = reach.Last - reach.First;
        (Point2D first, Point2D last) = (start > 0 ? reach.First + along * start : reach.First, end < 1 ? reach.First + along * end : reach.Last);
        Point2D[] corners = [first + reach.Way * from, last + reach.Way * from, last + reach.Way, first + reach.Way];
        if (surface is PlaneSurface)
        {
            return Wire.Polygon([.. corners.Select(c => surface.Evaluate(c.X, c.Y))], closed: true).TryGetValue(out Wire outline)
                && Face.FromSurface(surface, boundary: outline).TryGetValue(out Face flat) ? flat : throw new InvalidOperationException("A rectangle couldn't be made.");
        }
        Interval Range(Func<Point2D, double> of) => new(corners.Min(of), corners.Max(of));
        return Face.FromSurface(surface!, (Range(static c => c.X), Range(static c => c.Y))).TryGetValue(out Face made)
            ? made : throw new InvalidOperationException("A patch of the surface couldn't be made.");
    }

    // The part of an edge, from one of its ends towards the other, that is a length away in space; no more than half of it
    private static double Little(Face forward, Point2D from, Point2D to, double length)
    {
        forward.TryGetSurface(out Surface? surface);
        Point3D corner = surface!.Evaluate(from.X, from.Y);
        double part = 1e-9;
        while (part < 0.5 && (from + (to - from) * part) is var p && surface.Evaluate(p.X, p.Y).DistanceTo(corner) < length)
        {
            part *= 1.5;
        }
        return Math.Min(part, 0.5);
    }

    // Whether two faces come within a gap of each other by their distance alone, however shallow the angle between them
    private static bool Nears(Face a, Face b, double gap) =>
        a.BoundsOrThrow(optimal: false).Enlarged(1e-6 + gap).Intersects(b.BoundsOrThrow(optimal: false)) && (!a.Distance(b).TryGetValue(out DistanceResult? apart) || apart.Value <= gap);

    private static double DistanceTo(Edge edge, Point3D point) =>
        edge.Distance(Vertex.VertexAt(point)).TryGetValue(out DistanceResult? found) ? found.Value : double.PositiveInfinity;

    private static Result<ShapeWithHistory<Shape>> Crossing(Edge edge, Face face, double distance) => Result<ShapeWithHistory<Shape>>.Failure(
        Diagnostic.Error(ConstructionDiagnostics.ExtendFailed, string.Create(CultureInfo.InvariantCulture,
            $"The sheet can't be extended by {distance:G6} at this edge: what is added would meet the sheet away from the edge, crossing it or running along another of its edges."))
            .WithShapes([edge, face]));

    private static Result<ShapeWithHistory<Shape>> NotExtended(string message, params ReadOnlySpan<Shape> shapes) =>
        Result<ShapeWithHistory<Shape>>.Failure(Diagnostic.Error(ConstructionDiagnostics.ExtendFailed, message).WithShapes([.. shapes]));

    // Where an edge starts and ends as it runs, in the surface's parameters, and the way out from it
    private readonly record struct Reach(Point2D First, Point2D Last, Vector2D Way);

    // How far to go in the surface's parameters to move an edge of a forward face out by a distance; or why it can't be
    private static (Reach? Reach, Diagnostic? Why) Reached(Face forward, Edge edge, double distance)
    {
        if (!forward.TryGetSurface(out Surface? surface) || surface is TrimmedSurface || FaceLoops.Sampled(edge, forward, 32) is not { } uv)
        {
            return No("The face has no surface to carry on along.");
        }
        double near = Math.Max(edge.Tolerance, Tolerances.Linear);
        Point3D On(double u, double v) => surface.Evaluate(u, v);
        Point2D begin = uv[0], finish = uv[^1];

        if (surface is PlaneSurface)
        {
            Vector2D run = finish - begin;
            if (!(run.Magnitude > near) || !Runs(edge, forward, p => Math.Abs((p - begin).Cross(run)) <= near * run.Magnitude))
            {
                return No("The edge isn't straight, and a plane is extended past a straight edge only: nothing says how its sides would go on.");
            }
            // The face is on the left
            return (new Reach(begin, finish, new Vector2D(run.Y, -run.X) * (distance / run.Magnitude)), null);
        }

        // Along a line of the surface's parameters, all one way
        bool alongU = Runs(edge, forward, p => On(p.X, begin.Y).DistanceTo(On(p.X, p.Y)) <= near), alongV = !alongU && Runs(edge, forward, p => On(begin.X, p.Y).DistanceTo(On(p.X, p.Y)) <= near);
        double first = alongU ? begin.X : begin.Y, last = alongU ? finish.X : finish.Y;
        if (!(alongU || alongV) || Enumerable.Range(0, uv.Length - 1).Any(k => ((alongU ? uv[k + 1].X - uv[k].X : uv[k + 1].Y - uv[k].Y) > 0) != last > first))
        {
            return No($"The edge runs at a slant over its {Word(surface)}, which can be extended only past an edge square to its lines.");
        }
        // The parameter across the edge, and which way is out: away from the left
        double start = alongU ? begin.Y : begin.X;
        int way = alongU ? (last > first ? -1 : 1) : (last > first ? 1 : -1);
        double low = Math.Min(first, last), high = Math.Max(first, last);
        double Free() => FreeRound(forward, edge, alongU, start, way, low, high, alongU ? surface.VPeriod : surface.UPeriod);

        bool atAxis = false;
        (double End, double Most) ToAxis(RevolutionSurface turned, double from, int out1)
        {
            double? round = turned.IsVPeriodic ? Free() : null;
            (double End, double Most) along = Along(turned.BasisCurve, round, from, out1, distance);
            // Asked for more than all there is of the curve, all of that is looked over
            double far = along.End == from && along.Most > 0 && double.IsFinite(along.Most) ? Along(turned.BasisCurve, round, from, out1, along.Most * (1 - 1e-9)).End : along.End;
            if (AxisMet(turned, from, out1, far) is not { } met)
            {
                return along;
            }
            atAxis = true;
            return (from, Math.Min(along.Most, met));
        }
        (double end, double most)? reached = alongU ? surface switch
        {
            CylindricalSurface => (start + way * distance, double.PositiveInfinity),
            ConicalSurface cone => (start + way * distance, ToTip(cone, start, way)),
            SphericalSurface sphere => (start + way * distance / sphere.Radius, (Math.PI / 2 - way * start) * sphere.Radius),
            ToroidalSurface torus => (start + way * distance / torus.MinorRadius, Free() * torus.MinorRadius),
            ExtrusionSurface => (start + way * distance, double.PositiveInfinity),
            RevolutionSurface turned => ToAxis(turned, start, way),
            _ => null,
        } : surface switch
        {
            CylindricalSurface cylinder => (start + way * distance / cylinder.Radius, Free() * cylinder.Radius),
            ExtrusionSurface drawn => Along(drawn.BasisCurve, drawn.IsUPeriodic ? Free() : null, start, way, distance),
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
                CylindricalSurface or ToroidalSurface => "the face again, round its surface",
                RevolutionSurface when atAxis => "the surface's axis",
                ExtrusionSurface { IsUPeriodic: true } or RevolutionSurface { IsVPeriodic: true } => "the face again, round its surface",
                _ => "the end of the surface's own curve",
            };
            return (null, Diagnostic.Error(ConstructionDiagnostics.ExtendFailed, string.Create(CultureInfo.InvariantCulture,
                $"The face can't be extended by {distance:G6} at this edge: that reaches {what}; {limit}.")).WithValue("limit", Math.Max(0, go.most)));
        }
        double nearest = Math.Min(start, go.end), far = Math.Max(start, go.end);
        // The lines across are square to those along, everywhere on the strip, and don't run into the axis: asked at enough places of
        // each span of the surface's own curve that a polynomial square at them all is square everywhere
        double[] ones = alongU && surface is ExtrusionSurface top ? Places(top.BasisCurve, low, high) : Even(low, high);
        double[] others = surface switch
        {
            RevolutionSurface turned when alongU => Places(turned.BasisCurve, nearest, far),
            ExtrusionSurface drawn when !alongU => Places(drawn.BasisCurve, nearest, far),
            _ => Even(nearest, far),
        };
        foreach (double a in ones)
        {
            foreach (double b in others)
            {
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
        // The way out has the length asked for, by its points
        if (surface is ExtrusionSurface or RevolutionSurface)
        {
            double[] steps = [.. others.Concat(Enumerable.Range(0, 1025).Select(k => nearest + (far - nearest) * k / 1024)).Order()];
            double gone = Enumerable.Range(1, steps.Length - 1).Sum(k => (alongU ? On(first, steps[k]) : On(steps[k], first)).DistanceTo(alongU ? On(first, steps[k - 1]) : On(steps[k - 1], first)));
            if (!(Math.Abs(gone - distance) <= 1e-3 * distance + 4 * near))
            {
                return No(string.Create(CultureInfo.InvariantCulture, $"The face can't be extended by {distance:G6} at this edge: the way measured along its {Word(surface)} came out {gone:G6} long."));
            }
        }
        return (alongU ? new Reach(new Point2D(first, start), new Point2D(last, start), new Vector2D(0, go.end - start))
                       : new Reach(new Point2D(start, first), new Point2D(start, last), new Vector2D(go.end - start, 0)), null);

        static (Reach?, Diagnostic?) No(string message) => (null, Diagnostic.Error(ConstructionDiagnostics.ExtendFailed, message));
    }

    // Whether all of an edge's curve in the surface's parameters keeps to a condition that holds between points where it holds at them: of
    // a spline whose poles all do, all of it; else its points are asked, many to each of its spans
    private static bool Runs(Edge edge, Face face, Func<Point2D, bool> keeps)
    {
        Curve2D curve = FaceLoops.Along(edge, face, out double first, out double last)!;
        while (curve is TrimmedCurve2D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        if (curve is LineCurve2D)
        {
            return keeps(curve.Evaluate(first)) && keeps(curve.Evaluate(last));
        }
        int steps = 256;
        if (curve is BSplineCurve2D spline)
        {
            if (Enumerable.Range(1, spline.ControlPointCount).All(k => keeps(spline.Pole(k))))
            {
                return true;
            }
            steps = Math.Max(steps, 16 * spline.ControlPointCount);
        }
        return Enumerable.Range(0, steps + 1).All(k => keeps(curve.Evaluate(first + (last - first) * k / steps)));
    }

    private static double[] Even(double from, double to) => [.. Enumerable.Range(0, 9).Select(i => from + (to - from) * i / 8)];

    // Parameters along part of a curve, in each span of it more than a polynomial of its degree (twice that where it is rational) can be
    // 0 at without being 0
    private static double[] Places(Curve3D curve, double from, double to)
    {
        // A curve offset from a spline has the spline's spans, and is no polynomial in them
        int more = 1;
        while (curve is TrimmedCurve3D or OffsetCurve3D)
        {
            more = curve is OffsetCurve3D ? 4 : more;
            curve = curve is OffsetCurve3D off ? off.BasisCurve : ((TrimmedCurve3D)curve).BasisCurve;
        }
        var ends = new List<double> { from };
        int each = 64;
        if (curve is BSplineCurve3D spline)
        {
            // A periodic one's spans come again each period
            double period = spline.IsPeriodic ? spline.Period : 0;
            for (int turn = period > 0 ? (int)Math.Floor((from - spline.LastParameter) / period) : 0; turn <= (period > 0 ? (int)Math.Ceiling((to - spline.FirstParameter) / period) : 0); turn++)
            {
                ends.AddRange(spline.Knots.Select(k => k + turn * period).Where(k => k > from && k < to));
            }
            ends.Sort();
            each = more * ((spline.IsRational ? 2 : 1) * spline.Degree + 2);
        }
        ends.Add(to);
        return [.. Enumerable.Range(1, ends.Count - 1).SelectMany(i => Enumerable.Range(0, each).Select(k => ends[i - 1] + (ends[i] - ends[i - 1]) * (k + 0.5) / each)), from, to];
    }

    // How far along a revolved surface's curve it meets the axis, up to a parameter, if it does
    private static double? AxisMet(RevolutionSurface surface, double from, int way, double to) => AxisAt(surface, from, way, to) is not { } at ? null
        : surface.IsVPeriodic ? Along(surface.BasisCurve, Math.Abs(at - from), from, way, 0).Most
        : Math.Abs(CurveMeasures.Length(new CurveAdaptor(surface.BasisCurve), from, at));

    // The parameter it does that at
    private static double? AxisAt(RevolutionSurface surface, double from, int way, double to)
    {
        double reach = to == from ? way * 1.0 : to - from;
        double Off(double t)
        {
            Point3D p = surface.BasisCurve.Evaluate(t);
            return (p - surface.Axis.Origin).Cross(surface.Axis.Direction.ToVector()).Magnitude;
        }
        if (to == from)
        {
            return null;
        }
        // Even steps over the reach, and ever smaller ones towards its start, so that how much is asked for doesn't hide what is near
        double[] parts = [.. Enumerable.Range(0, 257).Select(static k => k / 256.0).Concat(Enumerable.Range(8, 32).SelectMany(static j => Enumerable.Range(8, 8).Select(m => m / 8.0 * Math.Pow(2, -j)))).Distinct().Order()];
        double[] off = [.. parts.Select(p => Off(from + reach * p))];
        for (int k = 1; k < parts.Length; k++)
        {
            if (off[k] > off[k - 1] || (k + 1 < parts.Length && off[k] > off[k + 1]))
            {
                continue;
            }
            double low = parts[k - 1], high = parts[Math.Min(parts.Length - 1, k + 1)];
            for (int n = 0; n < 80; n++)
            {
                double third = (high - low) / 3;
                (low, high) = Off(from + reach * (low + third)) < Off(from + reach * (high - third)) ? (low, high - third) : (low + third, high);
            }
            double at = from + reach * (low + high) / 2;
            if (Off(at) < Tolerances.Linear)
            {
                // Another meeting a little before it can lie between the same steps: those up to this one are finer. It is another only where
                // the curve leaves the axis between the two
                double before = from + (at - from) * 0.999;
                return AxisAt(surface, from, way, before) is { } sooner && Off((sooner + at) / 2) >= Tolerances.Linear ? sooner : at;
            }
        }
        return null;
    }

    // How far round, in the parameter across an edge, the surface is free from it to the face again: to the first of the face's other edges
    // that has a point between the edge's two ends' lines, or the whole period. One that only runs along such a line doesn't face the edge
    private static double FreeRound(Face face, Edge edge, bool alongU, double start, int way, double low, double high, double period)
    {
        double free = period, slack = 1e-9 * Math.Max(1, high - low);
        foreach (Edge other in FaceLoops.Loops(face).SelectMany(w => FaceLoops.Walk(w, face)).Where(e => !e.IsSame(edge)))
        {
            if (FaceLoops.Sampled(other, face, 128) is not { } points)
            {
                continue;
            }
            for (int k = 1; k < points.Length; k++)
            {
                (double at, double across) One(Point2D p) => alongU ? (p.X, p.Y) : (p.Y, p.X);
                var (a, b) = (One(points[k - 1]), One(points[k]));
                // The part of it between the lines, which a period may have moved
                double span = alongU ? (face.TryGetSurface(out Surface? s) && s!.IsUPeriodic ? s.UPeriod : 0) : (face.TryGetSurface(out s) && s!.IsVPeriodic ? s.VPeriod : 0);
                foreach (double turn in span > 0 ? (double[])[-span, 0, span] : [0])
                {
                    double from = 0, to = 1, rise = b.at - a.at;
                    if (Math.Abs(rise) < 1e-15)
                    {
                        if (a.at + turn < low + slack || a.at + turn > high - slack)
                        {
                            continue;
                        }
                    }
                    else
                    {
                        double p = (low + slack - turn - a.at) / rise, q = (high - slack - turn - a.at) / rise;
                        (from, to) = (Math.Max(0, Math.Min(p, q)), Math.Min(1, Math.Max(p, q)));
                        if (from > to)
                        {
                            continue;
                        }
                    }
                    foreach (double t in (ReadOnlySpan<double>)[from, to])
                    {
                        double gap = way * (a.across + (b.across - a.across) * t - start);
                        gap -= Math.Floor(gap / period) * period;
                        if (gap > 1e-9 && gap < period - 1e-9)
                        {
                            free = Math.Min(free, gap);
                        }
                    }
                }
            }
        }
        return free;
    }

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
            // A turn at a time: a spline is measured between its first and last knots only
            double start = curve.FirstParameter, period = curve.LastParameter - start, end = from + way * turn, at = from, left = length;
            double? met = null;
            most = 0;
            while (way * (end - at) > 1e-12 * period)
            {
                double turns = (at - start) / period, shift = (way > 0 ? Math.Floor(turns + 1e-12) : Math.Ceiling(turns - 1e-12) - 1) * period;
                double to = way > 0 ? Math.Min(start + shift + period, end) : Math.Max(start + shift, end);
                double run = Math.Abs(CurveMeasures.Length(adaptor, at - shift, to - shift));
                if (met is null && left < run)
                {
                    met = CurveMeasures.ParameterAtLength(adaptor, way * left, at - shift) + shift;
                }
                left -= run;
                most += run;
                at = to;
            }
            return (met is { } there && length < most ? there : from, most);
        }
        double bound = way > 0 ? curve.LastParameter : curve.FirstParameter;
        most = Precision.IsInfinite(bound) ? double.PositiveInfinity : Math.Abs(CurveMeasures.Length(adaptor, from, bound));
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
        Face forward = FaceLoops.Forward(face);
        List<Wire> filled = FaceLoops.Holes(forward, out List<Wire> loops);
        // Each outline as its edges run, and the holes in it that the seam crosses
        List<Wire> outlines = [.. loops.Where(l => !filled.Any(f => f.IsSame(l)))];
        List<Edge>[] walks = [.. outlines.Select(w => FaceLoops.Walk(w, forward))];
        List<FaceLoops.Window> windows = [.. walks.SelectMany(w => FaceLoops.Windows(w, forward))];
        List<Edge> tangled = [.. walks.SelectMany(w => FaceLoops.Tangled(w, forward))];
        if (tangled.Count > 0 && (named is null || named.Any(n => tangled.Any(t => t.IsSame(n)))))
        {
            return NotUntrimmed("The face has a hole that can't be filled: its surface's seam crosses it more than once, or two seams cross in it.",
                                [.. tangled.Select(static e => (Shape)e), face]);
        }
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
        for (int i = 0; i < walks.Length; i++)
        {
            while (FaceLoops.Windows(walks[i], forward).FirstOrDefault(w => named is null || w.Edges.Any(o => named.Any(e => e.IsSame(o)))) is { } window)
            {
                if (FaceLoops.Closed(window, walks[i], forward) is not { } closed)
                {
                    return NotUntrimmed("A hole of the face can't be filled: its surface's seam crosses it, and doesn't run along a line of the surface either side of it.", face);
                }
                walks[i] = closed.Walk;
                halves.AddRange(closed.Halves);
                seams.Add((window.Before, closed.Seam));
                seams.Add((window.After, closed.Seam));
                goneEdges.AddRange(window.Edges);
            }
        }

        // A hole's corners go with it, but one that another edge of the face has too, as where the hole touches the outline at a point
        Face[] others = [.. shape.AllFaces().Where(f => !f.IsSame(face))];
        bool Goes(Edge e) => goneEdges.Any(g => g.IsSame(e)) || seams.Any(s => s.From.IsSame(e));
        Vertex[] corners = [.. goneEdges.SelectMany(static e => e.AllVertices()).Distinct()];
        Vertex[] stay = [.. face.AllEdges().Where(e => !Goes(e)).SelectMany(static e => e.AllVertices())];
        Vertex[] goneVertices = [.. corners.Where(c => !stay.Any(s => s.IsSame(c)))];
        Face? user = others.Where(o => o.AllEdges().Any(Goes) || o.AllVertices().Any(v => corners.Any(g => g.IsSame(v)))).Select(static f => (Face?)f).FirstOrDefault();
        if (user is { } beside)
        {
            return NotUntrimmed("A hole of the face can't be filled in place: another face uses its edge, and would be left hanging. "
                                + "Untrim a copy of the face on its own, given without the shape it is part of.", face, beside);
        }
        if (shape.AllEdges().Any(e => !Goes(e) && !face.AllEdges().Any(o => o.IsSame(e)) && e.AllVertices().Any(v => corners.Any(g => g.IsSame(v)))))
        {
            return NotUntrimmed("A hole of the face can't be filled: another edge starts from its corner.", face);
        }

        // The face with those loops left out
        var builder = new BrepBuilder();
        Face whole = ShapeCasts.Face(forward.EmptyCopied());
        foreach (Wire loop in loops.Where(l => !filled.Any(f => f.IsSame(l))))
        {
            int i = outlines.FindIndex(o => o.IsSame(loop));
            builder.Add(whole, i >= 0 && walks[i].Any(e => seams.Any(s => s.To.IsSame(e))) ? FaceLoops.WireOf(builder, walks[i]) : loop);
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
            if (others.FirstOrDefault(o => Meets(patch, o, MeetingGap)) is { IsDefault: false } met)
            {
                return NotUntrimmed("A hole of the face can't be filled in place: another face of the sheet passes through it, lies in it or touches it.", face, met);
            }
        }
        if (!IsSimple(face) && Folds(whole, ConstructionDiagnostics.UntrimFailed, "untrimmed face", "The face was cut round where its surface does that.") is { } folds)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(folds.WithShapes([face]));
        }

        Shape result = Put(shape, forward, whole);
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
            .. goneVertices.Select(static v => new ShapeHistoryEntry(v, ShapeHistoryKind.Removed, [])),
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

    // Whether two faces come within a gap of each other anywhere; an answer that can't be had counts as yes
    private static bool Meets(Face a, Face b, double gap)
    {
        BoundingBox one = a.BoundsOrThrow(optimal: false), other = b.BoundsOrThrow(optimal: false);
        if (!one.Enlarged(2 * gap).Intersects(other))
        {
            return false;
        }
        if (!a.Distance(b).TryGetValue(out DistanceResult? apart) || apart.Value <= gap)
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
