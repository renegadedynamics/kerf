// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Topology;
using Tool = Kerf.Engine.Topology.Brep.Tool;

namespace Kerf.Offsets;

/// <summary>
/// Whether the edges of an offset or a wall really lie on the faces they bound, where an edge's tolerance is too large to say so (decision 189901).
/// </summary>
/// <remarks>
/// The validity check holds an edge to its own tolerance, so one with a tolerance larger than the distance is valid wherever its faces are. Such a
/// tolerance is no fault by itself, as right results have it too: it only says which edges to measure.
/// </remarks>
internal static class OffsetSeams
{
    // How much of the distance an edge may really be off its faces
    private const double Share = 0.05;

    // The equal steps an edge is followed in, besides its curves' own knots and the middles between them
    private const int Steps = 200;

    // The steps it is followed in again before anything is refused. Two curves on the same line at different speeds are followed at different points, each off
    // the chords between the other's: by 1.2e-4 of a circle's radius in 200 steps, which is a gap to a thin enough wall, and 5e-7 of it in these
    private const int FineSteps = 3200;

    /// <summary>The error where an edge of the result with a tolerance larger than the distance, and than any edge or corner of the input has, really lies off one of
    /// its faces, or null.</summary>
    internal static Diagnostic? Parted(Shape input, Shape result, double distance, string what, CancellationToken cancellationToken = default)
    {
        cancellationToken = Cancellation.Effective(cancellationToken);
        double asked = Math.Abs(distance), inputs = -1;
        for (var faces = new Explorer(result, ShapeKind.Face); faces.More(); faces.Next())
        {
            // A seam comes twice, once each way round, with the curve of each side
            for (var edges = new Explorer(faces.Current(), ShapeKind.Edge); edges.More(); edges.Next())
            {
                var edge = (Edge)edges.Current();
                double loose = Tool.Tolerance(edge);
                if (!(loose > asked) || Tool.Degenerated(edge))
                {
                    continue;
                }
                if (inputs < 0)
                {
                    inputs = input.AllEdges().Select(static e => Tool.Tolerance(e)).Concat(input.AllVertices().Select(static v => Tool.Tolerance(v))).Append(0).Max();
                }
                if (loose > inputs && Off(edge, (Face)faces.Current(), Steps, cancellationToken).Gap > Share * asked
                    && Off(edge, (Face)faces.Current(), FineSteps, cancellationToken) is var (gap, at) && gap > Share * asked)
                {
                    var corner = Corner(input, at, gap, asked);
                    string where = corner is { } sharp
                        ? FormattableString.Invariant($"no join was made at the sharp corner where a face meets itself, at {LocalFrame.Said(sharp, "G6")}, whose two sides end {gap:G3} apart")
                        : FormattableString.Invariant($"its walls don't close at {LocalFrame.Said(at, "G6")}, where an edge lies {gap:G3} from a face it bounds");
                    // Tried on such a corner: right with round and mitred joins alike. Mitred joins, or a fillet of the corner first, fail there too
                    string help = corner is null ? "" : " Where that face comes from one closed curve, draw the curve as two edges that meet at the corner.";
                    return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture, $"{what} is wrong: {where}; {asked:G6} was asked.{help}"))
                        .WithValue("gap", gap).WithValue("tolerance", loose);
                }
            }
        }
        return null;
    }

    // The sharp corner a face of the input has at its seam, if the gap is there and is what that corner makes: its two sides, each moved along its own normal,
    // are then exactly as far apart as the gap, so nothing joins them. Null where that isn't shown to be the cause
    private static Point3D? Corner(Shape input, Point3D at, double gap, double asked)
    {
        foreach (Face face in input.AllFaces())
        {
            foreach (Edge edge in face.AllEdges())
            {
                if (Tool.Degenerated(edge) || !Tool.IsClosed(edge, face) || Tool.Curve(edge, out double first, out double last) is not { } curve)
                {
                    continue;
                }
                double[] steps = [.. Enumerable.Range(0, Steps + 1).Select(i => first + (last - first) * i / Steps)];
                double t = steps.MinBy(s => curve.Value(s).DistanceTo(at));
                Point3D corner = curve.Value(t);
                if (corner.DistanceTo(at) <= asked * (1 + Share) && Normal(edge, face, t) is { } one && Normal((Edge)edge.Reversed(), face, t) is { } other
                    && Math.Abs((one - other).Magnitude * asked - gap) <= Share * gap)
                {
                    return corner;
                }
            }
        }
        return null;
    }

    // A face's unit normal at a point of an edge, on the side of the face the edge's use is of
    private static Vector3D? Normal(Edge edge, Face face, double t)
    {
        if (Tool.CurveOnSurface(edge, face, out _, out _) is not { } drawn)
        {
            return null;
        }
        Point2D q = drawn.Value(t);
        new FaceSurfaceAdaptor(face, false).D1(q.X, q.Y, out _, out Vector3D u, out Vector3D v);
        Vector3D normal = u.Cross(v);
        return normal.Magnitude > 0 ? normal / normal.Magnitude : null;
    }

    /// <summary>How far an edge's own curve and its curve on a face are apart, at most, and where, by their shapes alone, not by their parameters. On a face it has no
    /// curve on, how far it is from the face's surface. Nothing for an edge without a curve of its own.</summary>
    internal static (double Gap, Point3D At) Off(Edge edge, Face face, int steps, CancellationToken cancellationToken)
    {
        if (Tool.Curve(edge, out double first, out double last) is not { } curve)
        {
            return default;
        }
        if (Tool.CurveOnSurface(edge, face, out double from, out double to) is not { } drawn)
        {
            (double Gap, Point3D At) most = default;
            foreach (double share in Shares(Knots(curve, first, last), steps))
            {
                Cancellation.ThrowIfRequested(cancellationToken);
                Point3D p = curve.Value(first + (last - first) * share);
                if (Tool.Surface(face)!.TryProjectNearest(p, out var foot) && foot.Point.DistanceTo(p) is var off && off > most.Gap)
                {
                    most = (off, p);
                }
            }
            return most;
        }
        var surface = new FaceSurfaceAdaptor(face, false);
        double[] shares = [.. Shares(Knots(curve, first, last).Concat(Knots(drawn, from, to)), steps)];
        Point3D[] own = [.. shares.Select(s => curve.Value(first + (last - first) * s))];
        Point3D[] on = [.. shares.Select(s => drawn.Value(from + (to - from) * s)).Select(q => surface.Value(q.X, q.Y))];
        var there = Apart(on, own, cancellationToken);
        var back = Apart(own, on, cancellationToken);
        return there.Gap >= back.Gap ? there : back;
    }

    private static IEnumerable<double> Shares(IEnumerable<double> knots, int steps)
    {
        double[] ends = [.. knots.Where(static k => k is > 0 and < 1).Append(0).Append(1).Distinct().Order()];
        return Enumerable.Range(0, steps + 1).Select(i => (double)i / steps).Concat(ends).Concat(ends.Skip(1).Zip(ends, static (a, b) => (a + b) / 2)).Distinct().Order();
    }

    // A spline's knots, as shares of the range used
    private static IEnumerable<double> Knots(object curve, double first, double last) => curve switch
    {
        BSplineCurve3D spline => spline.Knots.Select(k => (k - first) / (last - first)),
        BSplineCurve2D spline => spline.Knots.Select(k => (k - first) / (last - first)),
        TrimmedCurve3D trimmed => Knots(trimmed.BasisCurve, first, last),
        TrimmedCurve2D trimmed => Knots(trimmed.BasisCurve, first, last),
        _ => [],
    };

    // The furthest any point of one line is from the other, and where. The lines have as many points, so a point's nearest is looked for from its own place
    // outwards: where one line lies on the other that is soon found, however many points they have
    private static (double Gap, Point3D At) Apart(Point3D[] points, Point3D[] line, CancellationToken cancellationToken)
    {
        double most = 0;
        Point3D at = points[0];
        for (int own = 0; own < points.Length; own++)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            Point3D p = points[own];
            double least = double.PositiveInfinity;
            for (int step = 0; step < 2 * line.Length && least > most; step++)
            {
                // own, own + 1, own - 1, own + 2, ...
                int i = own + (step % 2 == 0 ? -step / 2 : (step + 1) / 2);
                if (i < 1 || i >= line.Length)
                {
                    continue;
                }
                Vector3D along = line[i] - line[i - 1], to = p - line[i - 1];
                double length = along.Dot(along), share = length > 0 ? Math.Clamp(to.Dot(along) / length, 0, 1) : 0;
                least = Math.Min(least, (to - along * share).Magnitude);
            }
            if (least > most)
            {
                (most, at) = (least, p);
            }
        }
        return (most, at);
    }
}
