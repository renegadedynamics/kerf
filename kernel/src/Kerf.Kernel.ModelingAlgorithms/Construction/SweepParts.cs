// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Filling;
using Kerf.Engine.Construction.Surfaces;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// Kerf (decision 84610): whether a sweep crosses itself at a corner of its path: a rounded corner, or the tip of a mitred one,
/// through another part of it. <see cref="SweepCrossing"/> looks at the faces swept along the path's edges only, and takes a leg
/// to end where the path does, and <see cref="SurfaceFolds"/> samples the corners' faces and doesn't see a small crossing beside
/// a face's edge.
/// <list type="number">
/// <item>The sweep's parts are its legs (the faces swept along one law of the path), its rounded corners and its ends. Each
/// lies in a tube of the section's reach about its stretch of the path, a leg's lengthened at a mitre by the reach times the
/// tangent of half the turn. Parts whose tubes are clear of each other are passed over; so are parts that a plane parts by
/// the way they are made: a straight leg and the corner or end it runs to, and what lies at a straight leg's two ends.</item>
/// <item>Of the pairs left, the faces whose boxes meet and that share no vertex are intersected, surface with surface.</item>
/// </list>
/// </summary>
internal static class SweepParts
{
    // The kinds of part: a leg's index is its law's, a corner's its place among the pipe's corners
    private enum Kind
    {
        Leg,
        Corner,
        End,
    }

    // A chord of a part's stretch of the path, and how far the path strays from it
    private readonly record struct Chord(Point3D From, Point3D To, double Sag);

    private sealed record Part(Kind Kind, int Index)
    {
        public List<(Face Face, Box Box, HashSet<Shape> Vertices)> Faces { get; } = [];

        public List<Chord> Path { get; } = [];
    }

    // How deep one face must run beneath another to cross it: less is a touch
    private const double Deep = 5e-7;

    /// <summary>The error for a built sweep one of whose corners runs into another part of it, or null.</summary>
    public static Diagnostic? Problem(MakePipeShell pipe, in Shape made, double tolerance, string advice)
    {
        IReadOnlyList<Sweep.Corner> corners = pipe.Corners;
        if (corners.Count == 0 || pipe.Location is not { } location)
        {
            return null;
        }

        int count = location.LawCount;
        bool closed = location.IsClosed();
        double reach = SweepMeasures.ReachOf(pipe);
        var straight = new bool[count + 1];
        for (int k = 1; k <= count; k++)
        {
            straight[k] = location.Law(k).GetCurve()?.GetType() == CurveKind.Line;
        }

        List<Part> parts = Parts(pipe, made, location, corners, straight, reach);
        for (int i = 0; i < parts.Count; i++)
        {
            for (int j = i + 1; j < parts.Count; j++)
            {
                if (!Asked(parts[i], parts[j]) || !Near(parts[i], parts[j]))
                {
                    continue;
                }

                foreach (var a in parts[i].Faces)
                {
                    foreach (var b in parts[j].Faces)
                    {
                        if (a.Box.IsOut(b.Box) || a.Vertices.Overlaps(b.Vertices) || Through(a.Face, b.Face, made.Type == ShapeKind.Solid, tolerance) is not { } at)
                        {
                            continue;
                        }

                        bool rounded = parts[i].Kind == Kind.Corner || parts[j].Kind == Kind.Corner;
                        string where = string.Create(CultureInfo.InvariantCulture, $"({at.X:G6}, {at.Y:G6}, {at.Z:G6})");
                        return Diagnostic.Error(ConstructionDiagnostics.SweepFolds,
                            $"The sweep's surface folds back on itself or crosses itself: a {(rounded ? "rounded" : "mitred")} corner of it runs into "
                            + $"another part of it near {where}, so the sweep crosses itself and its volume is wrong. {advice}");
                    }
                }
            }
        }

        return null;

        bool Mitred(int law) => corners.Any(c => !c.Rounded && (c.Before == law || c.After == law));

        bool Beside(int law, Part corner) => corners[corner.Index].Before == law || corners[corner.Index].After == law;

        bool Follows(int a, int b) => Math.Abs(a - b) == 1 || closed && Math.Abs(a - b) == count - 1;

        // Whether the pair can cross in a way nothing else looks for
        bool Asked(Part a, Part b)
        {
            (a, b) = a.Kind <= b.Kind ? (a, b) : (b, a);
            return (a.Kind, b.Kind) switch
            {
                (Kind.Leg, Kind.Leg) => a.Index != b.Index && !Follows(a.Index, b.Index) && (Mitred(a.Index) || Mitred(b.Index)),
                (Kind.Leg, Kind.Corner) => !(straight[a.Index] && Beside(a.Index, b)),
                (Kind.Leg, Kind.End) => Mitred(a.Index) && !(straight[a.Index] && a.Index == b.Index),
                (Kind.Corner, Kind.Corner) => !Enumerable.Range(1, count).Any(k => straight[k] && Beside(k, a) && Beside(k, b)) || count == 2 && closed,
                (Kind.Corner, Kind.End) => !(straight[b.Index] && Beside(b.Index, a)),
                _ => false,
            };
        }

        bool Near(Part a, Part b)
        {
            double clear = 2 * reach + tolerance;
            foreach (Chord p in a.Path)
            {
                foreach (Chord q in b.Path)
                {
                    if (SweepCrossing.Apart(p.From, p.To, q.From, q.To) - p.Sag - q.Sag <= clear)
                    {
                        return true;
                    }
                }
            }

            return false;
        }
    }

    private static List<Part> Parts(MakePipeShell pipe, in Shape made, LocationLaw location, IReadOnlyList<Sweep.Corner> corners, bool[] straight,
                                    double reach)
    {
        int count = location.LawCount;
        var legs = new Part[count + 1];
        for (int k = 1; k <= count; k++)
        {
            legs[k] = new Part(Kind.Leg, k);
            Stretch(legs[k].Path, location.Law(k), straight[k], reach);
            foreach (Sweep.Corner corner in corners.Where(c => !c.Rounded))
            {
                location.Law(k).GetDomain(out double first, out double last);
                double tip = reach * Math.Tan(0.5 * Math.Min(corner.Turn, 3.1));
                foreach (var (here, at, way) in new[] { (corner.Before == k, last, 1), (corner.After == k, first, -1) })
                {
                    if (here)
                    {
                        // Carried on straight, or along the leg's own curve, which strays from its tangent by no more than its sag
                        var leaving = location.Law(k).GetCurve()!.EvalD1(at);
                        double bend = straight[k] ? 0 : SweepMeasures.LargestCurvature(location.Law(k).GetCurve()!, first, last);
                        legs[k].Path.Add(new Chord(leaving.Point, leaving.Point.Translated(leaving.D1.Normalized() * (way * tip)), Math.Min(0.5 * bend * tip * tip, tip)));
                    }
                }
            }
        }

        var rounds = new Part[corners.Count];
        for (int i = 0; i < corners.Count; i++)
        {
            rounds[i] = new Part(Kind.Corner, i);
            rounds[i].Path.Add(new Chord(corners[i].Point, corners[i].Point, 0));
        }

        var owners = new Dictionary<Shape, Part>(ShapeHasher.Instance);
        foreach (var (face, path, _) in pipe.SweptFaces())
        {
            owners[face] = legs[path];
        }

        foreach (var (face, corner) in pipe.CornerFaces)
        {
            owners[face] = rounds[corner];
        }

        location.Law(1).GetDomain(out double start, out _);
        location.Law(count).GetDomain(out _, out double finish);
        var ends = new[] { new Part(Kind.End, 1), new Part(Kind.End, count) };
        Point3D begin = location.Law(1).GetCurve()!.Value(start), stop = location.Law(count).GetCurve()!.Value(finish);
        ends[0].Path.Add(new Chord(begin, begin, 0));
        ends[1].Path.Add(new Chord(stop, stop, 0));
        var others = new List<(Face Face, Box Box, HashSet<Shape> Vertices)>();
        for (Explorer faces = new(made, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face face = ShapeCasts.Face(faces.Current());
            var box = new Box();
            global::Kerf.Engine.Measurement.Bounds.Add(face, ref box, false);
            var vertices = new HashSet<Shape>(ShapeHasher.Instance);
            for (Explorer own = new(face, ShapeKind.Vertex); own.More(); own.Next())
            {
                vertices.Add(own.Current());
            }

            if (owners.TryGetValue(face, out Part? part))
            {
                part.Faces.Add((face, box, vertices));
            }
            else
            {
                others.Add((face, box, vertices));
            }
        }

        // The ends: the one a cap is at is the one its vertices lie nearer to
        foreach (var cap in others)
        {
            double Far(Point3D from) => cap.Vertices.Count == 0 ? 0 : cap.Vertices.Max(v => Tool.Pnt(ShapeCasts.Vertex(v)).DistanceTo(from));
            ends[Far(begin) <= Far(stop) ? 0 : 1].Faces.Add(cap);
        }

        // Where the path closes, nearly straight and so without a corner, the two ends lie flat on each other and each runs into
        // the leg across the join by the turn's sliver. What else comes through an end there comes through a leg's side too
        return [.. legs.Skip(1).Concat(rounds).Concat(location.IsClosed() ? [] : ends).Where(p => p.Faces.Count > 0)];
    }

    // The law's path in chords, each within a sixteenth of the reach of it, or as near as 256 of them come
    private static void Stretch(List<Chord> path, SurfaceLocationLaw law, bool straight, double reach)
    {
        CurveAdaptorBase curve = law.GetCurve()!;
        law.GetDomain(out double first, out double last);
        if (straight)
        {
            path.Add(new Chord(curve.Value(first), curve.Value(last), 0));
            return;
        }

        double bend = SweepMeasures.LargestCurvature(curve, first, last);
        for (int pieces = 8; ; pieces *= 2)
        {
            path.Clear();
            double worst = 0;
            Point3D from = curve.Value(first);
            for (int i = 1; i <= pieces; i++)
            {
                double a = first + (last - first) * (i - 1) / pieces, b = first + (last - first) * i / pieces;
                double length = 0;
                Point3D at = from;
                for (int s = 1; s <= 8; s++)
                {
                    Point3D next = curve.Value(a + (b - a) * s / 8);
                    length += at.DistanceTo(next);
                    at = next;
                }

                length *= 1.05; // By chords, so short of the arc: by under a twentieth while a piece turns by less than π
                double sag = Math.Min(bend * length * length / 8, 0.5 * length);
                worst = Math.Max(worst, sag);
                path.Add(new Chord(from, at, sag));
                from = at;
            }

            if (worst <= reach / 16 || pieces >= 256)
            {
                return;
            }
        }
    }

    // Where one face passes through the other, or null. Of a solid, whose faces have an outer side, each must hold a point
    // beneath the other; of a shell they must meet at an angle along a line inside both
    private static Point3D? Through(Face a, Face b, bool solid, double tolerance)
    {
        if (Whole(a) is not { } sa || Whole(b) is not { } sb)
        {
            return null;
        }

        SurfaceSurfaceIntersection intersection;
        try
        {
            intersection = new SurfaceSurfaceIntersection(sa, sb, tolerance);
        }
        catch (Exception e) when (e is not OperationCanceledException && (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e)))
        {
            return null; // The other checks have found nothing, and this one can't tell
        }

        if (!intersection.IsDone)
        {
            return null;
        }

        double near = Math.Max(10 * tolerance, Math.Max(Tool.Tolerance(a), Tool.Tolerance(b)));
        double[] meet = Meet(a, b, near);
        for (int i = 1; i <= intersection.LineCount; i++)
        {
            Curve3D line = intersection.Line(i);
            // The part of it that both faces' boxes hold: two planes meet along the whole of a line, and a long leg and
            // a mitre's tip along a small part of one
            if (Within(line, meet) is not (double f, double l))
            {
                continue;
            }

            Point3D? first = null;
            const int samples = 64;
            for (int s = 0; s <= samples; s++)
            {
                Point3D point = line.Value(f + (l - f) * s / samples);
                if (On(a, sa, point, near) is not { } pa || On(b, sb, point, near) is not { } pb)
                {
                    continue;
                }

                if (pa.Normal is not { } n || pb.Normal is not { } m)
                {
                    continue; // At a point of the surface with no normal nothing can be told; its neighbours tell
                }

                if (n.Cross(m).Magnitude <= 1e-3)
                {
                    continue;
                }

                if (solid)
                {
                    if (Beneath(b, sb, pb, m, a, sa, n) && Beneath(a, sa, pa, n, b, sb, m))
                    {
                        return point;
                    }
                }
                else if (first is { } from && from.DistanceTo(point) > near)
                {
                    return point;
                }
                else
                {
                    first ??= point;
                }
            }
        }

        return null;

        static Surface? Whole(Face face)
        {
            if (Tool.Surface(face) is not { } surface)
            {
                return null;
            }

            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            return new TrimmedSurface(surface, u0, u1, v0, v1);
        }
    }

    // The least and greatest x, y and z that both faces' boxes hold, wider by `near`
    private static double[] Meet(Face a, Face b, double near)
    {
        double[] meet = [double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity, double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity];
        foreach (Face face in new[] { a, b })
        {
            var box = new Box();
            global::Kerf.Engine.Measurement.Bounds.Add(face, ref box, false);
            box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
            double[] own = [x0, y0, z0, x1, y1, z1];
            for (int k = 0; k < 3; k++)
            {
                meet[k] = Math.Max(meet[k], own[k] - near);
                meet[k + 3] = Math.Min(meet[k + 3], own[k + 3] + near);
            }
        }

        return meet;
    }

    // The stretch of the line, from the first to the last point of it, that lies in the box; null for none
    private static (double First, double Last)? Within(Curve3D line, double[] box)
    {
        double f = line.FirstParameter, l = line.LastParameter;
        Curve3D whole = line;
        while (whole is TrimmedCurve3D trimmed)
        {
            whole = trimmed.BasisCurve;
        }

        if (whole is LineCurve3D)
        {
            Point3D from = line.Value(0);
            Vector3D along = new(from, line.Value(1));
            foreach (var (at, way, lo, hi) in new[] { (from.X, along.X, box[0], box[3]), (from.Y, along.Y, box[1], box[4]), (from.Z, along.Z, box[2], box[5]) })
            {
                if (Math.Abs(way) < 1e-12)
                {
                    if (at < lo || at > hi)
                    {
                        return null;
                    }

                    continue;
                }

                double s = (lo - at) / way, t = (hi - at) / way;
                (f, l) = (Math.Max(f, Math.Min(s, t)), Math.Min(l, Math.Max(s, t)));
            }

            return l > f ? (f, l) : null;
        }

        if (double.IsInfinity(f) || double.IsInfinity(l))
        {
            return null;
        }

        const int looked = 512;
        int first = -1, last = -1;
        for (int i = 0; i <= looked; i++)
        {
            Point3D p = line.Value(f + (l - f) * i / looked);
            if (p.X >= box[0] && p.X <= box[3] && p.Y >= box[1] && p.Y <= box[4] && p.Z >= box[2] && p.Z <= box[5])
            {
                first = first < 0 ? i : first;
                last = i;
            }
        }

        return first < 0 ? null : (f + (l - f) * Math.Max(0, first - 1) / looked, f + (l - f) * Math.Min(looked, last + 1) / looked);
    }

    private readonly record struct Foot(double U, double V, Point3D Point, Vector3D Du, Vector3D Dv, Vector3D? Normal);

    // The point's foot on the face, inside it or on its edge and within `near` of the point, with the outward normal; or null
    private static Foot? On(Face face, Surface surface, Point3D point, double near)
    {
        var projection = new ProjectPointOnSurface(point, surface);
        if (projection.NbPoints() == 0 || projection.LowerDistance() > near)
        {
            return null;
        }

        projection.LowerDistanceParameters(out double u, out double v);
        var classifier = new FaceClassifier();
        classifier.Perform(face, new Point2D(u, v), near);
        if (classifier.State() is not (Containment.In or Containment.On))
        {
            return null;
        }

        surface.D1(u, v, out Point3D foot, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        return new Foot(u, v, foot, du, dv, normal.Magnitude > 1e-12 ? normal.Normalized() * (face.Orientation == Orientation.Reversed ? -1 : 1) : null);
    }

    // Whether the face, from its point `at`, holds a point deep beneath the other: down along itself, as steeply as it goes
    private static bool Beneath(Face face, Surface surface, Foot at, Vector3D own, Face other, Surface under, Vector3D up)
    {
        Vector3D down = up * -1 + own * up.Dot(own);
        double steep = down.Magnitude; // The sine of the angle between the two
        down /= steep;
        double e = at.Du.Dot(at.Du), g = at.Dv.Dot(at.Dv), h = at.Du.Dot(at.Dv), p = down.Dot(at.Du), q = down.Dot(at.Dv);
        double whole = e * g - h * h, step = 2 * Deep / steep;
        var uv = new Point2D(at.U + step * (g * p - h * q) / whole, at.V + step * (e * q - h * p) / whole);
        var classifier = new FaceClassifier();
        classifier.Perform(face, uv, 1e-9);
        if (classifier.State() != Containment.In)
        {
            return false;
        }

        Point3D point = surface.Value(uv.X, uv.Y);
        var projection = new ProjectPointOnSurface(point, under is TrimmedSurface trimmed ? trimmed.BasisSurface : under);
        return projection.NbPoints() > 0 && new Vector3D(projection.NearestPoint(), point).Dot(up) < -Deep;
    }
}
