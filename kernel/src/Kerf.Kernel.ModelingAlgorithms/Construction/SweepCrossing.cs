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
/// Kerf (decision 3386): whether a sweep's path comes back on itself closer than its sections reach, so that the sweep
/// crosses itself. Every section lies within R (the sections' reach, <see cref="SweepMeasure.Reach"/>) of the spine's point
/// it is placed at, so two stretches of the spine further apart than 2R can't meet; stretches along the spine from each
/// other by less than half a turn of its tangent (a turn under π) are left to the bend measure, as a chord square to the
/// tangent at both its ends (where two sections first touch) needs the tangent to turn by π between them.
/// <list type="number">
/// <item>Clearance proved: the spine's pieces, each within κ̄ℓ²/8 of its chord (κ̄ its law's largest curvature, ℓ its
/// length), are paired and halved, branch and bound: a pair whose turn between bounds under π is passed over, a pair whose
/// chords are further apart than 2R and both strays is clear, others are halved until both stray by under R/1024. Cheap:
/// points of the spine only.</item>
/// <item>Pairs left: the swept faces' slices over the two pieces (the path's parameter on a swept surface is its law's)
/// are intersected, surface with surface, and each point of an intersection found is tested to lie in both faces. One that
/// does is a crossing; an intersection that can't be computed is a doubt, said as one.</item>
/// </list>
/// </summary>
internal static class SweepCrossing
{
    // The most pairs looked at, and the most slices intersected, before the clearance is taken as unproved
    private const int MostPairs = 400_000;
    private const int MostSlices = 2_000;

    // Pieces halved down to this share of the reach
    private const double Finest = 1.0 / 1024;

    /// <summary>The error for a built sweep that crosses itself (or whose clearance couldn't be decided), or null.</summary>
    public static Diagnostic? Problem(MakePipeShell pipe, double reach, double tolerance, string advice)
    {
        LocationLaw location = pipe.Location ?? throw new ConstructionErrorException("The sweep's laws weren't prepared.");
        if (!(reach > 0))
        {
            return null;
        }

        var spine = new Spine(location);
        List<(Piece P, Piece Q)>? left = spine.Unresolved(reach, tolerance);
        if (left is null)
        {
            return Doubt("its path couldn't be shown clear of itself in the pieces allowed", advice);
        }

        if (left.Count == 0)
        {
            return null;
        }

        List<(Piece P, Piece Q)> slices = Merged(left);
        if (slices.Count > MostSlices)
        {
            return Doubt($"{slices.Count} stretches of its path come back within twice the profile's reach of each other, more than are intersected", advice);
        }

        var faces = pipe.SweptFaces();
        foreach (var (p, q) in slices)
        {
            foreach (var a in faces.Where(f => f.Path == p.Law))
            {
                foreach (var b in faces.Where(f => f.Path == q.Law))
                {
                    var found = Crossing(location, reach, a, p, b, q, tolerance);
                    if (found is { Done: false })
                    {
                        return Doubt("the intersection of two stretches of its surface that come close couldn't be computed", advice);
                    }

                    if (found.At is { } at)
                    {
                        string where = string.Create(CultureInfo.InvariantCulture, $"({at.X:G6}, {at.Y:G6}, {at.Z:G6})");
                        return Diagnostic.Error(ConstructionDiagnostics.SweepFolds,
                            $"The sweep's surface folds back on itself or crosses itself: its path comes back within twice the "
                            + $"profile's reach of itself, and the surface swept along one stretch crosses the surface swept along "
                            + $"another near {where}, so the sweep crosses itself and its volume is wrong. {advice}");
                    }
                }
            }
        }

        return null;
    }

    /// <summary>
    /// Kerf (decision 84610): the error for a built sweep one of whose rounded corners runs into another part of it, or null.
    /// <see cref="Problem"/> intersects the faces swept along the path's edges only, and <see cref="SurfaceFolds"/> samples the
    /// corners' and doesn't see a small crossing beside a face's edge: a pipe's corner that comes through the pipe's own start.
    /// Each corner's faces are intersected with the result's others, its ends among them, but for those that meet it at a vertex.
    /// </summary>
    public static Diagnostic? CornerProblem(MakePipeShell pipe, in Shape made, double tolerance, string advice)
    {
        if (pipe.CornerFaces.Count == 0)
        {
            return null;
        }

        var parts = new List<(Face Face, Box Box, HashSet<Shape> Vertices)>();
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

            parts.Add((face, box, vertices));
        }

        foreach (var corner in parts.Where(p => pipe.CornerFaces.Any(f => f.IsSame(p.Face))))
        {
            foreach (var other in parts)
            {
                if (corner.Box.IsOut(other.Box) || corner.Vertices.Overlaps(other.Vertices))
                {
                    continue;
                }

                if (Through(corner.Face, other.Face, tolerance) is { } at)
                {
                    string where = string.Create(CultureInfo.InvariantCulture, $"({at.X:G6}, {at.Y:G6}, {at.Z:G6})");
                    return Diagnostic.Error(ConstructionDiagnostics.SweepFolds,
                        $"The sweep's surface folds back on itself or crosses itself: a rounded corner of it runs into another part "
                        + $"of it near {where}, so the sweep crosses itself and its volume is wrong. {advice}");
                }
            }
        }

        return null;
    }

    // Where one face passes through the other, inside both and at an angle, or null: a touch along a line isn't a crossing
    private static Point3D? Through(Face a, Face b, double tolerance)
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
        for (int i = 1; i <= intersection.LineCount; i++)
        {
            Curve3D line = intersection.Line(i);
            double f = line.FirstParameter, l = line.LastParameter;
            if (double.IsInfinity(f) || double.IsInfinity(l))
            {
                continue;
            }

            Point3D? first = null;
            const int samples = 64;
            for (int s = 0; s <= samples; s++)
            {
                Point3D point = line.Value(f + (l - f) * s / samples);
                if (!Inside(a, sa, point, near) || !Inside(b, sb, point, near) || !AtAngle(sa, sb, point))
                {
                    continue;
                }

                if (first is { } from && from.DistanceTo(point) > near)
                {
                    return point;
                }

                first ??= point;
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

        static bool AtAngle(Surface a, Surface b, Point3D at) =>
            Normal(a, at) is not { } n || Normal(b, at) is not { } m || n.Cross(m).Magnitude > 1e-3;

        static Vector3D? Normal(Surface surface, Point3D at)
        {
            var foot = new ProjectPointOnSurface(at, surface);
            if (foot.NbPoints() == 0)
            {
                return null;
            }

            foot.LowerDistanceParameters(out double u, out double v);
            surface.D1(u, v, out _, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv);
            return normal.Magnitude > 1e-12 ? normal.Normalized() : null;
        }
    }

    private static Diagnostic Doubt(string why, string advice) =>
        Diagnostic.Error(ConstructionDiagnostics.SweepFolds,
            $"The sweep may cross itself: {why}, so it isn't kept as a success. {advice}");

    // ---- the spine's pieces ----

    /// <summary>A piece of law <see cref="Law"/> over [A, B] of its parameter, at [SA, SB] along the spine, within
    /// <see cref="Sag"/> of the chord from <see cref="Start"/> to <see cref="End"/>.</summary>
    internal readonly record struct Piece(int Law, double A, double B, double SA, double SB, Point3D Start, Point3D End, double Sag);

    private sealed class Spine
    {
        private const int Table = 64;
        private readonly LocationLaw _location;
        private readonly int _count;
        private readonly double[] _first, _last, _start, _curvature;
        private readonly double[][] _lengths;
        private readonly (double At, double Turn)[] _joins;
        private readonly double _closing;
        private readonly bool _closed;
        private readonly double _total;

        public Spine(LocationLaw location)
        {
            _location = location;
            _count = location.LawCount;
            _first = new double[_count + 1];
            _last = new double[_count + 1];
            _start = new double[_count + 2];
            _curvature = new double[_count + 1];
            _lengths = new double[_count + 1][];
            for (int k = 1; k <= _count; k++)
            {
                location.Law(k).GetDomain(out _first[k], out _last[k]);
                _curvature[k] = SweepMeasures.LargestCurvature(location.Law(k).GetCurve()!, _first[k], _last[k]);
                var table = new double[Table + 1];
                for (int i = 1; i <= Table; i++)
                {
                    table[i] = table[i - 1] + Arc(k, Node(k, i - 1), Node(k, i));
                }

                _lengths[k] = table;
                _start[k + 1] = _start[k] + table[Table];
            }

            _total = _start[_count + 1];
            _closed = location.IsClosed();
            var joins = new List<(double, double)>();
            for (int k = 1; k < _count || (_closed && k == _count); k++)
            {
                int next = k == _count ? 1 : k + 1;
                Vector3D t0 = Tangent(k, _last[k]), t1 = Tangent(next, _first[next]);
                double turn = Math.Atan2(t0.Cross(t1).Magnitude, t0.Dot(t1));
                if (k == _count)
                {
                    _closing = turn;
                }
                else
                {
                    joins.Add((_start[k + 1], turn));
                }
            }

            _joins = [.. joins];
        }

        private double Node(int k, int i) => _first[k] + (_last[k] - _first[k]) * i / Table;

        private Vector3D Tangent(int k, double t) => _location.Law(k).GetCurve()!.EvalD1(t).D1.Normalized();

        // The length of law k over [a, b]: Gauss–Legendre, eight points on four parts
        private double Arc(int k, double a, double b)
        {
            CurveAdaptorBase curve = _location.Law(k).GetCurve()!;
            double total = 0, step = (b - a) / 4;
            for (int part = 0; part < 4; part++)
            {
                double lo = a + part * step;
                for (int g = 0; g < 8; g++)
                {
                    double t = lo + 0.5 * step * (1 + MinimalTwist.Nodes[g]);
                    total += MinimalTwist.Weights[g] * 0.5 * step * curve.EvalD1(t).D1.Magnitude;
                }
            }

            return Math.Abs(total);
        }

        // The distance along the spine to parameter t of law k
        private double Along(int k, double t)
        {
            double cell = (t - _first[k]) / (_last[k] - _first[k]) * Table;
            int i = Math.Clamp((int)Math.Floor(cell), 0, Table - 1);
            return _start[k] + _lengths[k][i] + Arc(k, Node(k, i), t) * Math.Sign(t - Node(k, i) + 0.0);
        }

        public Piece Make(int k, double a, double b)
        {
            CurveAdaptorBase curve = _location.Law(k).GetCurve()!;
            double length = Arc(k, a, b) * (1 + 1e-6);
            // An arc of curvature at most κ and length ℓ strays from its chord by at most (1 − cos(κℓ/2))/κ ≤ κℓ²/8 while
            // κℓ ≤ π; past that, by at most half its length
            double turn = _curvature[k] * length;
            double sag = turn <= Math.PI ? _curvature[k] * length * length / 8 : 0.5 * length;
            return new Piece(k, a, b, Along(k, a), Along(k, b), curve.Value(a), curve.Value(b), sag);
        }

        // An upper bound on the turn of the tangent between any two points over [from, to] along the spine
        private double Turn(double from, double to)
        {
            double turn = 0;
            for (int k = 1; k <= _count; k++)
            {
                double overlap = Math.Min(to, _start[k + 1]) - Math.Max(from, _start[k]);
                if (overlap > 0)
                {
                    turn += _curvature[k] * overlap;
                }
            }

            // A join at either end of the stretch lies before or after every point of it, so isn't passed
            foreach (var (at, angle) in _joins)
            {
                if (at > from && at < to)
                {
                    turn += angle;
                }
            }

            return turn;
        }

        // Whether the spine turns by less than π between every point of p and every point of q, either way round a closed one
        private bool Near(Piece p, Piece q)
        {
            const double half = Math.PI * (1 - 1e-9);
            double from = Math.Min(p.SA, q.SA), to = Math.Max(p.SB, q.SB);
            if (Turn(from, to) < half)
            {
                return true;
            }

            if (!_closed)
            {
                return false;
            }

            // The other way round: from the later piece's start to the end, and from the start to the earlier piece's end
            (Piece early, Piece late) = p.SA <= q.SA ? (p, q) : (q, p);
            return Turn(late.SA, _total) + _closing + Turn(0, early.SB) < half;
        }

        /// <summary>The pairs of pieces, far along the spine from each other, not shown further apart than 2R; null if the
        /// pairs ran past what is looked at.</summary>
        public List<(Piece P, Piece Q)>? Unresolved(double reach, double tolerance)
        {
            double clear = 2 * reach + tolerance, finest = Finest * reach;
            var pieces = new List<Piece>();
            for (int k = 1; k <= _count; k++)
            {
                pieces.Add(Make(k, _first[k], _last[k]));
            }

            var stack = new Stack<(Piece P, Piece Q, bool Same)>();
            for (int i = 0; i < pieces.Count; i++)
            {
                stack.Push((pieces[i], pieces[i], true));
                for (int j = i + 1; j < pieces.Count; j++)
                {
                    stack.Push((pieces[i], pieces[j], false));
                }
            }

            var left = new List<(Piece, Piece)>();
            int looked = 0;
            while (stack.Count > 0)
            {
                if (++looked > MostPairs)
                {
                    return null;
                }

                var (p, q, same) = stack.Pop();
                if (Near(p, q))
                {
                    continue;
                }

                if (same)
                {
                    double mid = 0.5 * (p.A + p.B);
                    Piece l = Make(p.Law, p.A, mid), r = Make(p.Law, mid, p.B);
                    stack.Push((l, l, true));
                    stack.Push((r, r, true));
                    stack.Push((l, r, false));
                    continue;
                }

                if (Apart(p.Start, p.End, q.Start, q.End) - p.Sag - q.Sag > clear)
                {
                    continue;
                }

                if (Math.Max(p.Sag, q.Sag) <= finest)
                {
                    left.Add((p, q));
                    continue;
                }

                // The one further from its chord halved
                if (p.Sag >= q.Sag)
                {
                    double mid = 0.5 * (p.A + p.B);
                    stack.Push((Make(p.Law, p.A, mid), q, false));
                    stack.Push((Make(p.Law, mid, p.B), q, false));
                }
                else
                {
                    double mid = 0.5 * (q.A + q.B);
                    stack.Push((p, Make(q.Law, q.A, mid), false));
                    stack.Push((p, Make(q.Law, mid, q.B), false));
                }
            }

            return left;
        }
    }

    // The least distance between the segments [p0, p1] and [q0, q1]
    private static double Apart(Point3D p0, Point3D p1, Point3D q0, Point3D q1)
    {
        Vector3D d1 = new(p0, p1), d2 = new(q0, q1), r = new(q0, p0);
        double a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r);
        double s, t;
        if (a <= 1e-300 && e <= 1e-300)
        {
            return p0.DistanceTo(q0);
        }

        if (a <= 1e-300)
        {
            s = 0;
            t = Math.Clamp(f / e, 0, 1);
        }
        else
        {
            double c = d1.Dot(r);
            if (e <= 1e-300)
            {
                t = 0;
                s = Math.Clamp(-c / a, 0, 1);
            }
            else
            {
                double b = d1.Dot(d2), denominator = a * e - b * b;
                s = denominator > 0 ? Math.Clamp((b * f - c * e) / denominator, 0, 1) : 0;
                t = (b * s + f) / e;
                if (t < 0)
                {
                    t = 0;
                    s = Math.Clamp(-c / a, 0, 1);
                }
                else if (t > 1)
                {
                    t = 1;
                    s = Math.Clamp((b - c) / a, 0, 1);
                }
            }
        }

        return p0.Translated(d1 * s).DistanceTo(q0.Translated(d2 * t));
    }

    // Pairs whose pieces run on along both laws merged into longer slices, so fewer are intersected: a pair is joined to
    // another of the same laws whose pieces each meet or overlap its own, while the two slices stay apart along the spine
    private static List<(Piece P, Piece Q)> Merged(List<(Piece P, Piece Q)> pairs)
    {
        var merged = new List<(Piece P, Piece Q)>();
        foreach (var (p0, q0) in pairs)
        {
            var (p, q) = p0.SA <= q0.SA ? (p0, q0) : (q0, p0);
            bool joined = false;
            for (int i = 0; i < merged.Count && !joined; i++)
            {
                var (mp, mq) = merged[i];
                if (mp.Law != p.Law || mq.Law != q.Law || !Touch(mp, p) || !Touch(mq, q))
                {
                    continue;
                }

                Piece np = Union(mp, p), nq = Union(mq, q);
                if (np.SB < nq.SA || nq.SB < np.SA)
                {
                    merged[i] = (np, nq);
                    joined = true;
                }
            }

            if (!joined)
            {
                merged.Add((p, q));
            }
        }

        return merged;

        static bool Touch(Piece a, Piece b) => a.A <= b.B && b.A <= a.B;

        static Piece Union(Piece a, Piece b) =>
            a with { A = Math.Min(a.A, b.A), B = Math.Max(a.B, b.B), SA = Math.Min(a.SA, b.SA), SB = Math.Max(a.SB, b.SB) };
    }

    // ---- the faces' slices ----

    private readonly record struct Found(bool Done, Point3D? At);

    private static Found Crossing(LocationLaw location, double reach, (Face Face, int Path, bool PathAlongU) a, Piece p,
                                  (Face Face, int Path, bool PathAlongU) b, Piece q, double tolerance)
    {
        if (Slice(location, a, p) is not { } sa || Slice(location, b, q) is not { } sb)
        {
            return new Found(true, null);
        }

        SurfaceSurfaceIntersection intersection;
        try
        {
            intersection = new SurfaceSurfaceIntersection(sa, sb, tolerance);
        }
        catch (Exception e) when (e is not OperationCanceledException && (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e)))
        {
            return new Found(false, null);
        }

        if (!intersection.IsDone)
        {
            return new Found(false, null);
        }

        double near = Math.Max(10 * tolerance, Math.Max(Tool.Tolerance(a.Face), Tool.Tolerance(b.Face)));
        for (int i = 1; i <= intersection.LineCount; i++)
        {
            Curve3D line = intersection.Line(i);
            double f = line.FirstParameter, l = line.LastParameter;
            if (double.IsInfinity(f) || double.IsInfinity(l))
            {
                continue;
            }

            for (int s = 0; s <= 8; s++)
            {
                // A crossing is a point of both faces that sections from both stretches pass through (review 1, S1): a point
                // of the two faces' shared boundary, swept from one stretch, isn't, whatever the faces' parameters
                Point3D point = line.Value(f + (l - f) * s / 8);
                if (Inside(a.Face, sa, point, near) && Inside(b.Face, sb, point, near)
                    && Generated(location, p, point, reach, near) && Generated(location, q, point, reach, near))
                {
                    return new Found(true, point);
                }
            }
        }

        return new Found(true, null);
    }

    // The face's surface over the piece's stretch of the path (to the face's own bounds at its law's ends, where a corner's
    // surface runs on past them), or null where the face has no part there. Only a surface parametrized along the path by
    // its law's parameter, as a swept surface is, is sliced so; a plane, cylinder or other surface the sweep made exactly is
    // taken whole, to the face's bounds, and its points are told apart by the sections through them (review 1, S1)
    private static Surface? Slice(LocationLaw location, (Face Face, int Path, bool PathAlongU) face, Piece piece)
    {
        Surface? surface = Tool.Surface(face.Face);
        if (surface is null)
        {
            return null;
        }

        BrepTools.UVBounds(face.Face, out double u0, out double u1, out double v0, out double v1);
        if (!AlongPath(location, face, surface, u0, u1, v0, v1))
        {
            return new TrimmedSurface(surface, u0, u1, v0, v1);
        }

        (double lo, double hi) = face.PathAlongU ? (u0, u1) : (v0, v1);
        double a = Math.Max(lo, piece.A), b = Math.Min(hi, piece.B);
        if (!(b > a))
        {
            return null;
        }

        return face.PathAlongU ? new TrimmedSurface(surface, a, b, v0, v1) : new TrimmedSurface(surface, u0, u1, a, b);
    }

    // Whether the face's parameter along the path is its law's: at a quarter, the middle and three quarters of its range,
    // the section at that parameter of the law passes through the face's point there
    private static bool AlongPath(LocationLaw location, (Face Face, int Path, bool PathAlongU) face, Surface surface,
                                  double u0, double u1, double v0, double v1)
    {
        SurfaceLocationLaw law = location.Law(face.Path);
        law.GetDomain(out double first, out double last);
        double size = Math.Max(1e-9, (last - first) * 1e-7);
        foreach (double k in (double[])[0.25, 0.5, 0.75])
        {
            double w = face.PathAlongU ? u0 + k * (u1 - u0) : v0 + k * (v1 - v0);
            if (w < first - size || w > last + size)
            {
                return false;
            }

            Point3D x = face.PathAlongU ? surface.Value(w, 0.5 * (v0 + v1)) : surface.Value(0.5 * (u0 + u1), w);
            (Point3D at, Vector3D normal) = SectionPlane(law, Math.Clamp(w, first, last));
            if (Math.Abs(new Vector3D(at, x).Dot(normal)) > 1e-6 * Math.Max(1, at.DistanceTo(x)))
            {
                return false;
            }
        }

        return true;
    }

    // The plane of the section at w of the law: through the path's point, square to the frame's third axis
    private static (Point3D At, Vector3D Normal) SectionPlane(SurfaceLocationLaw law, double w)
    {
        Matrix3x3 m = new();
        Vector3D v = new();
        law.D0(w, ref m, ref v);
        return (new Point3D(v.X, v.Y, v.Z), new Vector3D(m.Column(3)).Normalized());
    }

    // Whether a section of the piece's stretch passes through the point, within the reach of the path: a root, over the
    // stretch, of the point's height above the section's plane, found by 64 samples and bisection
    private static bool Generated(LocationLaw location, Piece piece, Point3D point, double reach, double near)
    {
        SurfaceLocationLaw law = location.Law(piece.Law);
        law.GetDomain(out double first, out double last);
        double a = Math.Max(first, piece.A), b = Math.Min(last, piece.B);
        if (!(b >= a))
        {
            return false;
        }

        const int samples = 64;
        double previous = double.NaN, previousW = a;
        for (int i = 0; i <= samples; i++)
        {
            double w = a + (b - a) * i / samples;
            (Point3D at, Vector3D normal) = SectionPlane(law, w);
            double height = new Vector3D(at, point).Dot(normal);
            if (Math.Abs(height) <= near && at.DistanceTo(point) <= reach + near)
            {
                return true;
            }

            if (i > 0 && Math.Sign(height) != Math.Sign(previous))
            {
                double lo = previousW, hi = w, flo = previous;
                for (int k = 0; k < 60 && hi - lo > 1e-15 * Math.Max(1, Math.Abs(hi)); k++)
                {
                    double mid = 0.5 * (lo + hi);
                    (Point3D am, Vector3D nm) = SectionPlane(law, mid);
                    double fm = new Vector3D(am, point).Dot(nm);
                    if (Math.Sign(fm) == Math.Sign(flo))
                    {
                        (lo, flo) = (mid, fm);
                    }
                    else
                    {
                        hi = mid;
                    }
                }

                (Point3D root, _) = SectionPlane(law, 0.5 * (lo + hi));
                if (root.DistanceTo(point) <= reach + near)
                {
                    return true;
                }
            }

            (previous, previousW) = (height, w);
        }

        return false;
    }

    // Whether the point lies on the slice, within `near`, at a place inside the face (or on its boundary)
    private static bool Inside(Face face, Surface slice, Point3D point, double near)
    {
        var projection = new ProjectPointOnSurface(point, slice);
        if (projection.NbPoints() == 0 || projection.LowerDistance() > near)
        {
            return false;
        }

        projection.LowerDistanceParameters(out double u, out double v);
        var classifier = new FaceClassifier();
        classifier.Perform(face, new Point2D(u, v), near);
        return classifier.State() is Containment.In or Containment.On;
    }
}
