// The controlled loft's referee (decision 2717), from spike/loft-control: any loft's solid measured against its sections
// and what was asked of it by its faces alone, knowing nothing of how it was made, so today's loft and the controlled one
// are measured alike. How far the surface strays from each section, the twist between sections, where each connector's
// iso-curve lands, the angle at each end condition, and a grid self-intersection check. It assumes planar sections.
using System.Globalization;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Referee;

using Kerf.Modeling;

/// <summary>A plain vector for the spike's arithmetic, converted to the kernel's types only where they're needed.</summary>
internal readonly record struct V3(double X, double Y, double Z)
{
    public static V3 Zero => new(0, 0, 0);
    public static V3 Of(Point3D p) => new(p.X, p.Y, p.Z);
    public static V3 Of(Vector3D v) => new(v.X, v.Y, v.Z);
    public static V3 Of(Direction3D d) => new(d.X, d.Y, d.Z);
    public Point3D ToPoint() => new(X, Y, Z);
    public Vector3D ToVector() => new(X, Y, Z);
    public static V3 operator +(V3 a, V3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static V3 operator -(V3 a, V3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static V3 operator -(V3 a) => new(-a.X, -a.Y, -a.Z);
    public static V3 operator *(double s, V3 a) => new(s * a.X, s * a.Y, s * a.Z);
    public static V3 operator *(V3 a, double s) => new(s * a.X, s * a.Y, s * a.Z);
    public static V3 operator /(V3 a, double s) => new(a.X / s, a.Y / s, a.Z / s);
    public double Dot(V3 b) => X * b.X + Y * b.Y + Z * b.Z;
    public V3 Cross(V3 b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
    public double Length => Math.Sqrt(X * X + Y * Y + Z * Z);
    public V3 Unit => this / Length;
    /// <summary>The angle to another vector, accurate near 0 and π (atan2 of the cross and dot products).</summary>
    public double AngleTo(V3 b) => Math.Atan2(Cross(b).Length, Dot(b));
}

/// <summary>A loft refused, with a code: wrong is loud.</summary>
internal sealed class LoftFailure(string code, string message) : Exception(message)
{
    public string Code { get; } = code;
}

internal abstract record EndCondition
{
    internal sealed record Free : EndCondition;
    internal sealed record Normal(double Weight = 1) : EndCondition;
    internal sealed record TangentTo(IReadOnlyList<Face> Faces, double Weight = 1) : EndCondition;
}

/// <summary>How points are paired within a stretch between connectors.</summary>
internal enum Pairing
{
    /// <summary>By the fraction of the stretch's length: equal fractions of arc length are paired.</summary>
    ArcLength,
    /// <summary>By the fraction of the stretch's parameter: each edge counts its own parameter range.</summary>
    Parameter,
}

/// <summary>One edge of a section, in the direction the loft runs round it, with its arc length tabulated.</summary>
internal sealed class Piece
{
    private const int Cells = 32;
    private static readonly double[] GaussX = [-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498, 0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
    private static readonly double[] GaussW = [0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620, 0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];

    public Edge Edge { get; }
    public EdgeCurve Curve { get; }
    /// <summary>The parameter where the loft enters the edge, and where it leaves (smaller than T0 for an edge run backwards).</summary>
    public double T0 { get; }
    public double T1 { get; }
    public double ArcLength { get; }
    public double ParamLength => Math.Abs(T1 - T0);
    private readonly double[] _arc = new double[Cells + 1];

    public Piece(Edge edge, EdgeCurve curve, double t0, double t1)
    {
        (Edge, Curve, T0, T1) = (edge, curve, t0, t1);
        for (int c = 0; c < Cells; c++)
            _arc[c + 1] = _arc[c] + Integrate(T(c / (double)Cells), T((c + 1) / (double)Cells));
        ArcLength = _arc[Cells];
    }

    public Piece Reversed() => new(Edge, Curve, T1, T0);

    private double T(double fraction) => T0 + (T1 - T0) * fraction;

    private double Speed(double t) => V3.Of(Curve.Derivative(t, 1)).Length;

    private double Integrate(double a, double b)
    {
        double sum = 0, half = (b - a) / 2, mid = (a + b) / 2;
        for (int i = 0; i < GaussX.Length; i++)
            sum += GaussW[i] * Speed(mid + half * GaussX[i]);
        return Math.Abs(sum * half);
    }

    public V3 At(double t) => V3.Of(Curve.Evaluate(t));

    /// <summary>The unit tangent in the loft's direction round the section.</summary>
    public V3 Tangent(double t) => V3.Of(Curve.Derivative(t, 1)).Unit * Math.Sign(T1 - T0);

    /// <summary>The curve's parameter a given arc length from where the loft enters the edge.</summary>
    public double TAtArc(double arc)
    {
        if (arc <= 0) return T0;
        if (arc >= ArcLength) return T1;
        int lo = 0, hi = Cells;
        while (hi - lo > 1)
        {
            var mid = (lo + hi) / 2;
            if (_arc[mid] <= arc) lo = mid; else hi = mid;
        }
        // Newton within the cell, from a linear guess: the speed is smooth there, so it converges in a few steps
        var (ta, tb) = (T(lo / (double)Cells), T(hi / (double)Cells));
        var t = ta + (tb - ta) * (arc - _arc[lo]) / (_arc[hi] - _arc[lo]);
        for (int i = 0; i < 20; i++)
        {
            var f = _arc[lo] + Integrate(ta, t) - arc;
            var step = f / Speed(t) * Math.Sign(T1 - T0);
            t -= step;
            if (Math.Abs(step) < 1e-15 * Math.Max(1, Math.Abs(t)))
                break;
        }
        return t;
    }

    public double ArcAtT(double t)
    {
        var fraction = (t - T0) / (T1 - T0);
        var cell = Math.Clamp((int)Math.Floor(fraction * Cells), 0, Cells - 1);
        return _arc[cell] + Integrate(T(cell / (double)Cells), t);
    }
}

/// <summary>
/// A closed section: its edges in order, run so the loft goes round it anticlockwise about the loft's direction, with a
/// coordinate along it (arc length or parameter) and the fraction of that coordinate from its seam.
/// </summary>
internal sealed class SectionCurve
{
    public IReadOnlyList<Piece> Pieces { get; private set; }
    /// <summary>The vertices in the wire's own order, as a caller names them by index.</summary>
    public IReadOnlyList<V3> NativeVertices { get; }
    public V3 Centroid { get; }
    public V3 Normal { get; private set; }
    public bool Planar { get; }
    public double Flatness { get; }
    public double Size { get; }
    public Wire Wire { get; }
    public bool Reversed { get; private set; }
    /// <summary>Where the seam is, as a coordinate from the first piece's start.</summary>
    public double Seam { get; set; }

    public SectionCurve(Wire wire)
    {
        Wire = wire;
        var edges = wire.OrderEdges().ToList();
        if (edges.Count == 0)
            throw new LoftFailure("loft-section-empty", "a section has no edges");
        // Chain the edges by their ends, so each runs on from the last whatever its orientation says
        var pieces = new List<Piece>();
        foreach (var edge in edges)
        {
            var curve = edge.ToCurve();
            var (a, b) = (curve.Range.Minimum, curve.Range.Maximum);
            var piece = new Piece(edge, curve, a, b);
            pieces.Add(piece);
        }
        for (int i = 0; i < pieces.Count; i++)
        {
            var next = pieces[(i + 1) % pieces.Count];
            var here = pieces[i];
            var end = here.At(here.T1);
            var gapForward = Math.Min((next.At(next.T0) - end).Length, (next.At(next.T1) - end).Length);
            var start = here.At(here.T0);
            var gapBackward = Math.Min((next.At(next.T0) - start).Length, (next.At(next.T1) - start).Length);
            if (i == 0 && pieces.Count > 1 && gapBackward < gapForward)
                pieces[0] = here = here.Reversed();
            if (i + 1 < pieces.Count)
            {
                end = here.At(here.T1);
                if ((next.At(next.T1) - end).Length < (next.At(next.T0) - end).Length)
                    pieces[i + 1] = next.Reversed();
            }
        }
        for (int i = 0; i < pieces.Count; i++)
        {
            var gap = (pieces[(i + 1) % pieces.Count].At(pieces[(i + 1) % pieces.Count].T0) - pieces[i].At(pieces[i].T1)).Length;
            if (gap > 1e-6)
                throw new LoftFailure("loft-section-open", $"a section isn't closed: a gap of {gap:G3} after its edge {i}");
        }
        Pieces = pieces;
        NativeVertices = [.. pieces.Select(p => p.At(p.T0))];

        // The centroid of the curve (by arc length), and Newell's normal of a dense polygon round it
        var samples = Sample(256);
        Centroid = samples.Aggregate(V3.Zero, (s, p) => s + p) / samples.Count;
        var newell = V3.Zero;
        for (int i = 0; i < samples.Count; i++)
            newell += (samples[i] - Centroid).Cross(samples[(i + 1) % samples.Count] - Centroid);
        Normal = newell.Unit;
        Size = samples.Max(p => (p - Centroid).Length);
        Flatness = samples.Max(p => Math.Abs((p - Centroid).Dot(Normal)));
        Planar = Flatness <= 1e-7 * Math.Max(1, Size);
    }

    public double Length(Pairing mode) => Pieces.Sum(p => mode == Pairing.ArcLength ? p.ArcLength : p.ParamLength);

    private List<V3> Sample(int perPiece)
    {
        var list = new List<V3>();
        foreach (var p in Pieces)
            for (int k = 0; k < perPiece; k++)
                list.Add(p.At(p.TAtArc(p.ArcLength * k / perPiece)));
        return list;
    }

    /// <summary>Run the other way round, so the loft turns anticlockwise about its direction here.</summary>
    public void Orient(V3 direction)
    {
        if (Normal.Dot(direction) >= 0)
            return;
        Pieces = [.. Pieces.Reverse().Select(p => p.Reversed())];
        Normal = -Normal;
        Reversed = true;
    }

    /// <summary>The piece and its parameter at a coordinate from the first piece's start.</summary>
    public (int Piece, double T) Locate(double coord, Pairing mode)
    {
        var total = Length(mode);
        coord = ((coord % total) + total) % total;
        for (int i = 0; i < Pieces.Count; i++)
        {
            var p = Pieces[i];
            var len = mode == Pairing.ArcLength ? p.ArcLength : p.ParamLength;
            if (coord <= len || i == Pieces.Count - 1)
                return (i, mode == Pairing.ArcLength ? p.TAtArc(Math.Min(coord, len)) : p.T0 + Math.Sign(p.T1 - p.T0) * Math.Min(coord, len));
            coord -= len;
        }
        throw new InvalidOperationException("unreachable");
    }

    /// <summary>The coordinate of the start of each piece: its vertices, in the loft's order.</summary>
    public double[] VertexCoords(Pairing mode)
    {
        var list = new double[Pieces.Count];
        double c = 0;
        for (int i = 0; i < Pieces.Count; i++)
        {
            list[i] = c;
            c += mode == Pairing.ArcLength ? Pieces[i].ArcLength : Pieces[i].ParamLength;
        }
        return list;
    }

    /// <summary>Whether the section turns sharply at the start of each piece (a corner, not a smooth join).</summary>
    public bool[] Corners()
    {
        var corners = new bool[Pieces.Count];
        for (int i = 0; i < Pieces.Count; i++)
        {
            var prev = Pieces[(i + Pieces.Count - 1) % Pieces.Count];
            var here = Pieces[i];
            corners[i] = prev.Tangent(prev.T1).AngleTo(here.Tangent(here.T0)) > 1e-6;
        }
        return corners;
    }

    /// <summary>A seam-relative fraction (0 to 1) to the coordinate from the first piece's start.</summary>
    public double CoordOf(double fraction, Pairing mode) => Seam + fraction * Length(mode);

    public double FractionOf(double coord, Pairing mode)
    {
        var total = Length(mode);
        var f = (coord - Seam) / total;
        f -= Math.Floor(f);
        return f;
    }

    public V3 AtFraction(double fraction, Pairing mode)
    {
        var (i, t) = Locate(CoordOf(fraction, mode), mode);
        return Pieces[i].At(t);
    }

    /// <summary>The coordinate of the nearest point of the section to p, and how far p is from it.</summary>
    public (double Coord, double Distance) Project(V3 p, Pairing mode)
    {
        double bestD = double.PositiveInfinity, bestT = 0;
        int bestI = 0;
        for (int i = 0; i < Pieces.Count; i++)
        {
            var pc = Pieces[i];
            const int n = 256;
            for (int k = 0; k <= n; k++)
            {
                var t = pc.T0 + (pc.T1 - pc.T0) * k / n;
                var d = (pc.At(t) - p).Length;
                if (d < bestD) (bestD, bestT, bestI) = (d, t, i);
            }
        }
        // Refine by Newton on the squared distance's derivative, kept within the edge
        var piece = Pieces[bestI];
        var (lo, hi) = (Math.Min(piece.T0, piece.T1), Math.Max(piece.T0, piece.T1));
        var tt = bestT;
        for (int it = 0; it < 30; it++)
        {
            var c = piece.Curve.Derivatives(tt, 2);
            var d = V3.Of(c.Point) - p;
            var d1 = V3.Of(c.FirstDerivative);
            var d2 = V3.Of(c.SecondDerivative);
            var f = d.Dot(d1);
            var g = d1.Dot(d1) + d.Dot(d2);
            if (g <= 0) break;
            var next = Math.Clamp(tt - f / g, lo, hi);
            if (Math.Abs(next - tt) < 1e-15 * Math.Max(1, Math.Abs(tt))) { tt = next; break; }
            tt = next;
        }
        var dist = (piece.At(tt) - p).Length;
        double before = 0;
        for (int i = 0; i < bestI; i++)
            before += mode == Pairing.ArcLength ? Pieces[i].ArcLength : Pieces[i].ParamLength;
        var local = mode == Pairing.ArcLength ? piece.ArcAtT(tt) : Math.Abs(tt - piece.T0);
        return (before + local, dist);
    }
}

/// <summary>A surface patch to measure: its derivatives and its parameter box.</summary>
internal sealed record Patch(Func<double, double, SurfaceDerivatives> Eval, Interval U, Interval V);

/// <summary>A pair of sections' pairing: the mean twist about the loft's way between them, and its least and largest.</summary>
internal sealed record Twist(int From, int To, double Mean, double Least, double Most, int Points);

internal sealed record LoftFigures
{
    public required double[] SectionDeviation { get; init; }
    public required double[] EndAngle { get; init; }
    public required IReadOnlyList<Twist> Twists { get; init; }
    public required double[] ConnectorMiss { get; init; }
    public required string? SelfIntersection { get; init; }
    public required bool Valid { get; init; }
    public required double Volume { get; init; }
    public required int Faces { get; init; }
    public required int LateralFaces { get; init; }
    public required int FacesWithoutIsos { get; init; }
}

/// <summary>
/// The referee: any loft's solid, measured against its sections and what was asked of it, by its faces alone. It knows
/// nothing of how the solid was made, so today's loft and the spike's are measured alike.
/// - How far the surface strays from each section, both ways: where each iso-curve across the sections crosses the
///   section's plane, to the section; and points of the section to the lateral faces.
/// - The pairing: the iso-curves across the sections are what joins a point of one section to one of the next; the twist
///   is the turn of that join about the loft's way, and a connector's miss is where its iso-curve lands from where it should.
/// - At a section with a condition: the angle between the surface and what was asked (the surface's tangent plane holding
///   the section's normal, or the face's tangent plane).
/// - Self-intersection: a grid of each face, its segments tested against every other face's triangles, and the surface's
///   derivatives checked for a fold or a pinch.
/// </summary>
internal static class LoftMeasure
{
    private const int Along = 40;

    public static LoftFigures Measure(Solid solid, IReadOnlyList<Wire> wires, bool closed, IReadOnlyDictionary<int, EndCondition> conditions,
                                      IReadOnlyList<(int Section, Point3D From, Point3D To)> connectors)
    {
        var k = wires.Count;
        var secs = wires.Select(w => new SectionCurve(w)).ToList();
        for (int i = 0; i < k; i++)
        {
            var d = closed ? secs[(i + 1) % k].Centroid - secs[(i + k - 1) % k].Centroid
                : i == 0 ? secs[1].Centroid - secs[0].Centroid : i == k - 1 ? secs[k - 1].Centroid - secs[k - 2].Centroid
                : secs[i + 1].Centroid - secs[i - 1].Centroid;
            secs[i].Orient(d);
        }
        double Signed(int s, V3 p) => (p - secs[s].Centroid).Dot(secs[s].Normal);

        var all = solid.Faces().ToList();
        var lateral = new List<Face>();
        foreach (var f in all)
        {
            var fs = f.ToSurface().Value;
            if (!closed && fs.TryGetPlane(out var plane))
            {
                var n = V3.Of(plane.Axis.Direction);
                var o = V3.Of(plane.Origin);
                bool IsCap(int s) => Math.Abs(Math.Abs(n.Dot(secs[s].Normal)) - 1) < 1e-9 && Math.Abs(Signed(s, o)) < 1e-6 * Math.Max(1, secs[s].Size);
                if (IsCap(0) || IsCap(k - 1))
                    continue;
            }
            lateral.Add(f);
        }
        var lateralShape = Compound.Create(lateral.Select(f => (Shape)f));

        // Each lateral face's isos across the sections: which parameter runs across, found from its ends lying on sections
        var crossings = new List<(int Face, int Along, int Section, double C, V3 Point, V3 SurfaceNormal)>();
        int withoutIsos = 0;
        for (int fi = 0; fi < lateral.Count; fi++)
        {
            var face = lateral[fi];
            var fs = face.ToSurface().Value;
            var (ub, vb) = face.UVBounds().Value;
            bool acrossV = OnSections(fs, ub, vb, true, secs), acrossU = !acrossV && OnSections(fs, ub, vb, false, secs);
            if (!acrossV && !acrossU)
            {
                withoutIsos++;
                continue;
            }
            var (alongB, acrossB) = acrossV ? (ub, vb) : (vb, ub);
            V3 Eval(double a, double c) => V3.Of(acrossV ? fs.Evaluate(a, c) : fs.Evaluate(c, a));
            for (int ai = 0; ai <= Along; ai++)
            {
                var a = alongB.Minimum + alongB.Length * ai / Along;
                for (int s = 0; s < k; s++)
                {
                    const int steps = 200;
                    double bestC = double.NaN, bestD = double.PositiveInfinity;
                    var prevC = acrossB.Minimum;
                    var prev = Signed(s, Eval(a, prevC));
                    for (int st = 0; st <= steps; st++)
                    {
                        var c = acrossB.Minimum + acrossB.Length * st / steps;
                        var val = Signed(s, Eval(a, c));
                        double? root = null;
                        if (Math.Abs(val) < 1e-12 * Math.Max(1, secs[s].Size))
                            root = c;
                        else if (st > 0 && Math.Sign(val) != Math.Sign(prev) && Math.Abs(prev) >= 1e-12 * Math.Max(1, secs[s].Size))
                        {
                            double lo = prevC, hi = c, flo = prev;
                            for (int it = 0; it < 80; it++)
                            {
                                var mid = (lo + hi) / 2;
                                var fm = Signed(s, Eval(a, mid));
                                if (Math.Sign(fm) == Math.Sign(flo)) (lo, flo) = (mid, fm); else hi = mid;
                            }
                            root = (lo + hi) / 2;
                        }
                        if (root is { } r)
                        {
                            var p = Eval(a, r);
                            var dist = (p - secs[s].Centroid).Length;
                            if (dist < bestD) (bestD, bestC) = (dist, r);
                        }
                        (prev, prevC) = (val, c);
                    }
                    // Only a crossing near the section counts (a ring crosses each section's plane twice)
                    if (double.IsNaN(bestC) || bestD > 2 * secs[s].Size)
                        continue;
                    var pt = Eval(a, bestC);
                    var normal = acrossV ? V3.Of(fs.Normal(a, bestC)) : V3.Of(fs.Normal(bestC, a));
                    crossings.Add((fi, ai, s, bestC, pt, normal));
                }
            }
        }

        // How far from each section: crossings to the section, and the section's points to the lateral faces
        var deviation = new double[k];
        for (int s = 0; s < k; s++)
        {
            var shape = (Shape)wires[s];
            foreach (var c in crossings.Where(c => c.Section == s))
                deviation[s] = Math.Max(deviation[s], shape.DistanceTo(c.Point.ToPoint()));
            foreach (var piece in secs[s].Pieces)
                for (int i = 0; i <= 100; i++)
                    deviation[s] = Math.Max(deviation[s], lateralShape.DistanceTo(piece.At(piece.TAtArc(piece.ArcLength * i / 100)).ToPoint()));
        }

        // Twist between sections met one after another along each iso
        var twistSets = new Dictionary<(int, int), List<double>>();
        foreach (var group in crossings.GroupBy(c => (c.Face, c.Along)))
        {
            var seq = group.OrderBy(c => c.C).ToList();
            for (int i = 0; i + 1 < seq.Count; i++)
            {
                var (x, y) = (seq[i], seq[i + 1]);
                // Pairs run section to next; an iso running backwards is read the other way
                if (!(y.Section == x.Section + 1 || (closed && x.Section == k - 1 && y.Section == 0)))
                {
                    if (x.Section == y.Section + 1 || (closed && y.Section == k - 1 && x.Section == 0))
                        (x, y) = (y, x);
                    else
                        continue;
                }
                var axis = (secs[x.Section].Normal + secs[y.Section].Normal).Unit;
                var a = x.Point - secs[x.Section].Centroid;
                var b = y.Point - secs[y.Section].Centroid;
                a -= axis * a.Dot(axis);
                b -= axis * b.Dot(axis);
                var angle = Math.Atan2(a.Cross(b).Dot(axis), a.Dot(b)) * 180 / Math.PI;
                var key = (x.Section, y.Section);
                if (!twistSets.TryGetValue(key, out var list))
                    twistSets[key] = list = [];
                list.Add(angle);
            }
        }
        var twists = twistSets.OrderBy(t => t.Key.Item1).Select(t => new Twist(t.Key.Item1, t.Key.Item2, t.Value.Average(), t.Value.Min(), t.Value.Max(), t.Value.Count)).ToList();

        // Each connector: the iso through its start, followed to the next section, against where it should land
        var misses = new double[connectors.Count];
        for (int ci = 0; ci < connectors.Count; ci++)
        {
            var (s, from, to) = connectors[ci];
            var next = (s + 1) % k;
            double bestGap = double.PositiveInfinity;
            V3? landed = null;
            foreach (var face in lateral)
            {
                var (uv, gap) = face.ParametersOf(from);
                if (gap >= bestGap)
                    continue;
                var fs = face.ToSurface().Value;
                var (ub, vb) = face.UVBounds().Value;
                bool acrossV = OnSections(fs, ub, vb, true, secs), acrossU = !acrossV && OnSections(fs, ub, vb, false, secs);
                if (!acrossV && !acrossU)
                    continue;
                var a = acrossV ? uv.X : uv.Y;
                var acrossB = acrossV ? vb : ub;
                V3 Eval(double c) => V3.Of(acrossV ? fs.Evaluate(a, c) : fs.Evaluate(c, a));
                V3? found = null;
                double bestD = double.PositiveInfinity;
                var prev = Signed(next, Eval(acrossB.Minimum));
                var prevC = acrossB.Minimum;
                for (int st = 0; st <= 400; st++)
                {
                    var c = acrossB.Minimum + acrossB.Length * st / 400;
                    var val = Signed(next, Eval(c));
                    double? root = Math.Abs(val) < 1e-12 ? c : null;
                    if (root is null && st > 0 && Math.Sign(val) != Math.Sign(prev))
                    {
                        double lo = prevC, hi = c, flo = prev;
                        for (int it = 0; it < 80; it++)
                        {
                            var mid = (lo + hi) / 2;
                            var fm = Signed(next, Eval(mid));
                            if (Math.Sign(fm) == Math.Sign(flo)) (lo, flo) = (mid, fm); else hi = mid;
                        }
                        root = (lo + hi) / 2;
                    }
                    if (root is { } r && (Eval(r) - secs[next].Centroid).Length < bestD)
                        (bestD, found) = ((Eval(r) - secs[next].Centroid).Length, Eval(r));
                    (prev, prevC) = (val, c);
                }
                if (found is not null)
                    (bestGap, landed) = (gap, found);
            }
            misses[ci] = landed is { } l ? (l - V3.Of(to)).Length : double.NaN;
        }

        // The angle at each section with a condition
        var endAngle = Enumerable.Repeat(double.NaN, k).ToArray();
        foreach (var (s, condition) in conditions)
        {
            if (condition is EndCondition.Free)
                continue;
            double most = 0;
            foreach (var c in crossings.Where(c => c.Section == s))
            {
                double angle;
                if (condition is EndCondition.Normal)
                    angle = Math.Asin(Math.Min(1, Math.Abs(c.SurfaceNormal.Dot(secs[s].Normal))));
                else
                {
                    // Against each face that holds the point (two at a section's corner), the nearest in angle
                    var faces = ((EndCondition.TangentTo)condition).Faces;
                    angle = double.PositiveInfinity;
                    foreach (var f in faces)
                    {
                        var (uv, gap) = f.ParametersOf(c.Point.ToPoint());
                        if (gap > 1e-6 * Math.Max(1, secs[s].Size))
                            continue;
                        var fn = V3.Of(f.ToSurface().Value.Normal(uv.X, uv.Y));
                        angle = Math.Min(angle, Math.Atan2(c.SurfaceNormal.Cross(fn).Length, Math.Abs(c.SurfaceNormal.Dot(fn))));
                    }
                }
                most = Math.Max(most, angle);
            }
            endAngle[s] = most * 180 / Math.PI;
        }

        var patches = lateral.Select(f =>
        {
            var fs = f.ToSurface().Value;
            var (ub, vb) = f.UVBounds().Value;
            return new Patch((u, v) => fs.Derivatives(u, v, 1), ub, vb);
        }).ToList();
        return new LoftFigures
        {
            SectionDeviation = deviation, EndAngle = endAngle, Twists = twists, ConnectorMiss = misses,
            SelfIntersection = SelfIntersection(patches), Valid = solid.IsValid, Volume = solid.Volume, Faces = all.Count,
            LateralFaces = lateral.Count, FacesWithoutIsos = withoutIsos,
        };
    }

    /// <summary>Whether the face's two ends in one parameter each lie in a section's plane (so that parameter runs across).</summary>
    private static bool OnSections(FaceSurface fs, Interval ub, Interval vb, bool acrossV, List<SectionCurve> secs)
    {
        foreach (var end in acrossV ? new[] { vb.Minimum, vb.Maximum } : [ub.Minimum, ub.Maximum])
        {
            var pts = Enumerable.Range(0, 9).Select(i =>
            {
                var a = acrossV ? ub.Minimum + ub.Length * i / 8 : vb.Minimum + vb.Length * i / 8;
                return V3.Of(acrossV ? fs.Evaluate(a, end) : fs.Evaluate(end, a));
            }).ToList();
            // An end iso is a section's when all its points lie in that section's plane (a straight edge has no plane of its own)
            if (!secs.Any(s => pts.Max(p => Math.Abs((p - s.Centroid).Dot(s.Normal))) < 1e-6 * Math.Max(1, s.Size)))
                return false;
        }
        return true;
    }

    public static string? SelfIntersection(IReadOnlyList<(Surface Surface, Interval U, Interval V)> surfaces, bool closed) =>
        SelfIntersection([.. surfaces.Select(s => new Patch((u, v) => s.Surface.Derivatives(u, v, 1), s.U, s.V))]);

    /// <summary>
    /// A grid of 33 by 33 points on each patch; each grid segment is tested against the triangles of every other part of the
    /// surface (not those sharing its grid points), and a crossing strictly inside both is a self-intersection. The
    /// derivatives are checked too: a point where they're parallel or vanish is a pinch, and neighbouring normals more than a
    /// right angle apart, a fold.
    /// </summary>
    public static string? SelfIntersection(IReadOnlyList<Patch> patches)
    {
        const int g = 33;
        var pts = new V3[patches.Count][,];
        double scale = 0;
        for (int f = 0; f < patches.Count; f++)
        {
            var (eval, ub, vb) = (patches[f].Eval, patches[f].U, patches[f].V);
            pts[f] = new V3[g, g];
            var normals = new V3[g, g];
            for (int i = 0; i < g; i++)
                for (int j = 0; j < g; j++)
                {
                    var d = eval(ub.Minimum + ub.Length * i / (g - 1), vb.Minimum + vb.Length * j / (g - 1));
                    pts[f][i, j] = V3.Of(d.Point);
                    var (du, dv) = (V3.Of(d.DerivativeU), V3.Of(d.DerivativeV));
                    var cross = du.Cross(dv);
                    if (cross.Length <= 1e-9 * Math.Max(du.Length * dv.Length, 1e-300) || du.Length < 1e-12 || dv.Length < 1e-12)
                        return string.Create(CultureInfo.InvariantCulture, $"a pinch: face {f}'s surface is degenerate at ({i}/{g - 1}, {j}/{g - 1})");
                    normals[i, j] = cross.Unit;
                }
            for (int i = 0; i < g; i++)
                for (int j = 0; j < g; j++)
                {
                    if (i + 1 < g && normals[i, j].Dot(normals[i + 1, j]) < 0)
                        return $"a fold: face {f}'s normal turns over between grid points ({i}, {j}) and ({i + 1}, {j})";
                    if (j + 1 < g && normals[i, j].Dot(normals[i, j + 1]) < 0)
                        return $"a fold: face {f}'s normal turns over between grid points ({i}, {j}) and ({i}, {j + 1})";
                }
            for (int i = 0; i + 1 < g; i++)
                for (int j = 0; j + 1 < g; j++)
                    scale = Math.Max(scale, Math.Max((pts[f][i + 1, j] - pts[f][i, j]).Length, (pts[f][i, j + 1] - pts[f][i, j]).Length));
        }

        // Triangles into a spatial hash of cells the size of the longest segment
        var cell = scale;
        var hash = new Dictionary<(long, long, long), List<(int F, int I, int J, V3 A, V3 B, V3 C)>>();
        (long, long, long) Key(V3 p) => ((long)Math.Floor(p.X / cell), (long)Math.Floor(p.Y / cell), (long)Math.Floor(p.Z / cell));
        for (int f = 0; f < patches.Count; f++)
            for (int i = 0; i + 1 < g; i++)
                for (int j = 0; j + 1 < g; j++)
                {
                    var (p00, p10, p01, p11) = (pts[f][i, j], pts[f][i + 1, j], pts[f][i, j + 1], pts[f][i + 1, j + 1]);
                    foreach (var (a, b, c) in new[] { (p00, p10, p11), (p00, p11, p01) })
                    {
                        var (lo, hi) = (Key(new V3(Math.Min(a.X, Math.Min(b.X, c.X)), Math.Min(a.Y, Math.Min(b.Y, c.Y)), Math.Min(a.Z, Math.Min(b.Z, c.Z)))),
                                        Key(new V3(Math.Max(a.X, Math.Max(b.X, c.X)), Math.Max(a.Y, Math.Max(b.Y, c.Y)), Math.Max(a.Z, Math.Max(b.Z, c.Z)))));
                        for (var x = lo.Item1; x <= hi.Item1; x++)
                            for (var y = lo.Item2; y <= hi.Item2; y++)
                                for (var z = lo.Item3; z <= hi.Item3; z++)
                                {
                                    if (!hash.TryGetValue((x, y, z), out var list))
                                        hash[(x, y, z)] = list = [];
                                    list.Add((f, i, j, a, b, c));
                                }
                    }
                }
        for (int f = 0; f < patches.Count; f++)
            for (int i = 0; i < g; i++)
                for (int j = 0; j < g; j++)
                    foreach (var (i1, j1) in new[] { (i + 1, j), (i, j + 1) })
                    {
                        if (i1 >= g || j1 >= g)
                            continue;
                        var (p, q) = (pts[f][i, j], pts[f][i1, j1]);
                        var seen = new HashSet<(int, int, int, V3)>();
                        var (lo, hi) = (Key(new V3(Math.Min(p.X, q.X), Math.Min(p.Y, q.Y), Math.Min(p.Z, q.Z))), Key(new V3(Math.Max(p.X, q.X), Math.Max(p.Y, q.Y), Math.Max(p.Z, q.Z))));
                        for (var x = lo.Item1; x <= hi.Item1; x++)
                            for (var y = lo.Item2; y <= hi.Item2; y++)
                                for (var z = lo.Item3; z <= hi.Item3; z++)
                                {
                                    if (!hash.TryGetValue((x, y, z), out var list))
                                        continue;
                                    foreach (var t in list)
                                    {
                                        // Not the segment's own neighbourhood: a quad touching either end
                                        if (t.F == f && t.I >= Math.Min(i, i1) - 1 && t.I <= Math.Max(i, i1) && t.J >= Math.Min(j, j1) - 1 && t.J <= Math.Max(j, j1))
                                            continue;
                                        if (!seen.Add((t.F, t.I, t.J, t.A)))
                                            continue;
                                        if (Crosses(p, q, t.A, t.B, t.C, out var s))
                                            return string.Create(CultureInfo.InvariantCulture,
                                                $"face {f}'s grid segment at ({i}, {j}) crosses face {t.F}'s triangle at ({t.I}, {t.J}), {s:F3} along it, at ({(p + s * (q - p)).X:F3}, {(p + s * (q - p)).Y:F3}, {(p + s * (q - p)).Z:F3})");
                                    }
                                }
                    }
        return null;
    }

    /// <summary>Möller–Trumbore, counting a crossing only strictly inside the triangle and well inside the segment.</summary>
    private static bool Crosses(V3 p, V3 q, V3 a, V3 b, V3 c, out double s)
    {
        s = 0;
        var dir = q - p;
        var (e1, e2) = (b - a, c - a);
        var h = dir.Cross(e2);
        var det = e1.Dot(h);
        if (Math.Abs(det) < 1e-14 * e1.Length * e2.Length * dir.Length)
            return false;
        var inv = 1 / det;
        var sv = p - a;
        var u = inv * sv.Dot(h);
        if (u <= 1e-9 || u >= 1 - 1e-9)
            return false;
        var qv = sv.Cross(e1);
        var w = inv * dir.Dot(qv);
        if (w <= 1e-9 || u + w >= 1 - 1e-9)
            return false;
        s = inv * e2.Dot(qv);
        return s > 0.02 && s < 0.98;
    }
}
