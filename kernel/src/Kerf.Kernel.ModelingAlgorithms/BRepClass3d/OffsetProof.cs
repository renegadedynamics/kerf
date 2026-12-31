// Kerf: the crossings of a classifier's line with a face on the offset of a B-spline or Bézier surface, found by the
// surface's patches and their normals, so that none is missed (not a port of an OCCT file; decision 198103).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Numerics;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Classification;

/// <summary>What finds every crossing of a line with one face, or says it can't.</summary>
internal interface ILineProof
{
    /// <summary>
    /// Into <paramref name="found"/>, the line's crossings with the surface over [<paramref name="from"/>,
    /// <paramref name="to"/>] of it, those off the face among them; unproved where they couldn't be settled there, or not within
    /// <paramref name="allowance"/> pieces of an offset wall, which is what is left of it after.
    /// </summary>
    RayProof.Outcome Crossings(in Line3D line, double from, double to, List<RayProof.Crossing> found, ref int allowance);

    /// <summary>Whether the face is on an offset surface, so that a line not settled there may still be asked with a second (decision 78002).</summary>
    bool OfOffset { get; }
}

/// <summary>A face on the offset of a B-spline or Bézier surface, as that surface's Bézier patches: where a line crosses it.</summary>
/// <remarks>
/// <para>
/// A piece of the offset surface lies in the box of the surface's piece, by its poles, plus the offset times the range of its unit
/// normal, by the ranges of its two slopes. Where that box, seen along the line and measured along it, keeps clear of the line's
/// stretch, the piece holds no crossing. The offset's own slopes are bounded by the surface's second derivatives; where the determinant
/// of the two, seen along the line, can't be 0 with each entry anywhere in its range, the piece is seen one to one, so it holds one
/// crossing at most (as <see cref="RayProof"/>), which Newton's method finds on the surface itself. Any other piece is halved.
/// </para>
/// <para>
/// Rounding: each piece's poles carry the bound of <see cref="SplinePatches.Patch"/>; the ranges are <see cref="Enclosure"/>s, rounded
/// outward. That a crossing is there is Newton's word. What isn't settled, as by a line that touches the surface, or passes a pole or a
/// fold where it has no normal, leaves the line unproved. So does a search past its allowance: where the wall all but closes up (a bent
/// pipe hollowed to a thread), its slopes all but vanish and thousands of pieces settle nothing, so such a face has no proof at all.
/// </para>
/// <para>A working object, made once for a face by its classifier's explorer and kept with it; it only reads the face.</para>
/// </remarks>
internal sealed class OffsetProof : ILineProof
{
    private const int MaxDepth = 40;

    // Where an offset scales its surface's own slopes by less than this, some way, it all but closes up
    private const double Tight = 0.12;

    private readonly Surface _surface;
    private readonly SplinePatches.Patch[] _patches;
    private readonly double _offset;
    private readonly Transform3D _toSurface;
    private readonly bool _outwardAgainst;

    // The line in the patches' space, seen along it: two directions across it, and its own
    private readonly record struct View(Point3D Origin, Vector3D A, Vector3D B, Vector3D Along, double From, double To, Point3D Start, Vector3D Local);

    private OffsetProof(Surface surface, SplinePatches patches, double offset, bool reversed)
    {
        _surface = surface;
        // One no wider than a rounding, where a pcurve ends an ulp past a knot, has no slope to speak of. The one beside it finds a
        // crossing there, a hair past its side
        _patches = [.. patches.Patches.Where(p => p.U1 - p.U0 > Hair(p.U1) && p.V1 - p.V0 > Hair(p.V1))];
        _toSurface = patches.Placement.Inverted();
        double scale = (patches.Placement * new Vector3D(0, 0, 1)).Magnitude;
        // a mirrored placement turns the normal over
        _offset = offset * scale * (patches.Placement.IsNegative ? -1 : 1);
        _outwardAgainst = reversed != patches.Placement.IsNegative;
    }

    /// <summary>The face's proof, or null where it isn't on the offset of a B-spline or Bézier surface, or that surface has no patches over it within its own range.</summary>
    public static OffsetProof? Of(in Face face)
    {
        Surface? surface = Tool.Surface(face, out _), basis = surface;
        double offset = 0;
        while (basis is OffsetSurface or TrimmedSurface)
        {
            offset += (basis as OffsetSurface)?.Offset ?? 0;
            basis = basis is OffsetSurface parallel ? parallel.BasisSurface : ((TrimmedSurface)basis).BasisSurface;
        }

        return offset != 0 && double.IsFinite(offset) && basis is BSplineSurface or BezierSurface && SplinePatches.Of(face, basis) is { CarriedOn: false } patches
               && new OffsetProof(surface!, patches, offset, face.Orientation == Orientation.Reversed) is { _patches.Length: > 0 } proof
               && !ClosesUp(basis, offset, proof._patches)
            ? proof
            : null;
    }

    // Whether the offset scales its surface by next to nothing one way, 1 less the offset times a principal curvature, at half the points
    // tried or more, three each way of every patch. Only what the proof is worth trying on hangs on it, so samples will do. A wall that
    // does so along a crease alone keeps its proof
    private static bool ClosesUp(Surface basis, double offset, SplinePatches.Patch[] patches)
    {
        int tight = 0, tried = 0;
        foreach (SplinePatches.Patch patch in patches)
        {
            for (int i = 0; i < 9; i++)
            {
                basis.D2(patch.U0 + ((patch.U1 - patch.U0) * (i / 3) * 0.5), patch.V0 + ((patch.V1 - patch.V0) * (i % 3) * 0.5), out _, out Vector3D su, out Vector3D sv,
                         out Vector3D suu, out Vector3D svv, out Vector3D suv);
                Vector3D normal = su.Cross(sv);
                double area = normal.Magnitude;
                if (!(area > 1e-12 * su.Magnitude * sv.Magnitude) || area == 0)
                {
                    continue;
                }

                normal /= area;
                double e = su.Dot(su), f = su.Dot(sv), g = sv.Dot(sv), l = suu.Dot(normal), m = suv.Dot(normal), n = svv.Dot(normal);
                double half = ((e * n) - (2 * f * m) + (g * l)) / (2 * area * area), product = ((l * n) - (m * m)) / (area * area);
                double apart = Math.Sqrt(Math.Max(0, (half * half) - product));
                tried++;
                tight += Math.Min(Math.Abs(1 - (offset * (half + apart))), Math.Abs(1 - (offset * (half - apart)))) < Tight ? 1 : 0;
            }
        }

        return 2 * tight >= tried;
    }

    /// <inheritdoc/>
    public bool OfOffset => true;

    /// <inheritdoc/>
    public RayProof.Outcome Crossings(in Line3D line, double from, double to, List<RayProof.Crossing> found, ref int allowance)
    {
        if (RayProof.s_proveNothing || allowance <= 0)
        {
            RayProof.s_unproved++;
            return RayProof.Outcome.Unproved;
        }

        var along = new Vector3D(line.Direction);
        Vector3D a = along.Cross(Math.Abs(along.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Normalized();
        var view = new View(line.Origin, a, along.Cross(a), along, from, to, _toSurface * line.Origin, _toSurface * along);
        int first = found.Count;
        foreach (SplinePatches.Patch patch in _patches)
        {
            if (!Search(patch, view, 0, ref allowance, found, first))
            {
                RayProof.s_unproved++;
                return RayProof.Outcome.Unproved;
            }
        }

        return RayProof.Outcome.Proved;
    }

    private static double Hair(double parameter) => 1e-12 * (1 + Math.Abs(parameter));

    // Three ranges: across the line both ways, and along it
    private readonly record struct Box3(Enclosure A, Enclosure B, Enclosure W)
    {
        public static Box3 operator +(in Box3 x, in Box3 y) => new(x.A + y.A, x.B + y.B, x.W + y.W);

        public static Box3 operator -(in Box3 x, in Box3 y) => new(x.A - y.A, x.B - y.B, x.W - y.W);

        public static Box3 operator *(Enclosure k, in Box3 x) => new(k * x.A, k * x.B, k * x.W);

        public Box3 Over(Enclosure k) => new(A / k, B / k, W / k);

        public Enclosure Dot(in Box3 y) => (A * y.A) + (B * y.B) + (W * y.W);

        public Box3 Cross(in Box3 y) => new((B * y.W) - (W * y.B), (W * y.A) - (A * y.W), (A * y.B) - (B * y.A));

        public Box3 Widened(double by) => new(A.Widened(by), B.Widened(by), W.Widened(by));
    }

    // False where the crossings on the piece can't be settled
    private bool Search(in SplinePatches.Patch patch, in View view, int depth, ref int allowance, List<RayProof.Crossing> found, int first)
    {
        if (--allowance < 0)
        {
            return false;
        }

        if ((allowance & 63) == 0)
        {
            Cancellation.ThrowIfRequested();
        }

        int nu = patch.UDegree + 1, nv = patch.VDegree + 1, count = nu * nv;
        double[] h = patch.Poles;
        // the poles' points from the line's start, in its own frame
        Span<double> p = stackalloc double[4 * count];
        double least = double.MaxValue, most = 0, size = 0;
        Enclosure x = Enclosure.Of(default(ReadOnlySpan<double>)), y = x, z = x;
        for (int i = 0; i < count; i++)
        {
            double w = h[(4 * i) + 3];
            var q = new Vector3D((h[4 * i] / w) - view.Origin.X, (h[(4 * i) + 1] / w) - view.Origin.Y, (h[(4 * i) + 2] / w) - view.Origin.Z);
            (double a, double b, double c) = (q.Dot(view.A), q.Dot(view.B), q.Dot(view.Along));
            (p[4 * i], p[(4 * i) + 1], p[(4 * i) + 2], p[(4 * i) + 3]) = (a, b, c, w);
            (x, y, z) = (new Enclosure(Math.Min(x.Low, a), Math.Max(x.High, a)), new Enclosure(Math.Min(y.Low, b), Math.Max(y.High, b)), new Enclosure(Math.Min(z.Low, c), Math.Max(z.High, c)));
            (least, most, size) = (Math.Min(least, w), Math.Max(most, w), Math.Max(size, q.Magnitude));
        }

        // of a pole's point from the exact one's: its own bound twice over (its coordinates' and its weight's), and the frame's roundings
        double error = 4 * ((patch.Error * patch.Scale) + (32 * ProofRounding.U * (size + patch.Scale + Math.Abs(view.Origin.X) + Math.Abs(view.Origin.Y) + Math.Abs(view.Origin.Z))));
        var box = new Box3(x, y, z).Widened(error);
        double reach = Math.Abs(_offset) * (1 + 1e-12);
        if (Clear(box.Widened(reach), view))
        {
            return true;
        }

        // the poles from the middle of their box, times their weights, so that the weights' own slopes count for little
        double ma = 0.5 * (x.Low + x.High), mb = 0.5 * (y.Low + y.High), mw = 0.5 * (z.Low + z.High), spread = 0;
        for (int i = 0; i < count; i++)
        {
            double w = p[(4 * i) + 3];
            (p[4 * i], p[(4 * i) + 1], p[(4 * i) + 2]) = ((p[4 * i] - ma) * w, (p[(4 * i) + 1] - mb) * w, (p[(4 * i) + 2] - mw) * w);
            spread = Math.Max(spread, Math.Abs(p[4 * i]) + Math.Abs(p[(4 * i) + 1]) + Math.Abs(p[(4 * i) + 2]));
        }

        double off = (error * most * 1.01) + (8 * ProofRounding.U * spread), weightOff = 4 * most * (patch.Error + ProofRounding.U);
        bool even = least == most && patch.Error == 0;
        var weight = new Enclosure(least, most).Widened(weightOff);
        Box3 around = box - new Box3(Enclosure.Of(ma), Enclosure.Of(mb), Enclosure.Of(mw));
        (Box3 su, Enclosure wu) = Slope(p, nu, nv, true, off, weightOff);
        (Box3 sv, Enclosure wv) = Slope(p, nu, nv, false, off, weightOff);
        if (!even)
        {
            (su, sv) = (su - (wu * around), sv - (wv * around));
        }

        (su, sv) = (su.Over(weight), sv.Over(weight));
        Box3 across = su.Cross(sv), normal = Unit(across);
        var by = Enclosure.Of(_offset);
        if (Clear(box + (by * normal), view))
        {
            return true;
        }

        Enclosure square = Squared(across.A) + Squared(across.B) + Squared(across.W);
        // How long the piece is each way: the surface's own, or by how far the offset turns with its normal, which at a crease is far. A way
        // so short that its slope is mostly rounding tells no direction, and is halved no more
        double thin = 200 * Math.Max(nu, nv) * off / least;
        bool shortU = Longest(su) < thin, shortV = Longest(sv) < thin;
        (double longU, double longV) = (Longest(su), Longest(sv));
        if (square.Low > 0)
        {
            var length = new Enclosure(Math.BitDecrement(Math.Sqrt(square.Low)), Math.BitIncrement(Math.Sqrt(square.High)));
            (Box3 suu, Enclosure wuu) = Second(p, nu, nv, 0, off, weightOff);
            (Box3 suv, Enclosure wuv) = Second(p, nu, nv, 1, off, weightOff);
            (Box3 svv, Enclosure wvv) = Second(p, nu, nv, 2, off, weightOff);
            if (!even)
            {
                var two = Enclosure.Of(2);
                suu = suu - ((two * wu) * su) - (wuu * around);
                suv = suv - (wv * su) - (wu * sv) - (wuv * around);
                svv = svv - ((two * wv) * sv) - (wvv * around);
            }

            (suu, suv, svv) = (suu.Over(weight), suv.Over(weight), svv.Over(weight));
            Box3 tu = by * Turned(suu.Cross(sv) + su.Cross(suv), normal, length), tv = by * Turned(suv.Cross(sv) + su.Cross(svv), normal, length);
            Box3 ou = su + tu, ov = sv + tv;
            (longU, longV) = (Math.Max(longU, Longest(tu)), Math.Max(longV, Longest(tv)));
            Enclosure determinant = (ou.A * ov.B) - (ou.B * ov.A);
            if (determinant.ExcludesZero && Newton(patch, view, out RayProof.Crossing crossing, out bool settled))
            {
                return settled && (crossing.W < view.From || crossing.W > view.To || Add(found, first, crossing));
            }
        }

        if (depth >= MaxDepth || (shortU && shortV))
        {
            return false;
        }

        // halved across its longer way
        (SplinePatches.Patch low, SplinePatches.Patch high) = RayProof.Split(patch, shortV || (!shortU && longU >= longV), 0.5);
        return Search(low, view, depth + 1, ref allowance, found, first) && Search(high, view, depth + 1, ref allowance, found, first);
    }

    private static double Longest(in Box3 b) => Math.Max(b.A.Magnitude, Math.Max(b.B.Magnitude, b.W.Magnitude));

    // Whether the box keeps clear of the line's stretch
    private static bool Clear(in Box3 b, in View view) => b.A.ExcludesZero || b.B.ExcludesZero || b.W.Low > view.To || b.W.High < view.From;

    private static Enclosure Squared(Enclosure x)
    {
        double low = x.ExcludesZero ? Math.Min(Math.Abs(x.Low), Math.Abs(x.High)) : 0;
        return new Enclosure(Math.Max(0, Math.BitDecrement(low * low)), Math.BitIncrement(x.Magnitude * x.Magnitude));
    }

    // The direction of a vector in the box: each part grows with its own coordinate and comes nearer 0 as the others grow
    private static Box3 Unit(in Box3 v)
    {
        Enclosure a = Squared(v.A), b = Squared(v.B), w = Squared(v.W);
        return new Box3(Part(v.A, b + w), Part(v.B, a + w), Part(v.W, a + b));

        static Enclosure Part(Enclosure c, Enclosure rest)
        {
            double low = One(c.Low, c.Low < 0 ? rest.Low : rest.High, -1), high = One(c.High, c.High > 0 ? rest.Low : rest.High, 1);
            return new Enclosure(Math.Max(-1, low), Math.Min(1, high)).Widened(8 * ProofRounding.U);
        }

        static double One(double c, double rest, double none)
        {
            double length = Math.Sqrt((c * c) + Math.Max(0, rest));
            return length > 1e-150 ? c / length : none;
        }
    }

    // How a unit normal moves where the vector it is made from moves so
    private static Box3 Turned(in Box3 moves, in Box3 normal, Enclosure length) => (moves - (normal.Dot(moves) * normal)).Over(length);

    // The range of the first derivative of the poles' polynomials, and of the weights'
    private static (Box3, Enclosure) Slope(ReadOnlySpan<double> p, int nu, int nv, bool alongU, double off, double weightOff)
    {
        int degree = (alongU ? nu : nv) - 1, step = alongU ? nv : 1;
        Span<double> low = [double.MaxValue, double.MaxValue, double.MaxValue, double.MaxValue], high = [double.MinValue, double.MinValue, double.MinValue, double.MinValue];
        for (int i = 0; i < (alongU ? nu - 1 : nu); i++)
        {
            for (int j = 0; j < (alongU ? nv : nv - 1); j++)
            {
                int at = 4 * ((i * nv) + j);
                for (int c = 0; c < 4; c++)
                {
                    double d = degree * (p[at + (4 * step) + c] - p[at + c]);
                    (low[c], high[c]) = (Math.Min(low[c], d), Math.Max(high[c], d));
                }
            }
        }

        return Of(low, high, 2.02 * degree * off, 2.02 * degree * weightOff);
    }

    // And of the second: twice along U (0), once each way (1), twice along V (2)
    private static (Box3, Enclosure) Second(ReadOnlySpan<double> p, int nu, int nv, int way, double off, double weightOff)
    {
        int du = nu - 1, dv = nv - 1, times = way == 0 ? du * (du - 1) : way == 1 ? du * dv : dv * (dv - 1);
        if (times == 0)
        {
            return (new Box3(Enclosure.Of(0), Enclosure.Of(0), Enclosure.Of(0)), Enclosure.Of(0));
        }

        (int one, int two) = way == 0 ? (nv, nv) : way == 1 ? (nv, 1) : (1, 1);
        Span<double> low = [double.MaxValue, double.MaxValue, double.MaxValue, double.MaxValue], high = [double.MinValue, double.MinValue, double.MinValue, double.MinValue];
        for (int i = 0; i < nu - (way == 0 ? 2 : way == 1 ? 1 : 0); i++)
        {
            for (int j = 0; j < nv - (way == 2 ? 2 : way == 1 ? 1 : 0); j++)
            {
                int at = (i * nv) + j;
                for (int c = 0; c < 4; c++)
                {
                    double d = times * ((p[(4 * (at + one + two)) + c] - p[(4 * (at + one)) + c]) - (p[(4 * (at + two)) + c] - p[(4 * at) + c]));
                    (low[c], high[c]) = (Math.Min(low[c], d), Math.Max(high[c], d));
                }
            }
        }

        return Of(low, high, 4.04 * times * off, 4.04 * times * weightOff);
    }

    private static (Box3, Enclosure) Of(ReadOnlySpan<double> low, ReadOnlySpan<double> high, double off, double weightOff) =>
        (new Box3(new(low[0], high[0]), new(low[1], high[1]), new(low[2], high[2])).Widened(off), new Enclosure(low[3], high[3]).Widened(weightOff));

    // The crossing on the piece by Newton's method on the surface itself, from its middle: false where it leads off the piece, or
    // nowhere. Not settled where the line runs along the surface there
    private bool Newton(in SplinePatches.Patch patch, in View view, out RayProof.Crossing crossing, out bool settled)
    {
        double du = patch.U1 - patch.U0, dv = patch.V1 - patch.V0, u = patch.U0 + (0.5 * du), v = patch.V0 + (0.5 * dv), w = double.NaN;
        double length = view.Local.Magnitude, close = 1e-12 * (1 + _patches[0].Scale + new Vector3D(view.Start.X, view.Start.Y, view.Start.Z).Magnitude);
        (crossing, settled) = (default, false);
        for (int i = 0; i < 16; i++)
        {
            _surface.D1(u, v, out Point3D p, out Vector3D su, out Vector3D sv);
            if (double.IsNaN(w))
            {
                w = new Vector3D(view.Start, p).Dot(view.Local) / (length * length);
            }

            var off = new Vector3D(p, view.Start.Translated(view.Local * w));
            Vector3D normal = su.Cross(sv);
            double across = normal.Dot(view.Local);
            if (!(Math.Abs(across) > 1e-12 * normal.Magnitude * length))
            {
                return false;
            }

            if (off.Magnitude <= close || (i > 8 && off.Magnitude <= 100 * close))
            {
                // on the piece, a hair past its sides: another piece's crossing would stand for this one's
                double hairU = (1e-9 * du) + (2 * Hair(u)), hairV = (1e-9 * dv) + (2 * Hair(v));
                if (u < patch.U0 - hairU || u > patch.U1 + hairU || v < patch.V0 - hairV || v > patch.V1 + hairV)
                {
                    return false;
                }

                settled = Math.Abs(across) > 1e-9 * normal.Magnitude * length;
                crossing = new RayProof.Crossing(w, u, v, _outwardAgainst ? across < 0 : across > 0, patch.U0 - hairU, patch.U1 + hairU, patch.V0 - hairV, patch.V1 + hairV);
                return true;
            }

            w -= normal.Dot(off) / across;
            u += off.Dot(sv.Cross(view.Local)) / across;
            v += off.Dot(view.Local.Cross(su)) / across;
            if (!(u > patch.U0 - du && u < patch.U1 + du && v > patch.V0 - dv && v < patch.V1 + dv))
            {
                return false;
            }
        }

        return false;
    }

    // One found from two pieces, on their common side, is added once; two there that go opposite ways are a crease: not settled
    private static bool Add(List<RayProof.Crossing> found, int first, in RayProof.Crossing crossing)
    {
        for (int i = first; i < found.Count; i++)
        {
            if (Math.Abs(found[i].W - crossing.W) <= 1e-9 * (1 + Math.Abs(crossing.W)) && (crossing.In(found[i]) || found[i].In(crossing)))
            {
                return found[i].Leaving == crossing.Leaving;
            }
        }

        found.Add(crossing);
        return true;
    }
}
