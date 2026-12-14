// Kerf: a freeform face's surface as a grid of exact rational Bézier patches over the face's parameter box (decision
// 89608).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Intersection.EdgeFace;

/// <summary>
/// The surface S′ of a freeform face: its surface over a box of its parameters that holds the face (from the face's curves
/// on it), as a grid of exact rational Bézier patches in a track space (decision 89608). B-spline and Bézier surfaces by
/// their spans' blossoms; an extrusion by its curve's exact pieces times a line; a revolution by the curve's pieces times
/// exact quarter turns of circle; an offset surface over any of these as its basis plus the offset along the basis's
/// normal. The grid is parted into C1 regions at the surface's C0 lines (C1 lines too for an offset, whose normal is then
/// only C0 there).
/// </summary>
internal sealed class FreeformSurface
{
    private FreeformSurface(double[] uBreaks, double[] vBreaks, Patch[,] grid, double offset, bool isOffset, bool natural, (double U, double V)? periods, int[] uRegions, int[] vRegions)
    {
        UBreaks = uBreaks;
        VBreaks = vBreaks;
        Grid = grid;
        Offset = offset;
        IsOffset = isOffset;
        Natural = natural;
        Periods = periods;
        URegions = uRegions;
        VRegions = vRegions;
        Patches = [.. grid.Cast<Patch>()];
        for (int i = 0; i < grid.GetLength(0); i++)
        {
            for (int j = 0; j < grid.GetLength(1); j++)
            {
                grid[i, j].RegionU = uRegions[i];
                grid[i, j].RegionV = vRegions[j];
            }
        }

        // A point among the poles, from which every coordinate here is taken
        var (min, max) = Patches[0].Box();
        Reference = (min + max) * 0.5;
        Shifts = [.. Patches.Select(p => p.Anchor - Reference)];
        double size = 0, blur = 0;
        foreach (Patch p in Patches)
        {
            size = Math.Max(size, (p.Anchor - Reference).Size + p.Scale);
            blur = Math.Max(blur, p.Blur);
        }

        Size = size;
        Blur = blur;
    }

    /// <summary>The track-space breaks along u: column i of the grid covers [UBreaks[i], UBreaks[i + 1]].</summary>
    internal double[] UBreaks { get; }

    /// <inheritdoc cref="UBreaks"/>
    internal double[] VBreaks { get; }

    internal Patch[,] Grid { get; }

    internal List<Patch> Patches { get; }

    /// <summary>The offset along the basis's normal (an offset surface), else 0.</summary>
    internal double Offset { get; }

    internal bool IsOffset { get; }

    /// <summary>Whether the face is the whole of S′: its one wire runs along the box's sides, so no point of S′ is outside
    /// the face (the cut lemma then needs nothing of the surface's shape).</summary>
    internal bool Natural { get; }

    /// <summary>The track-space periods where S′ runs once round a periodic surface (its seam a C1 joint), else null.</summary>
    internal (double U, double V)? Periods { get; }

    /// <summary>The C1 region of each column (and row) of the grid.</summary>
    internal int[] URegions { get; }

    /// <inheritdoc cref="URegions"/>
    internal int[] VRegions { get; }

    /// <summary>The point every coordinate here is taken from.</summary>
    internal Vec Reference { get; }

    /// <summary>Each patch's anchor from <see cref="Reference"/>, in the order of <see cref="Patches"/>.</summary>
    internal Vec[] Shifts { get; }

    /// <summary>The largest coordinate's size from the reference, and the patches' largest blur.</summary>
    internal double Size { get; }

    /// <inheritdoc cref="Size"/>
    internal double Blur { get; }

    /// <summary>The freeform band's cells over the patches (and their quarters as made), kept with the surface.</summary>
    internal object? Cells { get; set; }

    private long _cellsKept;

    /// <summary>Counts <paramref name="count"/> more quarters kept in <see cref="Cells"/>; the total.</summary>
    internal long Kept(int count) => Interlocked.Add(ref _cellsKept, count);

    internal double UMin => UBreaks[0];

    internal double UMax => UBreaks[^1];

    internal double VMin => VBreaks[0];

    internal double VMax => VBreaks[^1];

    /// <summary>The track-space rectangle of the region (ru, rv).</summary>
    internal (double U0, double U1, double V0, double V1) Region(int ru, int rv)
    {
        int a = Array.IndexOf(URegions, ru), b = Array.LastIndexOf(URegions, ru);
        int c = Array.IndexOf(VRegions, rv), d = Array.LastIndexOf(VRegions, rv);
        return (UBreaks[a], UBreaks[b + 1], VBreaks[c], VBreaks[d + 1]);
    }

    // ---- Making it

    /// <summary>The surface of a freeform face over the face's parameter box, or why there is none.</summary>
    internal static (FreeformSurface? Surface, string? Why) Of(Surface surface, Face face)
    {
        Surface basis = Unwrapped(surface);
        double offset = 0;
        bool isOffset = false;
        if (basis is OffsetSurface o)
        {
            if (o.HasEvalRepresentation)
            {
                return (null, "The face's offset surface is evaluated by another representation the intersection can't certify.");
            }

            offset = o.Offset;
            isOffset = true;
            basis = Unwrapped(o.BasisSurface);
        }

        if (FaceBox(face) is not var (box, natural))
        {
            return (null, "The face has an edge whose curve on the face has no exact form, so its parameter box can't be certified.");
        }

        basis.ParameterBounds(out double su0, out double su1, out double sv0, out double sv1);
        // Outside a periodic direction the box stays within the surface's own bounds
        if (!basis.IsUPeriodic)
        {
            box = (Math.Max(box.U0, su0), Math.Min(box.U1, su1), box.V0, box.V1);
        }

        if (!basis.IsVPeriodic)
        {
            box = (box.U0, box.U1, Math.Max(box.V0, sv0), Math.Min(box.V1, sv1));
        }

        if (!(box.U1 > box.U0) || !(box.V1 > box.V0) || !double.IsFinite(box.U1 - box.U0) || !double.IsFinite(box.V1 - box.V0))
        {
            return (null, "The face's parameter box is empty or unbounded.");
        }

        Build? made = basis switch
        {
            BSplineSurface b when !b.HasEvalRepresentation => FromBSpline(b, box, isOffset),
            BezierSurface b when !b.HasEvalRepresentation => FromBezier(b, box),
            ExtrusionSurface e when !e.HasEvalRepresentation => FromExtrusion(e, box, isOffset),
            RevolutionSurface r when !r.HasEvalRepresentation => FromRevolution(r, box, isOffset),
            _ => null,
        };
        if (made is null)
        {
            string kind = isOffset ? $"an offset of {basis.GetType().Name}" : basis.GetType().Name;
            return (null, $"The face's surface is of a kind ({kind}) the intersection can't yet certify.");
        }

        // Once round a periodic surface, the seam is a C1 joint and the box may be taken across it
        (double U, double V)? periods = null;
        double pu = 0, pv = 0;
        if (basis.IsUPeriodic && Math.Abs((box.U1 - box.U0) - basis.UPeriod) <= 1e-9 * basis.UPeriod)
        {
            pu = made.UBreaks[^1] - made.UBreaks[0];
        }

        if (basis.IsVPeriodic && Math.Abs((box.V1 - box.V0) - basis.VPeriod) <= 1e-9 * basis.VPeriod)
        {
            pv = made.VBreaks[^1] - made.VBreaks[0];
        }

        if (pu > 0 || pv > 0)
        {
            periods = (pu, pv);
        }

        return (new FreeformSurface(made.UBreaks, made.VBreaks, made.Grid, offset, isOffset, natural, periods, Regions(made.UBreaks, made.UCuts), Regions(made.VBreaks, made.VCuts)), null);
    }

    private static Surface Unwrapped(Surface s)
    {
        while (s is TrimmedSurface t)
        {
            s = t.BasisSurface;
        }

        return s;
    }

    private sealed record Build(double[] UBreaks, double[] VBreaks, Patch[,] Grid, List<double> UCuts, List<double> VCuts);

    private static int[] Regions(double[] breaks, List<double> cuts)
    {
        var regions = new int[breaks.Length - 1];
        int r = 0;
        for (int i = 0; i < regions.Length; i++)
        {
            if (i > 0 && cuts.Any(c => Math.Abs(c - breaks[i]) <= 1e-12 * (1 + Math.Abs(c))))
            {
                r++;
            }

            regions[i] = r;
        }

        return regions;
    }

    /// <summary>
    /// The face's parameter box, from the exact pieces of its edges' curves on it (the face lies within their hull), and
    /// whether the face is the whole box: one wire, every curve on the face a line along u or v on the box's sides. Null
    /// where a curve on the face has no exact form.
    /// </summary>
    private static ((double U0, double U1, double V0, double V1) Box, bool Natural)? FaceBox(Face face)
    {
        double u0 = double.MaxValue, u1 = double.MinValue, v0 = double.MaxValue, v1 = double.MinValue;
        int wires = 0;
        for (var w = new Explorer(face, ShapeKind.Wire); w.More(); w.Next())
        {
            wires++;
        }

        var lines = new List<(bool AlongU, double At)>();
        bool onlyLines = true;
        var frame = new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        int edges = 0;
        for (var exp = new Explorer(face, ShapeKind.Edge); exp.More(); exp.Next())
        {
            Edge e = ShapeCasts.Edge(exp.Current());
            if (Tool.CurveOnSurface(e, face, out double f, out double l) is not { } c2)
            {
                return null;
            }

            edges++;
            Curve2D basis = c2;
            while (basis is TrimmedCurve2D t)
            {
                basis = t.BasisCurve;
            }

            Curve3D lifted;
            try
            {
                lifted = Kerf.Engine.Geometry.Library.GeomLib.To3d(frame, c2);
            }
            catch (Exception ex) when (ex is NotImplementedException or InvalidOperationException or NotSupportedException)
            {
                return null;
            }

            if (CurvePieces.Of(lifted, Math.Min(f, l), Math.Max(f, l)) is not { Count: > 0 } pieces || pieces.Any(p => p.Approx > 0))
            {
                return null;
            }

            foreach (Piece p in pieces)
            {
                var (min, max) = p.Box();
                double pad = p.Blur + (4 * Bernstein.Unit * (min.Size + max.Size));
                u0 = Math.Min(u0, min.X - pad);
                u1 = Math.Max(u1, max.X + pad);
                v0 = Math.Min(v0, min.Y - pad);
                v1 = Math.Max(v1, max.Y + pad);
            }

            if (basis is LineCurve2D line && (line.Direction.X == 0 || line.Direction.Y == 0))
            {
                Point2D a = c2.EvalD0(f);
                lines.Add(line.Direction.Y == 0 ? (true, a.Y) : (false, a.X));
            }
            else
            {
                onlyLines = false;
            }
        }

        if (edges == 0 || !(u1 > u0) || !(v1 > v0))
        {
            return null;
        }

        bool natural = false;
        if (wires == 1 && onlyLines)
        {
            // The lines' own box: every line on one of its sides
            double lu0 = double.MaxValue, lu1 = double.MinValue, lv0 = double.MaxValue, lv1 = double.MinValue;
            foreach (var (alongU, at) in lines)
            {
                if (alongU)
                {
                    (lv0, lv1) = (Math.Min(lv0, at), Math.Max(lv1, at));
                }
                else
                {
                    (lu0, lu1) = (Math.Min(lu0, at), Math.Max(lu1, at));
                }
            }

            natural = lines.All(x => x.AlongU ? x.At == lv0 || x.At == lv1 : x.At == lu0 || x.At == lu1)
                      && lines.Any(x => x.AlongU && x.At == lv0) && lines.Any(x => x.AlongU && x.At == lv1)
                      && lines.Any(x => !x.AlongU && x.At == lu0) && lines.Any(x => !x.AlongU && x.At == lu1);
            if (natural)
            {
                // The box is the lines' own, exactly
                return ((lu0, lu1, lv0, lv1), true);
            }
        }

        return ((u0, u1, v0, v1), natural);
    }

    // One direction's spans of a B-spline, over [a, b] (a periodic one's range past its period in shifted copies): the
    // span, its part [s0, s1] of its own parameter, and its track range
    private static List<(int Span, double S0, double S1, double Lo, double Hi)> SpansOf(double[] knots, int degree, int count, double a, double b, double? period)
    {
        var result = new List<(int, double, double, double, double)>();
        double first = knots[degree], last = knots[count];
        long turn = period is { } p0 ? (long)Math.Floor((a - first) / p0) : 0;
        for (; ; turn++)
        {
            double shift = period is { } p ? turn * p : 0;
            if (first + shift >= b)
            {
                break;
            }

            for (int span = degree; span < count; span++)
            {
                double k0 = knots[span] + shift, k1 = knots[span + 1] + shift;
                if (!(k1 > k0) || k1 <= a || k0 >= b)
                {
                    continue;
                }

                double lo = Math.Max(a, k0), hi = Math.Min(b, k1);
                result.Add((span, (lo - k0) / (k1 - k0), (hi - k0) / (k1 - k0), lo, hi));
            }

            if (period is null)
            {
                break;
            }
        }

        return result;
    }

    // The knot values of multiplicity at least m strictly inside (a, b), with a periodic one's shifted copies
    private static List<double> CutsOf(IReadOnlyList<double> knots, int degree, int multiplicity, double a, double b, double? period)
    {
        var cuts = new List<double>();
        if (multiplicity <= 0)
        {
            return cuts;
        }

        for (int i = degree + 1; i < knots.Count - degree - 1; i++)
        {
            int run = 1;
            while (i + run < knots.Count && knots[i + run] == knots[i])
            {
                run++;
            }

            if (run >= multiplicity && (i == 0 || knots[i - 1] != knots[i]))
            {
                double k = knots[i];
                if (period is { } p)
                {
                    for (double x = k + (p * Math.Floor((a - k) / p)); x < b; x += p)
                    {
                        if (x > a)
                        {
                            cuts.Add(x);
                        }
                    }
                }
                else if (k > a && k < b)
                {
                    cuts.Add(k);
                }
            }
        }

        return cuts;
    }

    private static Build FromBSpline(BSplineSurface surface, (double U0, double U1, double V0, double V1) box, bool isOffset)
    {
        BSplineSurface s = surface;
        if (s.IsUPeriodic)
        {
            s = s.WithUNonPeriodic();
        }

        if (s.IsVPeriodic)
        {
            s = s.WithVNonPeriodic();
        }

        int p = s.UDegree, q = s.VDegree;
        double[] ku = [.. s.UKnotSequence], kv = [.. s.VKnotSequence];
        int nu = s.UControlPointCount, nv = s.VControlPointCount;
        var poles = s.ControlPoints;
        var weights = s.Weights;
        double? pu = surface.IsUPeriodic ? surface.UPeriod : null, pv = surface.IsVPeriodic ? surface.VPeriod : null;
        var uSpans = SpansOf(ku, p, nu, box.U0, box.U1, pu);
        var vSpans = SpansOf(kv, q, nv, box.V0, box.V1, pv);
        var grid = new Patch[uSpans.Count, vSpans.Count];
        var made = new Dictionary<(int, int), Patch>();
        for (int a = 0; a < uSpans.Count; a++)
        {
            for (int b = 0; b < vSpans.Count; b++)
            {
                var (iu, s0, s1, ulo, uhi) = uSpans[a];
                var (iv, t0, t1, vlo, vhi) = vSpans[b];
                if (!made.TryGetValue((iu, iv), out Patch? whole))
                {
                    whole = SpanPatch(poles, weights, ku, kv, iu, iv, p, q);
                    made[(iu, iv)] = whole;
                }

                grid[a, b] = Placed(whole, s0, s1, t0, t1, (ulo, uhi, vlo, vhi));
            }
        }

        // C0 lines (C1 too for an offset) part the regions
        int extra = isOffset ? 1 : 0;
        return new Build(Breaks(uSpans), Breaks(vSpans), grid,
            CutsOf(s.UKnotSequence, p, p - extra, box.U0, box.U1, pu), CutsOf(s.VKnotSequence, q, q - extra, box.V0, box.V1, pv));
    }

    private static double[] Breaks(List<(int Span, double S0, double S1, double Lo, double Hi)> spans) =>
        [.. spans.Select(x => x.Lo), spans[^1].Hi];

    // The part of a whole patch on [s0, s1] × [t0, t1], placed at the given track rectangle
    private static Patch Placed(Patch whole, double s0, double s1, double t0, double t1, (double U0, double U1, double V0, double V1) track)
    {
        Patch part = s0 > 0 || s1 < 1 || t0 > 0 || t1 < 1 ? whole.Restricted(s0, s1, t0, t1) : whole;
        return new Patch(part.Anchor, part.Poles, part.Weights, part.N, part.M, track, part.Blur);
    }

    // The Bézier patch of span (iu, iv): blossoms along u for each column of the span's de Boor poles, then along v,
    // on homogeneous poles taken from the span's first pole
    private static Patch SpanPatch(Grid<Point3D> poles, Grid<double> weights, double[] ku, double[] kv, int iu, int iv, int p, int q)
    {
        Vec anchor = Vec.Of(poles[iu - p, iv - q]);
        var net = new double[p + 1, q + 1, 4];
        for (int i = 0; i <= p; i++)
        {
            for (int j = 0; j <= q; j++)
            {
                Vec d = Vec.Of(poles[iu - p + i, iv - q + j]) - anchor;
                double w = weights[iu - p + i, iv - q + j];
                net[i, j, 0] = d.X * w;
                net[i, j, 1] = d.Y * w;
                net[i, j, 2] = d.Z * w;
                net[i, j, 3] = w;
            }
        }

        var column = new double[p + 1, 4];
        for (int j = 0; j <= q; j++)
        {
            for (int i = 0; i <= p; i++)
            {
                for (int c = 0; c < 4; c++)
                {
                    column[i, c] = net[i, j, c];
                }
            }

            double[,] b = CurvePieces.Blossom(column, ku, iu, p);
            for (int i = 0; i <= p; i++)
            {
                for (int c = 0; c < 4; c++)
                {
                    net[i, j, c] = b[i, c];
                }
            }
        }

        var row = new double[q + 1, 4];
        for (int i = 0; i <= p; i++)
        {
            for (int j = 0; j <= q; j++)
            {
                for (int c = 0; c < 4; c++)
                {
                    row[j, c] = net[i, j, c];
                }
            }

            double[,] b = CurvePieces.Blossom(row, kv, iv, q);
            for (int j = 0; j <= q; j++)
            {
                for (int c = 0; c < 4; c++)
                {
                    net[i, j, c] = b[j, c];
                }
            }
        }

        var vp = new Vec[(p + 1) * (q + 1)];
        var vw = new double[vp.Length];
        for (int i = 0; i <= p; i++)
        {
            for (int j = 0; j <= q; j++)
            {
                double w = net[i, j, 3];
                vw[(i * (q + 1)) + j] = w;
                vp[(i * (q + 1)) + j] = new Vec(net[i, j, 0] / w, net[i, j, 1] / w, net[i, j, 2] / w);
            }
        }

        return new Patch(anchor, vp, vw, p, q, (ku[iu], ku[iu + 1], kv[iv], kv[iv + 1]), 0);
    }

    private static Build FromBezier(BezierSurface surface, (double U0, double U1, double V0, double V1) box)
    {
        var poles = surface.ControlPoints;
        var weights = surface.Weights;
        int n = surface.UDegree, m = surface.VDegree;
        Vec anchor = Vec.Of(poles[0, 0]);
        var vp = new Vec[(n + 1) * (m + 1)];
        var vw = new double[vp.Length];
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= m; j++)
            {
                vp[(i * (m + 1)) + j] = Vec.Of(poles[i, j]) - anchor;
                vw[(i * (m + 1)) + j] = weights[i, j];
            }
        }

        var whole = new Patch(anchor, vp, vw, n, m, (0, 1, 0, 1), 0);
        var grid = new Patch[1, 1];
        grid[0, 0] = Placed(whole, box.U0, box.U1, box.V0, box.V1, box);
        return new Build([box.U0, box.U1], [box.V0, box.V1], grid, [], []);
    }

    // A curve's exact pieces over [a, b], and where it is only C0 (C1 too for an offset) inside: knots of that multiplicity
    private static (List<Piece> Pieces, List<double> Cuts)? CurveDirection(Curve3D curve, double a, double b, bool isOffset)
    {
        if (CurvePieces.Of(curve, a, b) is not { Count: > 0 } pieces || pieces.Any(p => p.Approx > 0))
        {
            return null;
        }

        Curve3D basis = curve;
        while (basis is TrimmedCurve3D t)
        {
            basis = t.BasisCurve;
        }

        var cuts = new List<double>();
        if (basis is BSplineCurve3D spline)
        {
            double? period = spline.IsPeriodic ? spline.Period : null;
            BSplineCurve3D open = spline.IsPeriodic ? spline.WithNonPeriodic() : spline;
            cuts = CutsOf(open.KnotSequence, open.Degree, open.Degree - (isOffset ? 1 : 0), a, b, period);
        }

        return (pieces, cuts);
    }

    private static Build? FromExtrusion(ExtrusionSurface surface, (double U0, double U1, double V0, double V1) box, bool isOffset)
    {
        if (CurveDirection(surface.BasisCurve, box.U0, box.U1, isOffset) is not var (pieces, cuts))
        {
            return null;
        }

        Vec d = Vec.Of(surface.Direction);
        Vec along = d * (box.V1 - box.V0), start = d * box.V0;
        var grid = new Patch[pieces.Count, 1];
        for (int k = 0; k < pieces.Count; k++)
        {
            Piece c = pieces[k];
            int n = c.Degree;
            var vp = new Vec[(n + 1) * 2];
            var vw = new double[vp.Length];
            for (int i = 0; i <= n; i++)
            {
                vp[2 * i] = c.Poles[i];
                vp[(2 * i) + 1] = c.Poles[i] + along;
                vw[2 * i] = c.Weights[i];
                vw[(2 * i) + 1] = c.Weights[i];
            }

            Vec anchor = c.Anchor + start;
            double blur = c.Blur + (4 * Bernstein.Unit * (c.Anchor.Size + start.Size + along.Size));
            grid[k, 0] = new Patch(anchor, vp, vw, n, 1, (c.T0, c.T1, box.V0, box.V1), blur);
        }

        return new Build([.. pieces.Select(p => p.T0), pieces[^1].T1], [box.V0, box.V1], grid, cuts, []);
    }

    // Rotation of a vector about the unit axis d by the angle a (Rodrigues)
    private static Vec Rotate(Vec y, Vec d, double cos, double sin) => (y * cos) + (d.Cross(y) * sin) + (d * (d.Dot(y) * (1 - cos)));

    private static Build? FromRevolution(RevolutionSurface surface, (double U0, double U1, double V0, double V1) box, bool isOffset)
    {
        if (CurveDirection(surface.BasisCurve, box.V0, box.V1, isOffset) is not var (pieces, cuts))
        {
            return null;
        }

        Vec axisAt = Vec.Of(surface.Origin), d = Vec.Of(surface.Direction);
        int turns = Math.Max(1, (int)Math.Ceiling(((box.U1 - box.U0) / (Math.PI / 2)) - 1e-9));
        var uBreaks = new double[turns + 1];
        for (int i = 0; i <= turns; i++)
        {
            uBreaks[i] = i == turns ? box.U1 : box.U0 + ((box.U1 - box.U0) * i / turns);
        }

        var grid = new Patch[turns, pieces.Count];
        for (int a = 0; a < turns; a++)
        {
            double th0 = uBreaks[a], th1 = uBreaks[a + 1], half = (th1 - th0) / 2, mid = (th0 + th1) / 2, c = Math.Cos(half);
            double c0 = Math.Cos(th0), s0 = Math.Sin(th0), c1 = Math.Cos(th1), s1 = Math.Sin(th1), cm = Math.Cos(mid), sm = Math.Sin(mid);
            // The three linear maps of a circle's quarter: its start, its corner (the end tangents' meeting) and its end
            Vec L0(Vec y) => Rotate(y, d, c0, s0);
            Vec L2(Vec y) => Rotate(y, d, c1, s1);
            Vec L1(Vec y)
            {
                Vec axial = d * d.Dot(y);
                return axial + (Rotate(y - axial, d, cm, sm) * (1 / c));
            }

            for (int b = 0; b < pieces.Count; b++)
            {
                Piece piece = pieces[b];
                int n = piece.Degree;
                Vec r = piece.Anchor - axisAt;
                Vec anchor = axisAt + L0(r);
                Vec[] offsets = [new Vec(0, 0, 0), L1(r) - L0(r), L2(r) - L0(r)];
                Func<Vec, Vec>[] maps = [L0, L1, L2];
                double[] cw = [1, c, 1];
                var vp = new Vec[3 * (n + 1)];
                var vw = new double[vp.Length];
                for (int i = 0; i < 3; i++)
                {
                    for (int j = 0; j <= n; j++)
                    {
                        vp[(i * (n + 1)) + j] = offsets[i] + maps[i](piece.Poles[j]);
                        vw[(i * (n + 1)) + j] = cw[i] * piece.Weights[j];
                    }
                }

                double blur = piece.Blur + (16 * Bernstein.Unit * (axisAt.Size + (2 * r.Size) + piece.Scale));
                grid[a, b] = new Patch(anchor, vp, vw, 2, n, (th0, th1, piece.T0, piece.T1), blur);
            }
        }

        return new Build(uBreaks, [.. pieces.Select(p => p.T0), pieces[^1].T1], grid, [], cuts);
    }

    // ---- Evaluating it

    private static int Locate(double[] breaks, double x)
    {
        int lo = 0, hi = breaks.Length - 2;
        while (lo < hi)
        {
            int mid = (lo + hi + 1) >> 1;
            if (breaks[mid] <= x)
            {
                lo = mid;
            }
            else
            {
                hi = mid - 1;
            }
        }

        return lo;
    }

    /// <summary>The track point taken into S′'s box (periodic directions wrapped, the rest clamped).</summary>
    internal (double U, double V) Into(double u, double v)
    {
        if (Periods is { } p)
        {
            if (p.U > 0)
            {
                u = UMin + Mod(u - UMin, p.U);
            }

            if (p.V > 0)
            {
                v = VMin + Mod(v - VMin, p.V);
            }
        }

        return (Math.Clamp(u, UMin, UMax), Math.Clamp(v, VMin, VMax));
    }

    private static double Mod(double x, double p)
    {
        double r = x % p;
        return r < 0 ? r + p : r;
    }

    /// <summary>
    /// The surface's point at the track point (u, v), from <see cref="Reference"/>, and its first and second derivatives
    /// along the track (an offset's second derivatives are its basis's: used only as Newton's guide). Normal: the unit
    /// normal of the basis there (the offset's direction), or nought where it isn't defined.
    /// </summary>
    internal void Evaluate(double u, double v, out Vec p, out Vec pu, out Vec pv, out Vec puu, out Vec puv, out Vec pvv, out Vec normal)
    {
        (u, v) = Into(u, v);
        int i = Locate(UBreaks, u), j = Locate(VBreaks, v);
        Patch patch = Grid[i, j];
        double du = patch.U1 - patch.U0, dv = patch.V1 - patch.V0;
        double s = Math.Clamp((u - patch.U0) / du, 0, 1), t = Math.Clamp((v - patch.V0) / dv, 0, 1);
        patch.Evaluate(s, t, out Vec x, out Vec xs, out Vec xt, out Vec xss, out Vec xst, out Vec xtt);
        p = Shifts[(i * Grid.GetLength(1)) + j] + x;
        pu = xs * (1 / du);
        pv = xt * (1 / dv);
        puu = xss * (1 / (du * du));
        puv = xst * (1 / (du * dv));
        pvv = xtt * (1 / (dv * dv));
        Vec w = pu.Cross(pv);
        double length = w.Length;
        normal = length > 0 ? w * (1 / length) : default;
        if (!IsOffset)
        {
            return;
        }

        if (!(length > 0))
        {
            p = new Vec(double.NaN, double.NaN, double.NaN);
            return;
        }

        // O = S + dN; N_u = (W_u − N(N·W_u)) / |W|, W_u = S_uu × S_v + S_u × S_uv
        Vec wu = puu.Cross(pv) + pu.Cross(puv), wv = puv.Cross(pv) + pu.Cross(pvv);
        Vec nu = (wu - (normal * normal.Dot(wu))) * (1 / length), nv = (wv - (normal * normal.Dot(wv))) * (1 / length);
        p += normal * Offset;
        pu += nu * Offset;
        pv += nv * Offset;
    }

    /// <summary>
    /// Bounds on the second derivatives of S′ along the track over the rectangle [u0, u1] × [v0, v1] (taken into the box),
    /// from each patch's part there: <see cref="Bend"/> of a track direction (du, dv) bounds |S″| along it; for an offset
    /// the normal's too, |N_ee| ≤ 2|D_ee| / |D| + 6|D_e|² / |D|², D the basis's normal polynomial.
    /// </summary>
    internal Bend BendOver(double u0, double u1, double v0, double v1)
    {
        double suu = 0, suv = 0, svv = 0, du = 0, dv = 0, duu = 0, duv = 0, dvv = 0, dMin = double.MaxValue;
        foreach (var (patch, pa0, pa1, pb0, pb1) in Parts(u0, u1, v0, v1))
        {
            // A part of no width (a track along u or v) is widened a little, so an offset's normal over it is bounded
            // (over a line of the patch its normal polynomial says nothing); its bounds hold over the line all the more
            var (a0, a1) = Widened(pa0, pa1);
            var (b0, b1) = Widened(pb0, pb1);
            Patch part = patch.Restricted(a0, a1, b0, b1);
            double wu = (patch.U1 - patch.U0) * (a1 - a0), wv = (patch.V1 - patch.V0) * (b1 - b0);
            double iu = wu > 0 ? 1 / wu : 0, iv = wv > 0 ? 1 / wv : 0;
            PatchBounds b = part.Bounds();
            suu = Math.Max(suu, b.Suu * iu * iu);
            suv = Math.Max(suv, b.Suv * iu * iv);
            svv = Math.Max(svv, b.Svv * iv * iv);
            if (IsOffset)
            {
                NormalInfo n = part.Normal();
                if (!n.Valid)
                {
                    dMin = 0;
                    continue;
                }

                du = Math.Max(du, n.Ds * iu);
                dv = Math.Max(dv, n.Dt * iv);
                duu = Math.Max(duu, n.Dss * iu * iu);
                duv = Math.Max(duv, n.Dst * iu * iv);
                dvv = Math.Max(dvv, n.Dtt * iv * iv);
                dMin = Math.Min(dMin, n.DMin);
            }
        }

        return new Bend(suu, suv, svv, IsOffset ? Math.Abs(Offset) : 0, du, dv, duu, duv, dvv, IsOffset ? dMin : double.MaxValue);
    }

    private static (double A, double B) Widened(double a, double b)
    {
        const double least = 1.0 / (1 << 20);
        if (b - a >= least)
        {
            return (a, b);
        }

        double middle = (a + b) / 2;
        double lo = Math.Clamp(middle - (least / 2), 0, 1 - least);
        return (lo, lo + least);
    }

    /// <summary>The patches the track rectangle meets, each with the part of its own parameters met (periodic directions
    /// wrapped, so a rectangle across the seam meets both ends).</summary>
    internal IEnumerable<(Patch Patch, double A0, double A1, double B0, double B1)> Parts(double u0, double u1, double v0, double v1)
    {
        foreach (var (ua, ub) in Wrapped(u0, u1, Periods?.U ?? 0, UMin, UMax))
        {
            foreach (var (va, vb) in Wrapped(v0, v1, Periods?.V ?? 0, VMin, VMax))
            {
                int i0 = Locate(UBreaks, ua), i1 = Locate(UBreaks, ub), j0 = Locate(VBreaks, va), j1 = Locate(VBreaks, vb);
                for (int i = i0; i <= i1; i++)
                {
                    for (int j = j0; j <= j1; j++)
                    {
                        Patch p = Grid[i, j];
                        double du = p.U1 - p.U0, dv = p.V1 - p.V0;
                        double a0 = Math.Clamp((ua - p.U0) / du, 0, 1), a1 = Math.Clamp((ub - p.U0) / du, 0, 1);
                        double b0 = Math.Clamp((va - p.V0) / dv, 0, 1), b1 = Math.Clamp((vb - p.V0) / dv, 0, 1);
                        yield return (p, a0, Math.Max(a0, a1), b0, Math.Max(b0, b1));
                    }
                }
            }
        }
    }

    // [a, b] as ranges within [min, max]: wrapped round a period where there is one, else clamped
    private static List<(double A, double B)> Wrapped(double a, double b, double period, double min, double max)
    {
        if (period > 0 && b - a < period)
        {
            double shift = Math.Floor((a - min) / period) * period;
            a -= shift;
            b -= shift;
            if (b > max)
            {
                return [(a, max), (min, Math.Min(max, b - period))];
            }

            return [(a, b)];
        }

        return [(Math.Clamp(a, min, max), Math.Clamp(Math.Max(a, b), min, max))];
    }
}

/// <summary>Bounds on a surface's second derivatives along the track over a rectangle (see
/// <see cref="FreeformSurface.BendOver"/>).</summary>
internal readonly record struct Bend(double Suu, double Suv, double Svv, double Offset, double Du, double Dv, double Duu, double Duv, double Dvv, double DMin)
{
    /// <summary>A bound on |S″| along the track direction (du, dv) per unit of the direction's own parameter; +∞ where an
    /// offset's normal can't be bounded.</summary>
    internal double Along(double du, double dv)
    {
        double au = Math.Abs(du), av = Math.Abs(dv);
        double s = (Suu * au * au) + (2 * Suv * au * av) + (Svv * av * av);
        if (Offset == 0)
        {
            return s;
        }

        if (!(DMin > 0))
        {
            return double.PositiveInfinity;
        }

        double dee = (Duu * au * au) + (2 * Duv * au * av) + (Dvv * av * av), de = (Du * au) + (Dv * av);
        return s + (Offset * ((2 * dee / DMin) + (6 * de * de / (DMin * DMin))));
    }
}
