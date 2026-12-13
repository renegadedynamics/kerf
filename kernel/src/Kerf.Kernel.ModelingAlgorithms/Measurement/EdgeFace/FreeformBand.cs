// Kerf: the distance band of a freeform surface (B-spline, Bézier, extrusion, revolution, offset), certified by
// subdivision with second-order bounds (decision 89608).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Intersection.EdgeFace;

/// <summary>The side of a surface a point lies on and its distance from it: what the meetings need of a face's surface.</summary>
internal interface ISurfaceSide
{
    /// <summary>The signed distance (positive on the side the surface's own normal points to, for a freeform surface).</summary>
    double Signed(Vec p);

    /// <summary>The distance from the surface.</summary>
    double Distance(Vec p);
}

/// <summary>
/// The band of a freeform face's surface S′ (decision 89608): the curve's points within T of S′ are in, none further than
/// 1.03T. A piece is out where every cell of S′ (a patch, or a part of one) lies further than T from its hull (support
/// functions along the boxes' axes, the line between the centroids and the cell's normal; an offset cell is its basis's
/// hull moved along its normal cone); in where its ends' feet on S′, joined by a straight track in the surface's
/// parameters, keep the curve within 1.03T: |C(s) − S(p(s))| ≤ max(|f(0)|, |f(1)|) + (|C″| + |S″ along the track|) / 8,
/// the track within one C1 region (or across a periodic seam); else it is halved.
/// </summary>
internal sealed class FreeformBand : BandTest<FreeformBand.State>, ISurfaceSide
{
    private const double U = Bernstein.Unit;

    // The angle kept clear of a right angle when a piece's tangents and the surface's normals are judged transversal
    private const double Margin = 1e-3;

    // The most cells one judgement of a piece's sign compares before it gives up (near a pole, say)
    private const int JudgeCells = 512;

    // The most cells kept with one surface
    private const long MaxKept = 20_000;

    // The work units of a step here, at about what it costs beside a halving of decision 89605 (1 to 2 µs a unit): a search
    // on a patch for a foot, a cell's parts made (a cell compared is a glance)
    private const int FootUnits = 3, MakeUnits = 16, MakeOffsetUnits = 64;

    private readonly FreeformSurface _s;
    private readonly double _lower, _upper;
    private readonly Work _work;
    private readonly Vec _ref;
    private readonly List<Cell> _roots;
    private readonly double _surfaceSlack;
    private (double U, double V)? _last;

    // Whether the last foot found came from a part shown to be one sheet (its side can be read)
    private bool _footSure = true;

    // The cells whose parts this call has asked for (each counted as made the first time)
    private readonly HashSet<Cell> _asked = new(ReferenceEqualityComparer.Instance);

    internal FreeformBand(FreeformSurface surface, double lower, double upper, Work work)
    {
        _s = surface;
        _lower = lower;
        _upper = upper;
        _work = work;
        _ref = surface.Reference;
        // The cells and their quarters are kept with the surface (kept with the face's data), so later calls share them
        _roots = surface.Cells as List<Cell> ?? [.. surface.Patches.Select((p, k) => MakeCell(p, k, (0, 1, 0, 1)))];
        surface.Cells ??= _roots;
        double d = Math.Abs(surface.Offset);
        // Evaluating S′ rounds a few units of its coordinates' size (an offset's normal a few more of its distance)
        _surfaceSlack = surface.Blur + (64 * U * (surface.Size + (16 * d)));
    }

    internal bool Natural => _s.Natural;

    internal FreeformSurface Surface => _s;

    // ---- Cells

    /// <summary>A part of a patch with its hull taken from the band's reference point, and its normal cone where needed.</summary>
    internal sealed class Cell(Patch part, int index, Vec[] points, Vec min, Vec max, Vec center, double radius, double slack)
    {
        private NormalInfo? _normal;

        internal Patch Part { get; } = part;

        internal int Index { get; } = index;

        internal Vec[] Points { get; } = points;

        internal Vec Min { get; } = min;

        internal Vec Max { get; } = max;

        internal Vec Center { get; } = center;

        internal double Radius { get; } = radius;

        internal double Slack { get; } = slack;

        internal NormalInfo Normal => _normal ??= Part.Normal();

        internal void SetNormal(NormalInfo n) => _normal = n;

        /// <summary>The part's range in its patch's own parameters.</summary>
        internal (double A0, double A1, double B0, double B1) Range { get; init; }

        /// <summary>The four quarters, once made (every search of the call shares them).</summary>
        internal Cell[]? Quarters { get; set; }

        /// <summary>The cell's extent along its normal's axis (+∞ where its normals have no cone), once worked out.</summary>
        internal double Thick { get; set; } = -1;

        /// <summary>Whether the part curves gently beside the band's reach (<see cref="Gentle"/>), once worked out.</summary>
        internal bool? Gentle { get; set; }
    }

    private Cell MakeCell(Patch part, int index, (double A0, double A1, double B0, double B1) range)
    {
        Vec shift = _s.Shifts[index] + (part.Anchor - _s.Patches[index].Anchor);
        var points = new Vec[part.Poles.Length];
        var min = new Vec(double.MaxValue, double.MaxValue, double.MaxValue);
        var max = new Vec(double.MinValue, double.MinValue, double.MinValue);
        Vec sum = default;
        for (int k = 0; k < points.Length; k++)
        {
            Vec q = shift + part.Poles[k];
            points[k] = q;
            min = Vec.Min(min, q);
            max = Vec.Max(max, q);
            sum += q;
        }

        Vec center = sum * (1.0 / points.Length);
        double radius = points.Max(q => (q - center).Length);
        double slack = part.Blur + (64 * U * (min.Size + max.Size + part.Scale));
        if (_s.IsOffset)
        {
            // The offset's points: the basis's moved |d| along a unit normal within the cell's cone, so the box grows by
            // the cone's reach along each axis, and the centre moves along its axis
            double d = Math.Abs(_s.Offset);
            NormalInfo n = part.Normal();
            double sign = _s.Offset >= 0 ? 1 : -1;
            Vec x = new(1, 0, 0), y = new(0, 1, 0), z = new(0, 0, 1);
            min -= new Vec(d * ConeSupport(n, x * -sign), d * ConeSupport(n, y * -sign), d * ConeSupport(n, z * -sign));
            max += new Vec(d * ConeSupport(n, x * sign), d * ConeSupport(n, y * sign), d * ConeSupport(n, z * sign));
            if (n.Valid)
            {
                center += n.Axis * _s.Offset;
            }

            slack += 64 * U * d;
            var cell = new Cell(part, index, points, min, max, center, radius, slack) { Range = range };
            cell.SetNormal(n);
            return cell;
        }

        return new Cell(part, index, points, min, max, center, radius, slack) { Range = range };
    }

    private Cell[] Children(Cell c)
    {
        // Making a cell's parts is patch cuts (and an offset's normal cones): counted at what making costs (about 35 µs,
        // 150 µs for an offset, at 1 to 2 µs a unit) the first time a call asks for them, whether made now or kept by an
        // earlier call, so a call's work doesn't depend on what was kept (decision 89605); and again each time they are
        // made again past the kept bound, so no search can outrun the work limit
        bool first = _asked.Add(c);
        if (c.Quarters is { } kept)
        {
            if (first)
            {
                _work.Spend(_work.At, _s.IsOffset ? MakeOffsetUnits : MakeUnits);
            }

            return kept;
        }

        _work.Spend(_work.At, _s.IsOffset ? MakeOffsetUnits : MakeUnits);

        Cell[] made = [.. MakeChildren(c)];
        // Kept up to a bound, so a face met by many curves doesn't grow without end
        if (_s.Kept(made.Length) <= MaxKept)
        {
            c.Quarters = made;
        }

        return made;
    }

    private IEnumerable<Cell> MakeChildren(Cell c)
    {
        Patch root = _s.Patches[c.Index];
        var (a0, a1, b0, b1) = c.Range;
        // Halved along each direction the part is long in (a part at a pole is long only across it: halving it round the
        // pole would make ever more parts all at the pole)
        PatchBounds b = c.Part.Bounds();
        bool alongS = b.Su >= b.Sv / 4, alongT = b.Sv >= b.Su / 4;
        double[] s = alongS ? [a0, (a0 + a1) / 2, a1] : [a0, a1];
        double[] t = alongT ? [b0, (b0 + b1) / 2, b1] : [b0, b1];
        for (int i = 0; i + 1 < s.Length; i++)
        {
            for (int j = 0; j + 1 < t.Length; j++)
            {
                yield return MakeCell(root.Restricted(s[i], s[i + 1], t[j], t[j + 1]), c.Index, (s[i], s[i + 1], t[j], t[j + 1]));
            }
        }
    }

    private double Thickness(Cell c)
    {
        if (c.Thick < 0)
        {
            NormalInfo n = c.Normal;
            if (!n.Valid)
            {
                c.Thick = double.PositiveInfinity;
            }
            else
            {
                var (lo, hi) = Along(c, n.Axis);
                c.Thick = hi - lo + c.Slack;
            }
        }

        return c.Thick;
    }

    /// <summary>A piece's hull: its poles from the band's reference point, their box, centroid and radius.</summary>
    internal readonly record struct Hull(Vec[] Points, Vec Min, Vec Max, Vec Center, double Radius, double Slack)
    {
        internal static Hull Of(Piece p, Vec origin)
        {
            Vec shift = p.Anchor - origin;
            var points = new Vec[p.Poles.Length];
            var min = new Vec(double.MaxValue, double.MaxValue, double.MaxValue);
            var max = new Vec(double.MinValue, double.MinValue, double.MinValue);
            Vec sum = default;
            for (int k = 0; k < points.Length; k++)
            {
                Vec q = shift + p.Poles[k];
                points[k] = q;
                min = Vec.Min(min, q);
                max = Vec.Max(max, q);
                sum += q;
            }

            Vec center = sum * (1.0 / points.Length);
            double radius = points.Max(q => (q - center).Length);
            // The piece's own blur (its making, and an approximation's bound) and the rounding of its cut and shift
            return new Hull(points, min, max, center, radius, p.Blur + (64 * U * (min.Size + max.Size + p.Scale)));
        }
    }

    // The largest of the cone's directions' components along e (unit): 1 within the cone, else the cosine of the angle
    // from e to the cone's nearest direction; 1 where the cone says nothing
    private static double ConeSupport(NormalInfo n, Vec e)
    {
        if (!n.Valid)
        {
            return 1;
        }

        double c = Math.Clamp(n.Axis.Dot(e), -1, 1);
        if (c >= n.CosHalf)
        {
            return 1;
        }

        double sinHalf = Math.Sqrt(Math.Max(0, 1 - (n.CosHalf * n.CosHalf))), sin = Math.Sqrt(Math.Max(0, 1 - (c * c)));
        return Math.Min(1, (c * n.CosHalf) + (sin * sinHalf) + 1e-12);
    }

    // The cell's least and greatest component along the unit direction e
    private (double Min, double Max) Along(Cell c, Vec e)
    {
        double lo = double.MaxValue, hi = double.MinValue;
        foreach (Vec q in c.Points)
        {
            double x = q.Dot(e);
            lo = Math.Min(lo, x);
            hi = Math.Max(hi, x);
        }

        if (_s.IsOffset)
        {
            double d = Math.Abs(_s.Offset);
            Vec toward = _s.Offset >= 0 ? e : e * -1;
            lo -= d * ConeSupport(c.Normal, toward * -1);
            hi += d * ConeSupport(c.Normal, toward);
        }

        return (lo, hi);
    }

    private static (double Min, double Max) Along(Hull h, Vec e)
    {
        double lo = double.MaxValue, hi = double.MinValue;
        foreach (Vec q in h.Points)
        {
            double x = q.Dot(e);
            lo = Math.Min(lo, x);
            hi = Math.Max(hi, x);
        }

        return (lo, hi);
    }

    // The gap along the direction out through each border of the cell (its corners' chord, turned in the plane square to
    // the normal's axis), tilted along the axis by how far the hull lies beyond the cell that way: near the distance
    // between them where the cell is flat, and sound for any direction, as every gap here is
    private double Border(Hull h, Cell c, Vec axis, (double Lo, double Hi) cellAlong, (double Lo, double Hi) hullAlong)
    {
        int m = c.Part.M + 1, rows = c.Part.N + 1;
        Vec[] p = c.Points;
        Vec c00 = p[0], c0m = p[m - 1], cn0 = p[(rows - 1) * m], cnm = p[(rows * m) - 1];
        double above = hullAlong.Lo - cellAlong.Hi, below = cellAlong.Lo - hullAlong.Hi;
        double off = Math.Max(above, below), tilt = above >= below ? off : -off;
        double best = 0;
        foreach (var (a, b) in new[] { (c00, c0m), (c0m, cnm), (cnm, cn0), (cn0, c00) })
        {
            Vec u = (b - a).Cross(axis);
            double length = u.Length;
            if (!(length > 0))
            {
                continue;
            }

            u *= 1 / length;
            if ((c.Center - a).Dot(u) > 0)
            {
                u *= -1;
            }

            double beyond = Along(h, u).Min - Along(c, u).Max;
            if (!(beyond > 0))
            {
                continue;
            }

            Vec e = off > 0 ? (u * beyond) + (axis * tilt) : u;
            e *= 1 / e.Length;
            best = Math.Max(best, Along(h, e).Min - Along(c, e).Max);
        }

        return best;
    }

    /// <summary>A lower bound on the distance between the piece's hull and the cell (their slacks not yet taken off).</summary>
    private double Gap(Hull h, Cell c, double enough)
    {
        double dx = Math.Max(0, Math.Max(c.Min.X - h.Max.X, h.Min.X - c.Max.X));
        double dy = Math.Max(0, Math.Max(c.Min.Y - h.Max.Y, h.Min.Y - c.Max.Y));
        double dz = Math.Max(0, Math.Max(c.Min.Z - h.Max.Z, h.Min.Z - c.Max.Z));
        double gap = Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
        if (gap > enough)
        {
            return gap;
        }

        // Past the boxes, the supports below cost a few µs: a unit (review 5's M2: at a glance a comparison, a face of many
        // small patches ran for minutes within its limit)
        _work.Spend(_work.At);

        Vec d = c.Center - h.Center;
        double length = d.Length;
        if (length > 0)
        {
            d *= 1 / length;
            gap = Math.Max(gap, Along(c, d).Min - Along(h, d).Max);
        }

        if (gap > enough)
        {
            return gap;
        }

        // Along the cell's normal: a flat cell is thin that way
        NormalInfo n = c.Normal;
        if (n.Valid)
        {
            var (cl, ch) = Along(c, n.Axis);
            var (hl, hh) = Along(h, n.Axis);
            gap = Math.Max(gap, Math.Max(cl - hh, hl - ch));
        }

        if (gap > enough)
        {
            return gap;
        }

        // Along the direction between the hulls' nearest points, found by Gilbert's iteration on their difference (the
        // offset's points taken at the cell's axis for the search; the gap itself by the supports, so sound however
        // near the direction is): a cell round a pole, say, that the axes and the centroids can't tell apart
        Vec shift = _s.IsOffset && n.Valid ? n.Axis * _s.Offset : default;
        Vec v = c.Center - h.Center;
        for (int it = 0; it < 24 && v.Length > 0; it++)
        {
            Vec lowC = c.Points[0], highH = h.Points[0];
            double best = double.MaxValue, worst = double.MinValue;
            foreach (Vec q in c.Points)
            {
                double x = q.Dot(v);
                if (x < best)
                {
                    (best, lowC) = (x, q);
                }
            }

            foreach (Vec q in h.Points)
            {
                double x = q.Dot(v);
                if (x > worst)
                {
                    (worst, highH) = (x, q);
                }
            }

            Vec w = lowC + shift - highH, step = v - w;
            double vv = v.Dot(v), gain = v.Dot(step), ss = step.Dot(step);
            if (gain <= 1e-9 * vv || !(ss > 0))
            {
                break;
            }

            v -= step * Math.Min(1, gain / ss);
        }

        double size = v.Length;
        if (size > 0)
        {
            Vec e = v * (1 / size);
            gap = Math.Max(gap, Along(c, e).Min - Along(h, e).Max);
        }

        if (gap > enough)
        {
            return gap;
        }

        // Out past one of its borders, within its tangent plane and beside it (review 4's S1: a curve lying in a tilted flat
        // face, out through its border, was told apart by none of the other directions); last, as it is the dearest (review
        // 5's S4). Any axis is sound for it: without a normal cone (a flat rational cell whose normal's coefficients don't
        // show it, review 5's S1) the corners' diagonals' cross
        Vec axis = n.Valid ? n.Axis : Diagonals(c);
        if (axis.Length > 0)
        {
            gap = Math.Max(gap, Border(h, c, axis, Along(c, axis), Along(h, axis)));
        }

        return gap;
    }

    // The unit cross of a cell's corner diagonals (nought where they are parallel)
    private static Vec Diagonals(Cell c)
    {
        int m = c.Part.M + 1, rows = c.Part.N + 1;
        Vec[] p = c.Points;
        Vec x = (p[(rows * m) - 1] - p[0]).Cross(p[(rows - 1) * m] - p[m - 1]);
        double length = x.Length;
        return length > 0 && double.IsFinite(length) ? x * (1 / length) : default;
    }

    /// <summary>
    /// The cells within <paramref name="level"/> of the hull (by the gaps less both slacks), each larger than twice the
    /// hull (and than <paramref name="finest"/>) halved both ways first, so the cells kept are about the piece's size.
    /// </summary>
    private List<Cell> Near(Hull h, IEnumerable<Cell> from, double level, double finest, bool flat = true) => Near(h, from, level, finest, int.MaxValue, flat)!;

    // Null where more than the most cells were compared (a search given up). Without <paramref name="flat"/>, a flat cell
    // much larger than the piece is quartered too (the cut lemma's D, review 8's S1)
    private List<Cell>? Near(Hull h, IEnumerable<Cell> from, double level, double finest, int most, bool flat = true)
    {
        var near = new List<Cell>();
        var stack = new Stack<Cell>(from);
        int tested = 0;
        while (stack.Count > 0)
        {
            Cell c = stack.Pop();
            tested++;
            if (tested > most)
            {
                return null;
            }

            // Every cell compared is counted as it goes, so no search can outrun the work limit: its boxes compared as a glance
            // (review 4's S2, option B), and its supports, past the boxes, as a unit (in Gap, review 5's M2, option A)
            _work.Glance(_work.At);

            if (Gap(h, c, level + h.Slack + c.Slack) - h.Slack - c.Slack > level)
            {
                continue;
            }

            // A cell much larger than the piece is quartered, unless it is flat beside the band's slack (its extent along its
            // normal a small part of it), where its normal's support bounds the gap as well as its parts' would
            if (c.Radius > 2 * h.Radius && c.Radius > finest && c.Radius > 64 * c.Slack && (!flat || Thickness(c) > Math.Max(level, h.Radius) / 128))
            {
                foreach (Cell child in Children(c))
                {
                    stack.Push(child);
                }
            }
            else
            {
                near.Add(c);
            }
        }

        return near;
    }

    // ---- The band

    internal sealed record State(Piece Piece, Hull Hull, List<Cell> Near);

    internal override State Root(Piece piece) => new(piece, Hull.Of(piece, _ref), [.. _roots]);

    internal override Piece PieceOf(State state) => state.Piece;

    internal override State Restrict(State state, double a, double b)
    {
        Piece part = state.Piece.Restricted(a, b);
        return new State(part, Hull.Of(part, _ref), [.. state.Near]);
    }

    internal override Decision Decide(State state, int depth)
    {
        List<Cell> near = Near(state.Hull, state.Near, _lower, _lower / 16);

        if (near.Count == 0)
        {
            return Decision.Out;
        }

        // The parts' searches start from the cells found here
        state.Near.Clear();
        state.Near.AddRange(near);
        return Witness(state.Piece, state.Hull.Slack) ? Decision.Inside : Decision.Halve;
    }

    // The witness of decision 89608: the ends' feet, a straight track between them within one C1 region, and the bound
    private bool Witness(Piece piece, double slack)
    {
        double margin = slack + _surfaceSlack;
        return Track(piece, margin, _upper) + margin <= _upper;
    }

    /// <summary>
    /// Whether the whole piece is shown to lie within <paramref name="within"/> of S′ (the witness's bound, its evaluation
    /// slacks aside: they are rounding too), so that the signed distance along it never leaves that reach of nought
    /// (review 8's M1: a piece whose ends both read nought may still leave the surface between them, up from one turn of a
    /// ramp to the next, and hide a jump of the signed distance there).
    /// </summary>
    internal bool Lies(Piece piece, double within) => Track(piece, 0, within) <= within;

    // The witness's bound on the distance from the piece to S′ along a straight track in track space between its ends' feet,
    // within one C1 region, less the margin; +∞ where a foot, with the margin, isn't below the upper level
    private double Track(Piece piece, double margin, double upper)
    {
        Vec c0 = (piece.Anchor - _ref) + piece.LocalAt(0), c1 = (piece.Anchor - _ref) + piece.LocalAt(1);
        var (u0, v0, fa) = Foot(c0);
        var (u1, v1, fb) = Foot(c1);

        if (Math.Max(fa, fb) + margin >= upper)
        {
            return double.PositiveInfinity;
        }

        // Across a periodic seam the shorter way round
        if (_s.Periods is { } p)
        {
            if (p.U > 0 && Math.Abs(u1 - u0) > p.U / 2)
            {
                u1 += u1 < u0 ? p.U : -p.U;
            }

            if (p.V > 0 && Math.Abs(v1 - v0) > p.V / 2)
            {
                v1 += v1 < v0 ? p.V : -p.V;
            }
        }

        double lu = Math.Min(u0, u1), hu = Math.Max(u0, u1), lv = Math.Min(v0, v1), hv = Math.Max(v0, v1);
        if (!OneRegion(lu, hu, lv, hv))
        {
            // The second foot again, within the first's region
            var (ru0, ru1, rv0, rv1) = RegionAt(u0, v0);
            (u1, v1, fb) = Project(c1, Math.Clamp(u1, ru0, ru1), Math.Clamp(v1, rv0, rv1), (ru0, ru1, rv0, rv1));
            if (fb + margin >= upper)
            {
                return double.PositiveInfinity;
            }

            (lu, hu, lv, hv) = (Math.Min(u0, u1), Math.Max(u0, u1), Math.Min(v0, v1), Math.Max(v0, v1));
        }

        _work.Spend(_work.At, 2);
        Bend bend = _s.BendOver(lu, hu, lv, hv);
        double along = bend.Along(u1 - u0, v1 - v0);
        return Math.Max(fa, fb) + ((piece.SecondDerivativeBound() + along) / 8);
    }

    // Whether the track rectangle lies within one C1 region (a periodic seam joins the first and last)
    private bool OneRegion(double u0, double u1, double v0, double v1)
    {
        int ru = -1, rv = -1;
        bool wrapsU = _s.Periods is { U: > 0 } && (u0 < _s.UMin || u1 > _s.UMax);
        bool wrapsV = _s.Periods is { V: > 0 } && (v0 < _s.VMin || v1 > _s.VMax);
        foreach (var (patch, _, _, _, _) in _s.Parts(u0, u1, v0, v1))
        {
            if (!Same(ref ru, patch.RegionU, _s.URegions, wrapsU) || !Same(ref rv, patch.RegionV, _s.VRegions, wrapsV))
            {
                return false;
            }
        }

        return true;
    }

    private static bool Same(ref int seen, int region, int[] regions, bool wraps)
    {
        if (seen < 0 || seen == region)
        {
            seen = region;
            return true;
        }

        // Across the seam, the first region and the last are one where the surface is C1 there
        return wraps && ((seen == regions[0] && region == regions[^1]) || (seen == regions[^1] && region == regions[0]));
    }

    private (double U0, double U1, double V0, double V1) RegionAt(double u, double v)
    {
        (u, v) = _s.Into(u, v);
        foreach (var (patch, _, _, _, _) in _s.Parts(u, u, v, v))
        {
            return _s.Region(patch.RegionU, patch.RegionV);
        }

        return (_s.UMin, _s.UMax, _s.VMin, _s.VMax);
    }

    // ---- Feet

    /// <summary>The nearest point found on S′ to p (from the reference point): its track parameters and distance (a point of
    /// S′, so an upper bound on the distance; the nearest where the search finds it).</summary>
    private (double U, double V, double Distance) Foot(Vec p)
    {
        (double U, double V, double Distance) best = (0, 0, double.MaxValue);
        bool sure = true;
        if (_last is var (lu, lv))
        {
            best = Project(p, lu, lv, null);
        }

        var lastBest = best;

        // Every patch's box compared, a glance each (review 5's M2: on a face of many patches this was most of a foot's time,
        // uncounted); only those within the best distance yet are kept and ordered (the farther would be passed by anyway)
        var order = new List<(double Bound, int Index)>();
        for (int k = 0; k < _roots.Count; k++)
        {
            if ((k & 3) == 0)
            {
                _work.Glance(_work.At);
            }

            double bound = BoxBound(_roots[k], p);
            if (bound <= best.Distance)
            {
                order.Add((bound, k));
            }
        }

        order.Sort();
        foreach (var (bound, k) in order)
        {
            if (bound > best.Distance)
            {
                break;
            }

            Patch patch = _roots[k].Part;
            if (_last is not null && best.U >= patch.U0 && best.U <= patch.U1 && best.V >= patch.V0 && best.V <= patch.V1 &&
                OneSheet(_roots[k]) && Trusted(best.Distance) && Gentle(_roots[k]))
            {
                // Newton's search from the last foot ended within the band's reach in this patch, one sheet over the plane
                // square to its normals' axis (OneSheet): its nearest point here is that one. A patch that turns back
                // on itself is searched again (review 4's S3: a foot kept on the far sheet of a fold kept every witness out),
                // and so is one whose foot is further off (review 5's tip2: one sheet by its cone, a patch can still bend back
                // far enough to hold a nearer point), and so is one that curves tighter than the band's reach (review 7's S1: a
                // valley 0.018T round at its bottom kept the warm foot on its far flank, 0.3T off, and read a crossing's side
                // from it)
                continue;
            }

            if (OneSheet(_roots[k]))
            {
                var found = Search(p, _roots[k], null);
                if (Better(found.Distance, true, best.Distance, sure))
                {
                    best = found;
                    sure = true;
                }

                continue;
            }

            // A patch that turns back on itself (review 4's S3): searched part by part, each part one sheet (its normals
            // within a right angle of one axis), Newton kept within it, nearest part first; a part still two sheets at the
            // halving bound or smaller than the tolerance is searched whole, and a foot from it reads no side (review 5's M3)
            bool warm = _last is not null && best.U >= patch.U0 && best.U <= patch.U1 && best.V >= patch.V0 && best.V <= patch.V1;
            bool? warmSure = null;
            SearchSheets(p, _roots[k], 0, ref best, ref sure, warm ? best : null, ref warmSure);
            if (warmSure is { } w && best.U == lastBest.U && best.V == lastBest.V)
            {
                sure = w;
            }
        }

        _last = (best.U, best.V);
        _footSure = sure;
        return best;
    }

    // Whether a part is one sheet, so its nearest point found reads the side: its normals within a right angle of one axis,
    // and the part one to one over the plane square to that axis (review 6's S2: a ramp wound round its axis, every normal
    // within a right angle of it, lay over itself 1.5T apart, and a foot on the far turn read the wrong side); the
    // coefficients taken as nought in either too small to turn them at this tolerance (N1)
    private bool OneSheet(Cell c)
    {
        if (c.Normal is not { Valid: true, CosHalf: > 0 } n || !Negligible(n.Dropped, c))
        {
            return false;
        }

        var (one, dropped) = c.Part.Graph();
        return one && Negligible(dropped, c);
    }

    // Whether coefficients taken as nought, this share of the largest, can only matter within a hundredth of the tolerance:
    // one alone not nought rules within about that share of the part's size of a corner (review 6's N1, so the rule stays
    // sound however large the part beside the tolerance)
    private bool Negligible(double dropped, Cell c) => dropped * 2 * c.Radius <= 0.01 * _lower;

    // Whether the warm foot, on a part one sheet (OneSheet), is taken as the part's nearest point without searching it
    // again: only within the band's reach (review 5's S4: searching it every time doubled a foot's cost on spheres and
    // folds). Further off it is searched, as a part one sheet by its cone can still bend back until two of its sides face
    // each other, and a foot kept on the far one reads the wrong side (review 5's tip2: a crossing read as a touch)
    private bool Trusted(double distance) => distance <= _upper;

    // Whether a warm foot within the band's reach on this part (one to one over the plane square to its normals' axis) reads
    // the side its nearest point does (review 7's S1: a valley whose bottom is 0.018T round held a local nearest point on its
    // far flank, 0.3T off, beside the true one 0.01T off, and read the far flank's side). Either its normals lie within 45° of
    // the axis: two local nearest points of x on opposite sides would lie (d₁ + d₂)·sin α apart across the axis and
    // (d₁ + d₂)·cos α apart along it, a slope over 1 the part's tan α can't make between them, unless the part's projection
    // wraps round x (decision 89608's limit); or it curves gently beside the reach: φ = |S − x|² convex over the part for x
    // within the reach, κ ≤ λmax(S″) / σ²min(J) with κ·1.03T < 1, as the cut lemma's test has it (Convex; a pole's parts,
    // whose cross product comes to nought, never are)
    private bool Gentle(Cell c) => c.Gentle ??= c.Normal is { Valid: true } n && n.CosHalf > Math.Sqrt(0.5) || Convex([c], _upper + c.Slack + _surfaceSlack, whole: false);

    // Whether a foot found is better than the best yet: nearer, but within the surface's rounding of it a foot whose side
    // can be read is preferred (a pole is shared by the patches round it, and their feet there differ by rounding)
    private bool Better(double found, bool foundSure, double best, bool bestSure) =>
        foundSure == bestSure ? found < best : foundSure ? found <= best + _surfaceSlack : found < best - _surfaceSlack;

    // The most halvings of a patch that turns back on itself, looking for one-sheet parts
    private const int SheetDepth = 16;

    // The parts of a cell down to single sheets, nearest first and only those whose boxes are within the best distance yet
    private void SearchSheets(Vec p, Cell c, int depth, ref (double U, double V, double Distance) best, ref bool sure,
        (double U, double V, double Distance)? warm, ref bool? warmSure)
    {
        bool one = OneSheet(c);
        if (one || depth >= SheetDepth || c.Radius <= _lower)
        {
            var within = Rectangle(c);
            if (warm is var (wu, wv, wd) && wu >= within.U0 && wu <= within.U1 && wv >= within.V0 && wv <= within.V1)
            {
                // The warm foot lies in this part: its side is as sure as the part is one sheet, and it may be taken as the
                // part's nearest point (Trusted)
                warmSure = (warmSure ?? false) || one;
                if (one && Trusted(wd) && Gentle(c))
                {
                    return;
                }
            }

            var found = Search(p, c, within);
            if (Better(found.Distance, one, best.Distance, sure))
            {
                best = found;
                sure = one;
            }

            return;
        }

        foreach (var (b, part) in Children(c).Select(x => (BoxBound(x, p), x)).OrderBy(x => x.Item1).ToList())
        {
            if (b > best.Distance && !(warm is var (wu, wv, _) && Holds(part, wu, wv)))
            {
                continue;
            }

            SearchSheets(p, part, depth + 1, ref best, ref sure, warm, ref warmSure);
        }
    }

    // A part's rectangle in track parameters
    private (double U0, double U1, double V0, double V1) Rectangle(Cell c)
    {
        Patch root = _s.Patches[c.Index];
        var (a0, a1, b0, b1) = c.Range;
        return (root.U0 + (a0 * (root.U1 - root.U0)), root.U0 + (a1 * (root.U1 - root.U0)), root.V0 + (b0 * (root.V1 - root.V0)), root.V0 + (b1 * (root.V1 - root.V0)));
    }

    private bool Holds(Cell c, double u, double v)
    {
        var (u0, u1, v0, v1) = Rectangle(c);
        return u >= u0 && u <= u1 && v >= v0 && v <= v1;
    }

    private static double BoxBound(Cell c, Vec p)
    {
        double dx = Math.Max(0, Math.Max(c.Min.X - p.X, p.X - c.Max.X));
        double dy = Math.Max(0, Math.Max(c.Min.Y - p.Y, p.Y - c.Max.Y));
        double dz = Math.Max(0, Math.Max(c.Min.Z - p.Z, p.Z - c.Max.Z));
        return Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
    }

    // The best of nine samples of the cell's track rectangle, then Newton from there (within the rectangle where given):
    // about a halving's work, an offset's more, counted so
    private (double U, double V, double Distance) Search(Vec p, Cell cell, (double U0, double U1, double V0, double V1)? within)
    {
        _work.Spend(_work.At, _s.IsOffset ? 2 * FootUnits : FootUnits);
        Patch patch = cell.Part;
        double u0 = within?.U0 ?? patch.U0, u1 = within?.U1 ?? patch.U1, v0 = within?.V0 ?? patch.V0, v1 = within?.V1 ?? patch.V1;
        double su = (u0 + u1) / 2, sv = (v0 + v1) / 2, sd = double.MaxValue;
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                double s = (i + 0.5) / 3, t = (j + 0.5) / 3;
                double u = u0 + (s * (u1 - u0)), v = v0 + (t * (v1 - v0));
                double d = (Point(u, v) - p).Length;
                if (d < sd)
                {
                    (su, sv, sd) = (u, v, d);
                }
            }
        }

        return Project(p, su, sv, within);
    }

    private Vec Point(double u, double v)
    {
        _s.Evaluate(u, v, out Vec q, out _, out _, out _, out _, out _, out _);
        return q;
    }

    /// <summary>Newton's search for the nearest point of S′ to p from (u, v), kept within the rectangle where given (else
    /// within S′'s box, periodic directions wrapped); damped, falling back to Gauss–Newton where the full step isn't a
    /// descent.</summary>
    private (double U, double V, double Distance) Project(Vec p, double u, double v, (double U0, double U1, double V0, double V1)? within)
    {
        (u, v) = Keep(u, v, within);
        _s.Evaluate(u, v, out Vec q, out Vec qu, out Vec qv, out Vec quu, out Vec quv, out Vec qvv, out _);
        double best = (q - p).Length;
        for (int it = 0; it < 32; it++)
        {
            Vec r = q - p;
            double gu = r.Dot(qu), gv = r.Dot(qv);
            double a = qu.Dot(qu), b = qu.Dot(qv), c = qv.Dot(qv);
            if (!_s.IsOffset)
            {
                double a2 = a + r.Dot(quu), b2 = b + r.Dot(quv), c2 = c + r.Dot(qvv);
                if (a2 > 0 && (a2 * c2) - (b2 * b2) > 1e-12 * a2 * c2)
                {
                    (a, b, c) = (a2, b2, c2);
                }
            }

            double det = (a * c) - (b * b);
            if (!(det > 0) || !double.IsFinite(det))
            {
                // Degenerate (a pole): a gradient step on each parameter alone
                double su = a > 0 ? -gu / a : 0, sv = c > 0 ? -gv / c : 0;
                (a, b, c, det) = (1, 0, 1, 1);
                gu = -su;
                gv = -sv;
            }

            double du = -((c * gu) - (b * gv)) / det, dv = -((a * gv) - (b * gu)) / det;
            if (Math.Abs(du) <= 1e-15 * (1 + Math.Abs(u)) && Math.Abs(dv) <= 1e-15 * (1 + Math.Abs(v)))
            {
                // Converged: no step left to take
                break;
            }

            bool moved = false;
            for (int k = 0; k < 12; k++)
            {
                var (nu, nv) = Keep(u + du, v + dv, within);
                _s.Evaluate(nu, nv, out Vec nq, out Vec nqu, out Vec nqv, out Vec nquu, out Vec nquv, out Vec nqvv, out _);
                double d = (nq - p).Length;
                if (d < best)
                {
                    moved = Math.Abs(nu - u) > 1e-15 * (1 + Math.Abs(u)) || Math.Abs(nv - v) > 1e-15 * (1 + Math.Abs(v));
                    (u, v, q, qu, qv, quu, quv, qvv, best) = (nu, nv, nq, nqu, nqv, nquu, nquv, nqvv, d);
                    break;
                }

                du /= 2;
                dv /= 2;
            }

            if (!moved)
            {
                break;
            }
        }

        return (u, v, best);
    }

    private (double U, double V) Keep(double u, double v, (double U0, double U1, double V0, double V1)? within) =>
        within is var (u0, u1, v0, v1) ? (Math.Clamp(u, u0, u1), Math.Clamp(v, v0, v1)) : _s.Into(u, v);

    // ---- The side and the distance

    /// <summary>The distance from S′ (to a point found on it: the nearest where the search finds it).</summary>
    public double Distance(Vec p) => Foot(p - _ref).Distance;

    /// <summary>(p − q)·N(q), q the foot found and N the surface's normal there (at a foot on S′'s border, the side of the
    /// tangent plane); NaN where the foot lies on a part not shown to be one sheet, whose side can't be read.</summary>
    public double Signed(Vec p)
    {
        Vec x = p - _ref;
        var (u, v, _) = Foot(x);
        if (!_footSure)
        {
            // A foot on a part not shown to be one sheet (a fold's tip): its side can't be read (review 5's M3)
            return double.NaN;
        }

        _s.Evaluate(u, v, out Vec q, out Vec qu, out Vec qv, out _, out _, out _, out Vec n);
        double speed = qu.Length + qv.Length;
        if (n.Length == 0 || !(qu.Cross(qv).Length > 1e-12 * speed * speed))
        {
            // At a pole (or within rounding of one, where the normal's direction is noise): the normal a little way in
            // towards the box's middle
            double mu = (_s.UMin + _s.UMax) / 2, mv = (_s.VMin + _s.VMax) / 2;
            if (mu == u && mv == v)
            {
                // A pole at the box's middle (an apex within it): in towards a corner instead (review 5's N3)
                mu = _s.UMax;
            }

            _s.Evaluate(u + (1e-6 * (mu - u)), v + (1e-6 * (mv - v)), out _, out _, out _, out _, out _, out _, out n);
        }

        return (x - q).Dot(n);
    }

    // ---- The sign walk

    /// <summary>What is known of the signed distance's sign over a piece.</summary>
    internal enum Judged
    {
        /// <summary>Nothing yet: halve.</summary>
        Unknown,

        /// <summary>The piece doesn't meet S′: one sign throughout.</summary>
        Apart,

        /// <summary>Every tangent of the piece and every normal at the feet it may have are transversal, one way: the signed
        /// distance is monotone along it.</summary>
        Monotone,
    }

    // The cells the last judgement compared within its reach (null where it gave up before them)
    private List<Cell>? _judgedNear;

    /// <summary>
    /// Whether the cells the last <see cref="Judge"/> compared within its reach (every foot of the piece's points lies on
    /// one) are at most a few dozen and one piece in track parameters (<see cref="Joined"/>; review 7's M1): the signed
    /// distance is then continuous along the piece (decision 89608). Where they aren't (a ramp's two turns, both near), the
    /// nearest point may jump from one to the other without the signed distance passing nought.
    /// </summary>
    internal bool JudgedJoined() => _judgedNear is { } near && near.Count <= RegionCells && Joined(near);

    /// <summary>
    /// As <see cref="JudgedJoined"/>, for a piece read by its ends' signs alone (past the walk's bound, or at the depth
    /// limit), not judged: the cells within reach of every foot of its points, made down to twice the reach only (a pole's
    /// fan made finer is hundreds), up to a few thousand compared.
    /// </summary>
    internal bool NearJoined(Piece piece, double middleDistance)
    {
        Hull h = Hull.Of(piece, _ref);
        double reach = middleDistance + (2 * h.Radius) + h.Slack;
        return Near(h, _roots, reach, 2 * reach, 8 * JudgeCells) is { } near && near.Count <= RegionCells && Joined(near);
    }

    /// <summary>What is known of the sign of the signed distance over the piece (the exact curve within its blur).</summary>
    internal Judged Judge(Piece piece, double middleDistance)
    {
        _judgedNear = null;
        Hull h = Hull.Of(piece, _ref);
        if (Near(h, _roots, 0, 0, JudgeCells) is not { } touching)
        {
            return Judged.Unknown;
        }

        if (touching.Count == 0)
        {
            return Judged.Apart;
        }

        var (axis, cosHalf, ok) = Hodograph(piece);
        if (!ok)
        {
            return Judged.Unknown;
        }

        // Every foot of the piece's points lies on a cell within the furthest point's distance
        double reach = middleDistance + (2 * h.Radius) + h.Slack;
        if (Near(h, _roots, reach, reach / 4, JudgeCells) is not { } near)
        {
            return Judged.Unknown;
        }

        _judgedNear = near;

        double tHalf = Math.Acos(Math.Clamp(cosHalf, -1, 1));
        int sign = 0;
        foreach (Cell c in near)
        {
            NormalInfo n = c.Normal;
            if (!n.Valid || !Negligible(n.Dropped, c))
            {
                return Judged.Unknown;
            }

            double between = Math.Acos(Math.Clamp(axis.Dot(n.Axis), -1, 1)), nHalf = Math.Acos(Math.Clamp(n.CosHalf, -1, 1));
            int s = between + tHalf + nHalf < (Math.PI / 2) - Margin ? 1 : between - tHalf - nHalf > (Math.PI / 2) + Margin ? -1 : 0;
            if (s == 0 || (sign != 0 && s != sign))
            {
                return Judged.Unknown;
            }

            sign = s;
        }

        return Judged.Monotone;
    }

    // The cone holding the piece's tangent directions: of the coefficients of H′w − Hw′ (an approximation's widened by its
    // derivative's bound, 4·Approx in the piece's parameter)
    private static (Vec Axis, double CosHalf, bool Ok) Hodograph(Piece piece)
    {
        int n = piece.Degree;
        if (n < 1)
        {
            return (default, -1, false);
        }

        Vec p0 = piece.Poles[0];
        var h = new Vec[n + 1];
        for (int k = 0; k <= n; k++)
        {
            h[k] = (piece.Poles[k] - p0) * piece.Weights[k];
        }

        int r = (2 * n) - 1;
        var g = new Vec[r + 1];
        var mag = new double[r + 1];
        for (int i = 0; i < n; i++)
        {
            Vec dh = (h[i + 1] - h[i]) * n;
            double dw = n * (piece.Weights[i + 1] - piece.Weights[i]);
            for (int j = 0; j <= n; j++)
            {
                double f = Binomial(n - 1, i) * Binomial(n, j) / Binomial(r, i + j);
                g[i + j] += ((dh * piece.Weights[j]) - (h[j] * dw)) * f;
                mag[i + j] += ((dh.Length * piece.Weights[j]) + (h[j].Length * Math.Abs(dw))) * f;
            }
        }

        Vec sum = default;
        foreach (Vec x in g)
        {
            sum += x;
        }

        double length = sum.Length;
        if (!(length > 0))
        {
            return (default, -1, false);
        }

        Vec axis = sum * (1 / length);
        double gamma = 16 * (r + 8) * U, cosMin = 1, low = double.MaxValue;
        double wMax = piece.Weights.Max(), scale = piece.Scale * wMax;
        for (int k = 0; k <= r; k++)
        {
            double along = axis.Dot(g[k]), e = gamma * (mag[k] + scale);
            if (!(along > e))
            {
                return (default, -1, false);
            }

            cosMin = Math.Min(cosMin, (along - e) / (g[k].Length + e));
            low = Math.Min(low, along - e);
        }

        double half = Math.Acos(Math.Clamp(cosMin, -1, 1));
        if (piece.Approx > 0)
        {
            // C′ = g / w²: its length at least low / wMax²; the exact curve's within 4·Approx of it
            double speed = low / (wMax * wMax), error = 4 * piece.Approx;
            if (!(error < speed))
            {
                return (default, -1, false);
            }

            half += Math.Asin(error / speed);
        }

        return (axis, Math.Cos(Math.Min(Math.PI, half + 1e-12)), half < Math.PI / 2);
    }

    private static double Binomial(int n, int k)
    {
        double c = 1;
        for (int i = 1; i <= k; i++)
        {
            c = c * (n - k + i) / i;
        }

        return c;
    }

    // ---- The cut lemma on a trimmed face

    /// <summary>
    /// Whether, for every point x of the piece (the exact curve within its blur), S′ ∩ B(x, 1.06T) is connected (decision
    /// 89608): the cells within 1.06T of the piece span a parameter rectangle D within one C1 region, over which
    /// φ = |S − x|² is convex, its Hessian 2(JᵀJ + (S − x)·S″) positive: in parameters scaled by the largest speeds αU, αV,
    /// σ²min(J) ≥ (|S_u × S_v|min / αUαV)² / 2 and |(S − x)·S″[h, h]| ≤ 1.06T·λmax of S″'s bound. The sublevel set
    /// {φ ≤ (1.06T)²} is then convex in D, so connected; halved while it can't be told, up to a limit.
    /// </summary>
    internal bool Connected(Piece piece, double radius, int depth)
    {
        _work.Spend(_work.At);
        Hull h = Hull.Of(piece, _ref);
        List<Cell> near = Near(h, _roots, radius, radius / 2);
        if (near.Count == 0)
        {
            return true;
        }

        if (Convex(near, radius + h.Slack + _surfaceSlack, whole: true, h))
        {
            return true;
        }

        // Flat cells far larger than the piece are kept whole, so D may be far wider than the reach, and the Hessian's bound
        // over the whole of D with it (review 8's S1: cells of 130T on an offset NURBS sphere refused crossings within about
        // 26° of its pole, where the speeds' bound is poor): again with those cells quartered down to the reach
        if (near.Any(c => c.Radius > 2 * radius) && Near(h, _roots, radius, radius / 2, flat: false) is { Count: > 0 } finer &&
            Convex(finer, radius + h.Slack + _surfaceSlack, whole: true, h))
        {
            return true;
        }

        if (depth >= 24 || h.Radius < radius / 64)
        {
            return false;
        }

        return Connected(piece.Restricted(0, 0.5), radius, depth + 1) && Connected(piece.Restricted(0.5, 1), radius, depth + 1);
    }

    // The most cells near a piece whose joins are compared (the test is quadratic in them; a curve lying along a face of many
    // small patches keeps hundreds near a long piece): past it the piece is halved by the walk, as unknown
    private const int RegionCells = 64;

    // Whether φ = |S − x|² is convex over D, the cells' rectangles' box, for x within the reach of S′. With
    // <paramref name="whole"/>, its Hessian's (S − x)·S″ term is bounded by |S − x| over the whole of D, the reach plus how far
    // S moves over D, so the sublevel set within the reach is convex, so connected (review 7's M1: bounded by the reach alone,
    // a ramp's two turns 2T apart, both in D, passed, though the sublevel set is two pieces, one on each turn: the bound held
    // only on the sublevel set itself). Without, by the reach alone: the curvature beside the reach (κ·reach < 1, for Gentle)
    private bool Convex(List<Cell> cells, double reach, bool whole, Hull? piece = null)
    {
        // D: the cells' rectangles' box (the shorter way round a periodic direction)
        var (u0, u1) = Span(cells.Select(c => (c.Part.U0, c.Part.U1)), _s.Periods?.U ?? 0, _s.UMin);
        var (v0, v1) = Span(cells.Select(c => (c.Part.V0, c.Part.V1)), _s.Periods?.V ?? 0, _s.VMin);
        if (!OneRegion(u0, u1, v0, v1))
        {
            return false;
        }

        double su = 0, sv = 0, cross = double.MaxValue, nu = 0, nv = 0, dMin = double.MaxValue;
        // S′ over D lies in the box of its parts' poles (an offset's moved |d| along their normal cones), for the whole bound
        var lo = new Vec(double.MaxValue, double.MaxValue, double.MaxValue);
        var hi = new Vec(double.MinValue, double.MinValue, double.MinValue);
        foreach (var (patch, a0, a1, b0, b1) in _s.Parts(u0, u1, v0, v1))
        {
            Patch part = patch.Restricted(a0, a1, b0, b1);
            double wu = (patch.U1 - patch.U0) * (a1 - a0), wv = (patch.V1 - patch.V0) * (b1 - b0);
            if (!(wu > 0) || !(wv > 0))
            {
                continue;
            }

            PatchBounds b = part.Bounds();
            NormalInfo n = part.Normal();
            if (whole)
            {
                var (plo, phi) = part.Box();

                if (_s.IsOffset)
                {
                    double d = Math.Abs(_s.Offset), sign = _s.Offset >= 0 ? 1 : -1;
                    Vec x = new(1, 0, 0), y = new(0, 1, 0), z = new(0, 0, 1);
                    plo -= new Vec(d * ConeSupport(n, x * -sign), d * ConeSupport(n, y * -sign), d * ConeSupport(n, z * -sign));
                    phi += new Vec(d * ConeSupport(n, x * sign), d * ConeSupport(n, y * sign), d * ConeSupport(n, z * sign));
                }

                lo = Vec.Min(lo, plo);
                hi = Vec.Max(hi, phi);
            }

            if (!n.Valid || !(n.CrossMin > 0))
            {
                return false;
            }

            su = Math.Max(su, b.Su / wu);
            sv = Math.Max(sv, b.Sv / wv);
            cross = Math.Min(cross, n.CrossMin / (wu * wv));
            nu = Math.Max(nu, n.Ds / wu);
            nv = Math.Max(nv, n.Dt / wv);
            dMin = Math.Min(dMin, n.DMin);
        }

        if (!(su > 0) || !(sv > 0) || !(cross > 0) || cross == double.MaxValue)
        {
            return false;
        }

        if (_s.IsOffset)
        {
            // O_e = S_e + d·N_e, |N_e| ≤ |D_e| / |D|: the speeds grow and the cross product shrinks by at most these
            double d = Math.Abs(_s.Offset), ne = nu / dMin, nf = nv / dMin;
            cross -= (d * ((ne * sv) + (su * nf))) + (d * d * ne * nf);
            su += d * ne;
            sv += d * nf;
            if (!(cross > 0))
            {
                return false;
            }
        }

        if (whole)
        {
            // |S(p) − x| ≤ |S(p₀) − x| + |S(p) − S(p₀)|, p₀ a place of D within the reach (else the sublevel set is empty),
            // and S moves at most su·Δu + sv·Δv over D (su and sv per unit of each parameter), nor further than the diagonal of
            // the box S′ over D lies in (review 8's S1: round a pole the speeds' bound runs round the cells' ring, π times
            // further than across it, and crossings within about 26° of an offset NURBS sphere's pole were refused)
            double diagonal = (hi - lo).Length + (64 * U * (lo.Size + hi.Size)), whole2 = reach + Math.Min((su * (u1 - u0)) + (sv * (v1 - v0)), double.IsFinite(diagonal) ? diagonal : double.PositiveInfinity);
            if (piece is { } ph && double.IsFinite(diagonal))
            {
                // Or wholly: x within the piece's hull (and its slack), S(p) within the box: the farthest of the box's corners
                // from the hull's points (both convex: the distance is greatest at a vertex of each)
                double far = 0;
                for (int k = 0; k < 8; k++)
                {
                    Vec corner = new Vec((k & 1) == 0 ? lo.X : hi.X, (k & 2) == 0 ? lo.Y : hi.Y, (k & 4) == 0 ? lo.Z : hi.Z) - _ref;
                    foreach (Vec q in ph.Points)
                    {
                        far = Math.Max(far, (corner - q).Length);
                    }
                }

                whole2 = Math.Min(whole2, far + ph.Slack + _surfaceSlack + (64 * U * (lo.Size + hi.Size)));
            }

            reach = whole2;
        }

        Bend bend = _s.BendOver(u0, u1, v0, v1);
        double a = bend.Along(1 / su, 0), c = bend.Along(0, 1 / sv), both = bend.Along(1 / su, 1 / sv);
        double b2 = Math.Max(0, (both - a - c) / 2);
        double lambda = ((a + c) / 2) + Math.Sqrt((((a - c) / 2) * ((a - c) / 2)) + (b2 * b2));
        double sigma2 = cross / (su * sv);
        sigma2 = sigma2 * sigma2 / 2;
        return double.IsFinite(lambda) && reach * lambda * (1 + 1e-9) < sigma2;
    }

    // Whether the cells' rectangles in track parameters are one piece, each touching another: closed rectangles, across a
    // periodic seam or a closed one (a NURBS sphere's, its first and last columns of poles the same), and through a pole (an
    // edge of the parameters whose poles are all one point: the cells round it meet there)
    private bool Joined(List<Cell> cells)
    {
        int n = cells.Count;
        if (n <= 1)
        {
            return true;
        }

        var (pu, pv, poles) = _seams ??= Seams();
        var seen = new bool[n];
        var stack = new Stack<int>();
        stack.Push(0);
        seen[0] = true;
        int reached = 1;
        while (stack.Count > 0)
        {
            Patch a = cells[stack.Pop()].Part;
            double eu = 1e-12 * (1 + Math.Abs(a.U0) + Math.Abs(a.U1)), ev = 1e-12 * (1 + Math.Abs(a.V0) + Math.Abs(a.V1));
            for (int k = 0; k < n; k++)
            {
                Patch b = cells[k].Part;
                if (!seen[k] && ((Touch(a.U0, a.U1, b.U0, b.U1, eu, pu) && Touch(a.V0, a.V1, b.V0, b.V1, ev, pv)) || AtPole(a, b, poles, eu, ev)))
                {
                    seen[k] = true;
                    reached++;
                    stack.Push(k);
                }
            }
        }

        return reached == n;
    }

    private (double U, double V, int Poles)? _seams;

    // The periods by which the track parameters' ends meet (the surface's own, an offset's too, as the offset of a periodic
    // surface is periodic; else, but for an offset, whose basis's normals may differ across it, the length of a direction
    // whose first and last poles across it are the same: a closed seam), and the edges that are poles (bits: u min, u max,
    // v min, v max)
    private (double U, double V, int Poles) Seams()
    {
        Patch[,] grid = _s.Grid;
        int nu = grid.GetLength(0), nv = grid.GetLength(1);
        double e = 64 * U * _s.Size;
        // Pole (i, j) of p and (k, l) of q one point, their weights in the same ratio as the edges' first ones (r0, s0)
        bool Same(Patch p, int i, int j, Patch q, int k, int l, int r0, int s0) =>
            ((p.Anchor + p.Poles[(i * (p.M + 1)) + j]) - (q.Anchor + q.Poles[(k * (q.M + 1)) + l])).Length <= e &&
            Math.Abs((p.Weights[(i * (p.M + 1)) + j] * q.Weights[s0]) - (q.Weights[(k * (q.M + 1)) + l] * p.Weights[r0])) <= 1e-12 * p.Weights[r0] * q.Weights[s0];
        bool closedU = !_s.IsOffset, closedV = !_s.IsOffset;
        for (int j = 0; j < nv && closedU; j++)
        {
            Patch p = grid[0, j], q = grid[nu - 1, j];
            closedU = p.M == q.M;
            for (int l = 0; l <= p.M && closedU; l++)
            {
                closedU = Same(p, 0, l, q, q.N, l, 0, q.N * (q.M + 1));
            }
        }

        for (int i = 0; i < nu && closedV; i++)
        {
            Patch p = grid[i, 0], q = grid[i, nv - 1];
            closedV = p.N == q.N;
            for (int k = 0; k <= p.N && closedV; k++)
            {
                closedV = Same(p, k, 0, q, k, q.M, 0, q.M);
            }
        }

        // An edge is a pole where its poles are all one point
        bool Point(IEnumerable<Vec> points)
        {
            Vec? first = null;
            foreach (Vec x in points)
            {
                first ??= x;
                if ((x - first.Value).Length > e)
                {
                    return false;
                }
            }

            return true;
        }

        IEnumerable<Vec> Column(int gi, int row) => Enumerable.Range(0, nv).SelectMany(j => Enumerable.Range(0, grid[gi, j].M + 1).Select(l => grid[gi, j].Anchor + grid[gi, j].Poles[((row < 0 ? grid[gi, j].N : row) * (grid[gi, j].M + 1)) + l]));
        IEnumerable<Vec> Row(int gj, bool last) => Enumerable.Range(0, nu).SelectMany(i => Enumerable.Range(0, grid[i, gj].N + 1).Select(k => grid[i, gj].Anchor + grid[i, gj].Poles[(k * (grid[i, gj].M + 1)) + (last ? grid[i, gj].M : 0)]));
        // An offset's pole edge is a pole only where the offset's own points along it are one point too: its basis's normals
        // there, the limits of S_s × S_t (S_s × S_st along an edge where S_t is nought, S_st × S_t where S_s is), all one
        // direction (review 8's S1: none taken, every crossing within about 26° of an offset NURBS sphere's pole was refused;
        // where they differ the pole opens into a ring). The limit along a patch's edge is a polynomial of degree under four
        // times the patch's, so it is evaluated at more places than that along each patch
        double eo = e + (64 * U * 16 * Math.Abs(_s.Offset));
        bool OffsetPoint(IEnumerable<(Patch Patch, bool AlongT, double At)> edge)
        {
            Vec? first = null;
            foreach (var (p, alongT, at) in edge)
            {
                int k = (4 * Math.Max(p.N, p.M)) + 4;
                for (int q = 0; q <= k; q++)
                {
                    double x = (double)q / k;
                    p.Evaluate(alongT ? at : x, alongT ? x : at, out _, out Vec xs, out Vec xt, out _, out Vec xst, out _);
                    Vec w = alongT ? xs.Cross(xst) : xst.Cross(xt);
                    double length = w.Length, scale = alongT ? xs.Length * xst.Length : xst.Length * xt.Length;
                    if (!(length > 1e-9 * scale))
                    {
                        return false;
                    }

                    Vec nq = w * ((at == 0 ? 1 : -1) / length);
                    first ??= nq;
                    if (Math.Abs(_s.Offset) * (nq - first.Value).Length > eo)
                    {
                        return false;
                    }
                }
            }

            return true;
        }

        bool Pole(IEnumerable<Vec> points, Func<IEnumerable<(Patch, bool, double)>> edge) => Point(points) && (!_s.IsOffset || OffsetPoint(edge()));
        IEnumerable<(Patch, bool, double)> ColumnEdge(int gi, double at) => Enumerable.Range(0, nv).Select(j => (grid[gi, j], true, at));
        IEnumerable<(Patch, bool, double)> RowEdge(int gj, double at) => Enumerable.Range(0, nu).Select(i => (grid[i, gj], false, at));
        int poles = (Pole(Column(0, 0), () => ColumnEdge(0, 0)) ? 1 : 0) | (Pole(Column(nu - 1, -1), () => ColumnEdge(nu - 1, 1)) ? 2 : 0) |
            (Pole(Row(0, false), () => RowEdge(0, 0)) ? 4 : 0) | (Pole(Row(nv - 1, true), () => RowEdge(nv - 1, 1)) ? 8 : 0);
        return (_s.Periods?.U is > 0 and var qu ? qu : closedU ? _s.UMax - _s.UMin : 0, _s.Periods?.V is > 0 and var qv ? qv : closedV ? _s.VMax - _s.VMin : 0, poles);
    }

    // Whether two cells both reach an edge of the parameters that is a pole
    private bool AtPole(Patch a, Patch b, int poles, double eu, double ev) =>
        ((poles & 1) != 0 && a.U0 <= _s.UMin + eu && b.U0 <= _s.UMin + eu) || ((poles & 2) != 0 && a.U1 >= _s.UMax - eu && b.U1 >= _s.UMax - eu) ||
        ((poles & 4) != 0 && a.V0 <= _s.VMin + ev && b.V0 <= _s.VMin + ev) || ((poles & 8) != 0 && a.V1 >= _s.VMax - ev && b.V1 >= _s.VMax - ev);

    // Whether two closed ranges meet, within e, or a period apart where there is one
    private static bool Touch(double a0, double a1, double b0, double b1, double e, double period)
    {
        bool Meet(double shift) => b0 + shift <= a1 + e && a0 <= b1 + shift + e;
        return Meet(0) || (period > 0 && (Meet(period) || Meet(-period)));
    }

    // The smallest range holding the given ranges: on a circle of the period, where there is one
    private static (double Lo, double Hi) Span(IEnumerable<(double Lo, double Hi)> ranges, double period, double min)
    {
        var list = ranges.ToList();
        double lo = list.Min(r => r.Lo), hi = list.Max(r => r.Hi);
        if (period <= 0 || hi - lo < period / 2)
        {
            return (lo, hi);
        }

        // Taken round the seam: the ranges in the lower half moved up a period, if that is shorter
        double middle = min + (period / 2);
        double lo2 = list.Min(r => r.Lo < middle ? r.Lo + period : r.Lo), hi2 = list.Max(r => r.Lo < middle ? r.Hi + period : r.Hi);
        return hi2 - lo2 < hi - lo ? (lo2, hi2) : (lo, hi);
    }
}
