namespace Kerf.Modeling;

/// <summary>
/// The referee's own section of a tapered wire with corners (decision 3213): each edge offset exactly, trimmed where it
/// meets the next, each corner found apart from both the kernel's offset and the ruled build's trims.
/// </summary>
/// <remarks>
/// The kernel's offset with sharp corners (<c>Offset2D</c>, the intersection join) misplaces some corners: a nearly tangent
/// line–arc corner of a crescent's horn by 0.09 mm, a line meeting an arc at an angle θ at −R·θ along the line where the
/// offsets cross at −1.77e-5 (the K3d review). Measured against it, a right ruled solid read as wrong. So the section a
/// fraction along is worked out here: two lines' offsets meet where their equations both hold; a line's and an arc's, or
/// two arcs', at the nearer to the vertex of the points a circle meets a line or a circle; a free-form edge's crossing by a
/// scan of the signed distance between the two exact offsets outwards from the vertex, refined where it comes near zero,
/// each crossing settled by Newton's method on the exact offsets, the one nearest the vertex along both edges kept. Where that can't be done (a free-form side that would run on past its end, or the offsets not
/// meeting), the kernel's offset is the section, as before.
/// </remarks>
internal sealed partial class TaperOutline
{
    // Points along each side of the vertex, at first, in the scan for a free-form corner's crossings
    private const int ScanPoints = 256;

    // Wire i's section a fraction along: worked out on its own, else the kernel's offset there (kept by sixteenths)
    private Reference? SectionAt(int i, double fraction, int? sixteenths)
    {
        try
        {
            if (ExactSection(i, _far[i] * fraction) is { } exact)
                return exact;
        }
        catch (Exception e) when (e is RuledFailure or OutsideFreeForm)
        {
            // the kernel's offset follows
        }
        var sample = sixteenths is { } k ? At(i, k) : Offset(i, fraction);
        return sample is { Outcome: Outcome.Same, Wire: { } wire } ? new Reference(wire) : null;
    }

    // The section of wire i offset by s, or null where a side's trims cross (the outline no longer the profile's shape)
    private Reference? ExactSection(int i, double s)
    {
        var sides = SidesOf(_wires[i]);
        var n = sides.Count;
        var (starts, ends) = (new double[n], new double[n]);
        for (int k = 0; k < n; k++)
        {
            var (a, b) = (sides[k], sides[(k + 1) % n]);
            var (ta, tb) = (a.Tangent(a.EndParameter), b.Tangent(b.StartParameter));
            if (Math.Abs(ta.Cross(tb)) <= SmoothJoin && ta.Dot(tb) > 0)
            {
                (ends[k], starts[(k + 1) % n]) = (a.EndParameter, b.StartParameter);
                continue;
            }
            if (CornerOf(a, b, s) is not { } found)
                return null;
            (ends[k], starts[(k + 1) % n]) = found;
        }
        var curves = new List<(Func<double, int, CurveDerivatives>, double, double)>();
        for (int k = 0; k < n; k++)
        {
            var side = sides[k];
            if (side.Sense * (ends[k] - starts[k]) <= 0)
                return null;
            var (lo, hi) = (Math.Min(starts[k], ends[k]), Math.Max(starts[k], ends[k]));
            // Its offset at t: the point and first derivative exactly, the second by a central difference of the first
            var h = 1e-5 * (side.T1 - side.T0);
            CurveDerivatives Curve(double t, int order)
            {
                var (o, d1) = side.Offset(t, s);
                if (order < 2)
                    return new CurveDerivatives(order, new Point3D(o.X, o.Y, 0), new Vector3D(d1.X, d1.Y, 0));
                var (t0, t1) = side.Kind == SideKind.Free ? (Math.Max(side.T0, t - h), Math.Min(side.T1, t + h)) : (t - h, t + h);
                var (d0, d2) = (side.Offset(t0, s).DO, side.Offset(t1, s).DO);
                return new CurveDerivatives(2, new Point3D(o.X, o.Y, 0), new Vector3D(d1.X, d1.Y, 0),
                                            new Vector3D((d2.X - d0.X) / (t1 - t0), (d2.Y - d0.Y) / (t1 - t0), 0));
            }
            curves.Add((Curve, lo, hi));
        }
        return new Reference(curves);
    }

    // Where a's offset by s meets b's, nearest their shared vertex: the parameters on each, or null if they don't meet
    private static (double U, double W)? CornerOf(Side a, Side b, double s)
    {
        var vertex = a.At(a.EndParameter).P;
        if (a.Kind == SideKind.Line && b.Kind == SideKind.Line)
        {
            // Each offset line as n·p = c, n its outward normal: both equations hold at the corner
            var (na, nb) = (a.NormalAt(a.T0), b.NormalAt(b.T0));
            var (ca, cb) = (na.Dot(a.Start) + s, nb.Dot(b.Start) + s);
            var det = na.X * nb.Y - na.Y * nb.X;
            if (det == 0)
                return null;
            var p = new Flat((ca * nb.Y - cb * na.Y) / det, (na.X * cb - nb.X * ca) / det);
            return (a.T0 + (p - a.Start).Dot(a.Along), b.T0 + (p - b.Start).Dot(b.Along));
        }
        if (a.Kind != SideKind.Free && b.Kind != SideKind.Free)
        {
            Flat? best = null;
            foreach (var p in MeetingPoints(a, b, s))
                if (best is not { } kept || (p - vertex).Length < (kept - vertex).Length)
                    best = p;
            return best is { } point ? (OnSide(a, point, s, a.EndParameter), OnSide(b, point, s, b.StartParameter)) : null;
        }
        return Scanned(a, b, s);
    }

    // The points where two offsets by s meet, of a line and a circle (the foot of the centre on the line, and the half
    // chord either side) or of two circles (on the line through their two points, the radical line)
    private static IEnumerable<Flat> MeetingPoints(Side a, Side b, double s)
    {
        if (a.Kind == SideKind.Arc && b.Kind == SideKind.Arc)
        {
            var (c0, r0, c1, r1) = (a.Centre, a.Radius + a.Away * s, b.Centre, b.Radius + b.Away * s);
            var axis = c1 - c0;
            var gap2 = axis.Dot(axis);
            if (gap2 == 0)
                yield break;
            // The radical line: points p with |p − c0|² − r0² = |p − c1|² − r1², at distance x from c0 along the axis
            var x = (gap2 + r0 * r0 - r1 * r1) / (2 * Math.Sqrt(gap2));
            var y2 = r0 * r0 - x * x;
            if (y2 < 0)
                yield break;
            var unit = (1 / Math.Sqrt(gap2)) * axis;
            var foot = c0 + x * unit;
            var across = new Flat(-unit.Y, unit.X);
            yield return foot + Math.Sqrt(y2) * across;
            yield return foot - Math.Sqrt(y2) * across;
            yield break;
        }
        var (line, arc) = a.Kind == SideKind.Line ? (a, b) : (b, a);
        var normal = line.NormalAt(line.T0);
        var point = line.Start + s * normal;
        var (centre, radius) = (arc.Centre, arc.Radius + arc.Away * s);
        // The foot of the centre on the offset line, its distance from it, and half the chord the circle cuts
        var foot2 = point + (centre - point).Dot(line.Along) * line.Along;
        var height = (centre - foot2).Length;
        if (height > radius)
            yield break;
        var half = Math.Sqrt(radius * radius - height * height);
        yield return foot2 + half * line.Along;
        yield return foot2 - half * line.Along;
    }

    // The parameter of a line's or an arc's offset by s at the point, an arc's angle nearest `near`
    private static double OnSide(Side side, Flat point, double s, double near)
    {
        if (side.Kind == SideKind.Line)
            return side.T0 + (point - side.Start).Dot(side.Along);
        var radial = point - side.Centre;
        var angle = Math.Atan2(radial.Dot(side.Y), radial.Dot(side.X));
        return angle + 2 * Math.PI * Math.Round((near - angle) / (2 * Math.PI));
    }

    // A free-form edge's corner: the crossing of the two exact offsets nearest the vertex along both edges, found apart
    // from the build. Along a's offset (a line or an arc carried a length on past its ends, a free-form edge only over its
    // range), the signed distance to b's offset is sampled outwards from the vertex at ScanPoints, and wherever two
    // samples of one sign come within a step of zero the interval is sampled again eight times finer, up to four times,
    // as two crossings can lie closer than a step (the K3d review: a line meeting a dipping Bézier, its offsets crossing
    // 2.4e-3 apart where the steps were 0.05). Each crossing found is settled by Newton's method on the exact offsets, and
    // the one nearest the vertex along both edges, as the section's corner is, is kept
    private static (double U, double W)? Scanned(Side a, Side b, double s)
    {
        if (s == 0)
            return (a.EndParameter, b.StartParameter);
        (double T0, double T1) Reach(Side side) => side.Kind == SideKind.Free ? (side.T0, side.T1)
            : (side.T0 - (side.T1 - side.T0), side.T1 + (side.T1 - side.T0));
        var (ra, rb) = (Reach(a), Reach(b));
        // b's offset as a polyline, to seed each point's nearest point on it
        var seeds = Enumerable.Range(0, ScanPoints + 1).Select(k => rb.T0 + (rb.T1 - rb.T0) * k / ScanPoints).ToArray();
        var seedPoints = seeds.Select(w => b.Offset(w, s).O).ToArray();
        // The signed distance from a's offset at u to b's (positive on the left of b as the wire runs), and the foot's w
        (double Gap, double W) Gap(double u)
        {
            var p = a.Offset(u, s).O;
            var nearest = 0;
            for (int k = 1; k < seedPoints.Length; k++)
                if ((seedPoints[k] - p).Length < (seedPoints[nearest] - p).Length)
                    nearest = k;
            var (lo, hi) = (seeds[Math.Max(0, nearest - 1)], seeds[Math.Min(seeds.Length - 1, nearest + 1)]);
            var w = seeds[nearest];
            for (int step = 0; step < 40; step++)
            {
                var (o, d) = b.Offset(w, s);
                var h = 1e-7 * (rb.T1 - rb.T0);
                var d2 = b.Offset(Math.Min(hi, w + h), s).DO - b.Offset(Math.Max(lo, w - h), s).DO;
                var slope = (o - p).Dot(d);
                var curving = d.Dot(d) + (o - p).Dot((1 / (Math.Min(hi, w + h) - Math.Max(lo, w - h))) * d2);
                var next = Math.Clamp(w - slope / (curving > 0 ? curving : d.Dot(d)), lo, hi);
                if (Math.Abs(next - w) <= 1e-15 * Math.Max(1, Math.Abs(w)))
                    break;
                w = next;
            }
            var (foot, along) = b.Offset(w, s);
            return (b.Sense * along.Cross(p - foot) / along.Length, w);
        }
        var found = new List<(double U, double W)>();
        void Sweep(double from, double to, int depth)
        {
            var steps = depth == 0 ? ScanPoints : 8;
            var previous = (U: from, Gap: Gap(from));
            for (int k = 1; k <= steps; k++)
            {
                var u = from + (to - from) * k / steps;
                var here = (U: u, Gap: Gap(u));
                var length = (a.Offset(u, s).O - a.Offset(previous.U, s).O).Length;
                if (Math.Sign(here.Gap.Gap) != Math.Sign(previous.Gap.Gap))
                {
                    if (Newton(a, b, (previous.U + u) / 2, (previous.Gap.W + here.Gap.W) / 2, s) is { } crossing)
                        found.Add(crossing);
                }
                else if (depth < 4 && Math.Min(Math.Abs(here.Gap.Gap), Math.Abs(previous.Gap.Gap)) < length)
                    Sweep(previous.U, u, depth + 1);
                previous = here;
            }
        }
        // Outwards from the vertex both ways along a, each part of its reach in turn
        var start = a.EndParameter;
        if (start > ra.T0)
            Sweep(start, ra.T0, 0);
        if (start < ra.T1)
            Sweep(start, ra.T1, 0);
        (double U, double W)? best = null;
        var (la, lb) = (Math.Max(1e-12, a.T1 - a.T0), Math.Max(1e-12, b.T1 - b.T0));
        foreach (var crossing in found)
            if (best is not { } kept || Math.Abs(crossing.U - a.EndParameter) / la + Math.Abs(crossing.W - b.StartParameter) / lb
                                        < Math.Abs(kept.U - a.EndParameter) / la + Math.Abs(kept.W - b.StartParameter) / lb)
                best = crossing;
        return best;
    }
}
