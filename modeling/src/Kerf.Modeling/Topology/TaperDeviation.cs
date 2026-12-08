namespace Kerf.Modeling;

/// <summary>
/// How far a loft built for one wire of a taper strays from the taper's true sides, measured on its sides themselves
/// (decision 2934): what decides whether the loft is the taper, as its volume can't (a loft's errors on either side of the
/// true surface cancel in the volume, a dozen to one for Liberation Sans's c).
/// </summary>
/// <remarks>
/// <para>
/// The loft's sides are cut at heights along the length, each point of the cut found on the side's surface itself (the
/// height solved for along the side), and compared in the profile's plane with the taper's section there. For a wire with
/// no corners the section a fraction φ along is the set of points φ·d from the wire, d the far end's offset, so each point
/// is measured against the wire itself: its distance across the wire, on the side the taper moves it, less φ·d. That needs
/// no offset, so it is measured at the quarters of the length, the middle and the sixteenths beside it, where a loft strays furthest. For a wire with corners the section is the kernel's exact
/// offset of the wire there (its curves, not fitted B-splines, its corners mitred as the taper's are), and each point is
/// measured by its distance to it; the offset's corners are measured back to the cut too, as a loft that cuts a corner
/// short is nearer the sides beside it than the corner. Past the tolerance, the height at which the loft strays furthest
/// is sought beside the furthest measured (the sixteenths either side, then the top of a parabola through the three), so
/// the figure is the largest, not the largest at the heights first tried.
/// </para>
/// <para>
/// Each distance is found by Newton's method on the curve from its nearest of a set of points along it, to rounding: the
/// measure's own error is far below the tolerance (a few 10⁻⁸ against an independent dense one on Liberation Sans).
/// </para>
/// </remarks>
internal sealed partial class TaperOutline
{
    // Points along each side face at each height, and the points along each curve the nearest is first sought among
    private const int AlongEachFace = 32;
    private const int SeedsEachEdge = 16;

    /// <summary>What a loft's sides were measured to be: their largest and mean distance from the taper's, and where along.</summary>
    public readonly record struct Deviation(double Largest, double Mean, double Along);

    /// <summary>
    /// How far <paramref name="loft"/>, built for wire <paramref name="i"/>, lies from the taper's sides; or, where it can't
    /// be measured, null and why. With <paramref name="trimmed"/> (a wire's sides ruled, decision 2927), each side is
    /// measured only where its face is at each height, between its trims there, as a ruled side's surface runs on past the
    /// corners its face is trimmed at: the trims are read from the face's own curves on its surface, so the clip needs
    /// nothing of how the sides were built. The distances themselves are measured as for a loft.
    /// </summary>
    public (Deviation? Measured, string Why) Measure(int i, Shape loft, bool trimmed = false)
    {
        var o = _plane.Origin;
        var (ax, ay, az) = (_plane.XDirection, _plane.YDirection, _plane.ZDirection);
        // The extrusion in the profile's plane's terms: the sections slide across the plane by its slant
        var (dx, dy, dz) = (Dot(_direction, ax), Dot(_direction, ay), Dot(_direction, az));
        var smooth = _mitred[i] is null && _corners[i] == 0;
        var far = Math.Abs(_far[i]);
        List<(int Sixteenths, Reference Section)> heights = [];
        Reference? profile = null;
        int[]? toward = null;
        if (smooth)
        {
            profile = new Reference(_wires[i]);
            // Which way across each edge the taper moves it: towards the far end's exact offset, worked out on its own
            // (decision 2937), else the kernel's
            Reference? farEnd = null;
            try
            {
                farEnd = ExactSection(i, _far[i]);
            }
            catch (RuledFailure)
            {
                // the kernel's offset follows
            }
            if (farEnd is null)
            {
                if (At(i, MostPieces) is not { Outcome: Outcome.Same, Wire: { } farWire })
                    return (null, "the kernel couldn't offset the outline as far as the far end");
                farEnd = new Reference(farWire);
            }
            toward = new int[profile.Count];
            for (int e = 0; e < profile.Count; e++)
            {
                var (x, y, nx, ny) = profile.MiddleOf(e);
                var plus = farEnd.Foot(x + far * nx, y + far * ny).Distance;
                var minus = farEnd.Foot(x - far * nx, y - far * ny).Distance;
                if (Math.Min(plus, minus) > far / 10)
                    return (null, "an edge's offset at the far end isn't beside it");
                toward[e] = plus <= minus ? 1 : -1;
            }
            // The quarters, and the middle and the sixteenths beside it, where a loft strays furthest
            foreach (var k in new[] { 4, 7, 8, 9, 12 })
                heights.Add((k, profile));
        }
        else
        {
            // At the heights the rule for the volume took, with the quarters and the middle at least: the taper's section
            // worked out on its own (Section), else the kernel's offset there
            var made = _samples.Keys.Where(key => key.Wire == i && key.Sixteenths > 0 && key.Sixteenths < MostPieces).Select(key => key.Sixteenths);
            // (A wire followed exactly makes no kernel offsets, so it is measured at the quarters and the middle alone, as
            // one whose corners all lie between lines always was; decision 2937)
            foreach (var k in made.Concat([4, 8, 12]).Distinct().Order())
            {
                if (SectionAt(i, k / (double)MostPieces, k) is not { } section)
                    return (null, $"the kernel couldn't offset the outline {Number(Length * k / MostPieces)} along, to measure the solid against");
                heights.Add((k, section));
            }
        }

        double largest = 0, sum = 0, weights = 0, along = 0;
        var sides = new List<(FaceSurface Surface, bool HeightIsV, double A0, double A1, double W0, double W1)>();
        // A trimmed side's boundaries across the length: the curves of its edges, in its parameters, that climb it
        var trims = new List<List<(Curve2D Curve, double T0, double T1)>>();
        foreach (var face in loft.Faces())
        {
            var surface = face.ToSurface();
            var (u, v) = surface.Bounds;
            double Z(double a, double b) => Dot(surface.Evaluate(a, b) - o, az);
            var (um, vm) = ((u.Minimum + u.Maximum) / 2, (v.Minimum + v.Maximum) / 2);
            var (alongU, alongV) = (Math.Abs(Z(u.Maximum, vm) - Z(u.Minimum, vm)), Math.Abs(Z(um, v.Maximum) - Z(um, v.Minimum)));
            // The caps, flat across the length
            if (Math.Max(alongU, alongV) <= 1e-9 * Math.Abs(dz))
                continue;
            var heightIsV = alongV >= alongU;
            sides.Add(heightIsV ? (surface, true, u.Minimum, u.Maximum, v.Minimum, v.Maximum) : (surface, false, v.Minimum, v.Maximum, u.Minimum, u.Maximum));
            var climbing = new List<(Curve2D, double, double)>();
            if (trimmed)
                foreach (var edge in face.Edges())
                    if (edge.TryGetCurveOnFace(face, out var pcurve, out var range) && pcurve is not null)
                    {
                        var (p0, p1) = (pcurve.Evaluate(range.Minimum), pcurve.Evaluate(range.Maximum));
                        var (h0, h1) = heightIsV ? (p0.Y, p1.Y) : (p0.X, p1.X);
                        if (Math.Abs(h1 - h0) > 1e-9 * Math.Max(1, Math.Abs(h1) + Math.Abs(h0)))
                            climbing.Add((pcurve, range.Minimum, range.Maximum));
                    }
            trims.Add(climbing);
        }
        if (sides.Count == 0)
            return (null, "the solid has no sides");

        var cuts = new List<(int Side, int J, double X, double Y, double Deviation)>();
        // Where along a side its points are: closer towards its ends (as Chebyshev's nodes), where a loft can stretch its
        // parameter, and the bracket between a point's neighbours that the search near it keeps to
        // A trimmed side's are between its trims at the height measured
        var spans = sides.Select(side => (side.A0, side.A1)).ToArray();
        double Spot(int s, int j) => j < 0 ? spans[s].A0 : j >= AlongEachFace ? spans[s].A1
            : spans[s].A0 + (spans[s].A1 - spans[s].A0) * (1 - Math.Cos(Math.PI * (j + 0.5) / AlongEachFace)) / 2;

        // The loft cut a fraction along, against the taper's section there: the furthest distance found, and the sum of
        // the distances weighted by the length of cut each stands for; null where no side reaches that far
        (double Largest, double Sum, double Weights)? Level(double fraction, Reference section)
        {
            var height = fraction * dz;
            // Side s cut at a: the point in the plane (slid back by the slant), how fast it moves along, and its deviation
            (double X, double Y, double Speed, double Deviation)? CutAt(int s, double a)
            {
                var (surface, heightIsV, _, _, w0, w1) = sides[s];
                if (Cut(surface, heightIsV, a, w0, w1, height, o, az) is not { } point)
                    return null;
                var (x, y) = (Dot(point.Point - o, ax) - fraction * dx, Dot(point.Point - o, ay) - fraction * dy);
                if (!smooth)
                    return (x, y, point.Speed, section.Foot(x, y).Distance);
                var foot = profile!.Foot(x, y);
                return (x, y, point.Speed, Math.Abs(toward![foot.Edge] * ((x - foot.X) * foot.Nx + (y - foot.Y) * foot.Ny) - fraction * far));
            }
            double most = 0, total = 0, length = 0;
            cuts.Clear();
            if (trimmed)
                for (int s = 0; s < sides.Count; s++)
                    spans[s] = Span(s, height);
            for (int s = 0; s < sides.Count; s++)
            {
                var (a0, a1) = spans[s];
                for (int j = 0; j < AlongEachFace; j++)
                {
                    if (CutAt(s, Spot(s, j)) is not { } cut)
                        continue;
                    var weight = cut.Speed * (a1 - a0) * Math.PI / (2 * AlongEachFace) * Math.Sin(Math.PI * (j + 0.5) / AlongEachFace);
                    total += cut.Deviation * weight;
                    length += weight;
                    most = Math.Max(most, cut.Deviation);
                    cuts.Add((s, j, cut.X, cut.Y, cut.Deviation));
                }
            }
            if (cuts.Count == 0)
                return null;
            // The furthest points found, each sought further between its neighbours along its side
            foreach (var (s, j, _, _, _) in cuts.OrderByDescending(c => c.Deviation).Take(4).ToList())
            {
                var further = -Golden(at => CutAt(s, at) is { } c ? -c.Deviation : double.PositiveInfinity, Spot(s, j - 1), Spot(s, j + 1));
                if (double.IsFinite(further))
                    most = Math.Max(most, further);
            }
            if (!smooth)
            {
                // The offset's corners back to the cut, where a loft cutting a corner short is furthest from it: the
                // nearest point of the cut, sought between the neighbours of the nearest point on each of the four sides
                // nearest
                foreach (var (vx, vy) in section.Vertices)
                {
                    var nearest = double.PositiveInfinity;
                    var bySide = cuts.GroupBy(c => c.Side).Select(g => g.MinBy(c => Sq(c.X - vx, c.Y - vy))).OrderBy(c => Sq(c.X - vx, c.Y - vy)).Take(4).ToList();
                    foreach (var (s, j, _, _, _) in bySide)
                        nearest = Math.Min(nearest, Golden(at => CutAt(s, at) is { } c ? Math.Sqrt(Sq(c.X - vx, c.Y - vy)) : double.PositiveInfinity,
                                                           Spot(s, j - 1), Spot(s, j + 1)));
                    if (double.IsFinite(nearest))
                        most = Math.Max(most, nearest);
                }
            }
            return (most, total, length);
        }

        // Side s's parameters between its trims at a height, where its height is linear in its parameter across it (a
        // ruled side's is), each trim's crossing of the height found on its curve by halving
        (double, double) Span(int s, double height)
        {
            var (surface, heightIsV, a0, a1, w0, w1) = sides[s];
            if (trims[s].Count < 2)
                return (a0, a1);
            var middle = (a0 + a1) / 2;
            double Z(double w) => Dot((heightIsV ? surface.Evaluate(middle, w) : surface.Evaluate(w, middle)) - o, az);
            var (z0, z1) = (Z(w0), Z(w1));
            var at = w0 + (height - z0) / (z1 - z0) * (w1 - w0);
            double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
            foreach (var (curve, t0, t1) in trims[s])
            {
                double H(double t) => heightIsV ? curve.Evaluate(t).Y : curve.Evaluate(t).X;
                double A(double t) => heightIsV ? curve.Evaluate(t).X : curve.Evaluate(t).Y;
                var (lowT, highT) = (t0, t1);
                var rising = H(t1) > H(t0);
                for (int step = 0; step < 60; step++)
                {
                    var mid = (lowT + highT) / 2;
                    if (H(mid) < at == rising)
                        lowT = mid;
                    else
                        highT = mid;
                }
                var a = A((lowT + highT) / 2);
                (lo, hi) = (Math.Min(lo, a), Math.Max(hi, a));
            }
            return (Math.Max(a0, lo), Math.Min(a1, hi));
        }

        var measured = new List<(double Fraction, double Largest)>();
        foreach (var (k, section) in heights)
        {
            var fraction = k / (double)MostPieces;
            if (Level(fraction, section) is not { } level)
                return (null, $"no side of the solid reaches {Number(Length * fraction)} along");
            (sum, weights) = (sum + level.Sum, weights + level.Weights);
            measured.Add((fraction, level.Largest));
            if (level.Largest > largest)
                (largest, along) = (level.Largest, fraction);
        }
        // Past the tolerance, the height at which the loft strays furthest is sought beside the furthest height measured, so
        // the figure given is the largest, not the largest at the heights first tried (the half disc of the review strays
        // furthest at 0.41 of its length): the sixteenths either side of it, then the top of the parabola through the three
        // highest beside one another. A wire with corners is measured at each against the kernel's offset there
        if (largest > Constants.Tolerance)
        {
            double? Stray(double fraction)
            {
                // The sixteenths beside are the ones the volume's rule keeps (At), so only the parabola's peak needs an offset made
                var sixteenths = fraction * MostPieces;
                var section = smooth ? profile! : SectionAt(i, fraction, Math.Abs(sixteenths - Math.Round(sixteenths)) < 1e-9 ? (int)Math.Round(sixteenths) : null);
                return section is not null && Level(fraction, section) is { } level ? level.Largest : null;
            }
            var step = 1.0 / MostPieces;
            foreach (var beside in new[] { along - step, along + step })
                if (beside > 0 && beside < 1 && !measured.Any(m => Math.Abs(m.Fraction - beside) < step / 4) && Stray(beside) is { } found)
                    measured.Add((beside, found));
            measured.Sort((a, b) => a.Fraction.CompareTo(b.Fraction));
            var top = measured.FindIndex(m => m.Largest == measured.Max(n => n.Largest));
            if (top > 0 && top < measured.Count - 1)
            {
                var ((x0, y0), (x1, y1), (x2, y2)) = (measured[top - 1], measured[top], measured[top + 1]);
                // The vertex of the parabola through the three, where it bends down (a maximum)
                var bend = (y2 - y1) / (x2 - x1) - (y1 - y0) / (x1 - x0);
                var below = (x1 - x0) * (y1 - y2) - (x1 - x2) * (y1 - y0);
                var peak = bend < 0 && below != 0
                    ? x1 - ((x1 - x0) * (x1 - x0) * (y1 - y2) - (x1 - x2) * (x1 - x2) * (y1 - y0)) / (2 * below)
                    : x1;
                if (peak > x0 && peak < x2 && Math.Abs(peak - x1) > 1e-6 && Stray(peak) is { } found)
                    measured.Add((peak, found));
            }
            foreach (var (fraction, found) in measured)
                if (found > largest)
                    (largest, along) = (found, fraction);
        }
        return (new Deviation(largest, weights > 0 ? sum / weights : 0, along), "");
    }

    // The point of a side at a height, its height parameter solved by Newton's method from where the height is linear
    // between the side's ends, and how fast it moves along the side there; null where the side doesn't reach the height
    private static (Point3D Point, double Speed)? Cut(FaceSurface surface, bool heightIsV, double a, double w0, double w1, double height,
                                                      Point3D origin, Direction3D up)
    {
        Point3D At(double w) => heightIsV ? surface.Evaluate(a, w) : surface.Evaluate(w, a);
        var (z0, z1) = (Dot(At(w0) - origin, up), Dot(At(w1) - origin, up));
        var slack = 1e-9 * Math.Max(1, Math.Abs(z1 - z0));
        if (height < Math.Min(z0, z1) - slack || height > Math.Max(z0, z1) + slack || z0 == z1)
            return null;
        var w = w0 + (height - z0) / (z1 - z0) * (w1 - w0);
        for (int step = 0; step < 30; step++)
        {
            var d = heightIsV ? surface.Derivatives(a, w, 1) : surface.Derivatives(w, a, 1);
            var (dw, da) = heightIsV ? (d.DerivativeV, d.DerivativeU) : (d.DerivativeU, d.DerivativeV);
            var miss = Dot(d.Point - origin, up) - height;
            var rate = Dot(dw, up);
            if (Math.Abs(miss) <= 1e-13 * Math.Max(1, Math.Abs(height)))
                return (d.Point, da.Magnitude);
            if (rate == 0)
                return null;
            w = Math.Clamp(w - miss / rate, Math.Min(w0, w1), Math.Max(w0, w1));
        }
        return null;
    }

    // The least of f between a and b, by golden sections
    private static double Golden(Func<double, double> f, double a, double b)
    {
        const double r = 0.6180339887498949;
        double c = b - r * (b - a), d = a + r * (b - a), fc = f(c), fd = f(d);
        var least = Math.Min(f(a), f(b));
        for (int step = 0; step < 40; step++)
        {
            if (fc < fd)
            {
                (b, d, fd) = (d, c, fc);
                c = b - r * (b - a);
                fc = f(c);
            }
            else
            {
                (a, c, fc) = (c, d, fd);
                d = a + r * (b - a);
                fd = f(d);
            }
        }
        return Math.Min(least, Math.Min(fc, fd));
    }

    private static double Dot(Vector3D v, Direction3D d) => v.X * d.X + v.Y * d.Y + v.Z * d.Z;

    private static double Sq(double x, double y) => x * x + y * y;

    /// <summary>
    /// A section in the profile's plane (local coordinates, z = 0) to measure points against: the nearest point of it to
    /// each, and the normal there. Made from a wire (the kernel's offset, or the profile itself), or from curves given by
    /// their derivatives (the taper's section worked out on its own, <see cref="SectionAt"/>).
    /// </summary>
    private sealed class Reference
    {
        private readonly List<(Func<double, int, CurveDerivatives> Curve, double T0, double T1)> _edges = [];
        private readonly List<(int Edge, double T, double X, double Y)> _seeds = [];
        // Each seed's neighbours' parameters on its edge, which the search from it keeps between
        private readonly List<(double Low, double High)> _brackets = [];
        // Each edge's longest chord between neighbouring seeds: a point can be no nearer the edge than its nearest seed
        // less half that and the chord's sag, which Foot uses to pass over edges that can't be nearer
        private readonly List<double> _gaps = [];

        public Reference(Wire wire)
            : this(wire.Edges().Select(edge => edge.AsCurve()).Select(curve => ((Func<double, int, CurveDerivatives>)curve.Derivatives, curve.Range.Minimum, curve.Range.Maximum)))
        {
        }

        public Reference(IEnumerable<(Func<double, int, CurveDerivatives> Curve, double T0, double T1)> curves)
        {
            foreach (var (curve, t0, t1) in curves)
            {
                _edges.Add((curve, t0, t1));
                _gaps.Add(0);
                for (int s = 0; s <= SeedsEachEdge; s++)
                {
                    var t = t0 + (t1 - t0) * s / SeedsEachEdge;
                    var p = curve(t, 0).Point;
                    if (s > 0)
                        _gaps[^1] = Math.Max(_gaps[^1], Math.Sqrt(Sq(p.X - _seeds[^1].X, p.Y - _seeds[^1].Y)));
                    _seeds.Add((_edges.Count - 1, t, p.X, p.Y));
                    _brackets.Add((t0 + (t1 - t0) * Math.Max(0, s - 1) / SeedsEachEdge, t0 + (t1 - t0) * Math.Min(SeedsEachEdge, s + 1) / SeedsEachEdge));
                }
            }
        }

        public int Count => _edges.Count;

        /// <summary>The ends of the edges.</summary>
        public IEnumerable<(double X, double Y)> Vertices =>
            _edges.SelectMany(e => new[] { e.Curve(e.T0, 0).Point, e.Curve(e.T1, 0).Point }).Select(p => (p.X, p.Y));

        /// <summary>The middle of edge <paramref name="e"/> and its unit normal there, left of the curve's direction.</summary>
        public (double X, double Y, double Nx, double Ny) MiddleOf(int e)
        {
            var (curve, t0, t1) = _edges[e];
            var d = curve((t0 + t1) / 2, 1);
            var length = Math.Sqrt(Sq(d.FirstDerivative.X, d.FirstDerivative.Y));
            return (d.Point.X, d.Point.Y, d.FirstDerivative.Y / length, -d.FirstDerivative.X / length);
        }

        /// <summary>
        /// The nearest point of the wire to (x, y): from the nearest seed of each of the four edges whose seeds are nearest
        /// (where the nearest point lies past a seed's edge's end, or beside short edges), each refined by Newton's method
        /// on its curve, an edge that can't be nearer than the nearest found passed over.
        /// </summary>
        public (double Distance, int Edge, double X, double Y, double Nx, double Ny) Foot(double x, double y)
        {
            // Each edge's nearest seed, and the four edges whose are nearest refined: a point beside a corner where short
            // edges meet (Liberation Sans's b, a 0.01 mm line between two Béziers) can have its nearest seeds on two edges
            // that aren't the one it lies on, which the first form, refining the nearest seed and the nearest on another
            // edge only, missed by 0.029 mm. By plain arrays, as this is asked for every point measured
            var count = _edges.Count;
            Span<int> nearestOf = count <= 256 ? stackalloc int[count] : new int[count];
            Span<double> squared = count <= 256 ? stackalloc double[count] : new double[count];
            nearestOf.Fill(-1);
            squared.Fill(double.PositiveInfinity);
            for (int s = 0; s < _seeds.Count; s++)
            {
                var (e, d) = (_seeds[s].Edge, Sq(_seeds[s].X - x, _seeds[s].Y - y));
                if (d < squared[e])
                    (squared[e], nearestOf[e]) = (d, s);
            }
            (double Distance, int Edge, double T, double X, double Y, double Nx, double Ny)? foot = null;
            for (int pick = 0; pick < 4; pick++)
            {
                // The nearest edge not yet taken, the lower index on a tie
                var next = -1;
                for (int e = 0; e < count; e++)
                    if (nearestOf[e] >= 0 && (next < 0 || squared[e] < squared[next]))
                        next = e;
                if (next < 0)
                    break;
                var seed = nearestOf[next];
                var seedDistance = Math.Sqrt(squared[next]);
                nearestOf[next] = -1;
                // An edge whose every point is further than the nearest found is passed over: none of it is nearer than
                // its nearest seed less its longest chord (a chord's points are within half of it of a seed, and the
                // curve within the chord's length of the chord, generously)
                if (foot is { } kept && seedDistance - 2 * _gaps[next] > kept.Distance)
                    continue;
                var here = Refine(seed, x, y);
                // An edge that closes on itself (a closed spline, an ellipse) runs on past its end at its start: from the
                // seed at its other end too
                var (curve, t0, t1) = _edges[here.Edge];
                if (Sq(curve(t0, 0).Point.X - curve(t1, 0).Point.X, curve(t0, 0).Point.Y - curve(t1, 0).Point.Y) <= 1e-24
                    && (here.T == t0 || here.T == t1))
                {
                    var across = _seeds.FindIndex(q => q.Edge == here.Edge && q.T == (here.T == t0 ? t1 : t0));
                    if (across >= 0 && Refine(across, x, y) is var round && round.Distance < here.Distance)
                        here = round;
                }
                if (foot is not { } best || here.Distance < best.Distance)
                    foot = here;
            }
            var f = foot!.Value;
            return (f.Distance, f.Edge, f.X, f.Y, f.Nx, f.Ny);
        }

        // Newton's method from a seed, kept between its neighbours, where the nearest point lies when the seeds are dense
        // enough: a step out of that (towards a far side of a thin ellipse, say) is held at its end
        private (double Distance, int Edge, double T, double X, double Y, double Nx, double Ny) Refine(int seed, double x, double y)
        {
            var (e, t, _, _) = _seeds[seed];
            var (curve, _, _) = _edges[e];
            var (t0, t1) = _brackets[seed];
            CurveDerivatives d = default;
            // The nearest of the steps taken, should they not settle (a step overshooting where the curve's second
            // derivative jumps can swing between a bracket's ends)
            var (nearestT, nearest) = (t, double.PositiveInfinity);
            for (int step = 0; step < 30; step++)
            {
                d = curve(t, 2);
                var (ex, ey) = (d.Point.X - x, d.Point.Y - y);
                if (Sq(ex, ey) < nearest)
                    (nearestT, nearest) = (t, Sq(ex, ey));
                var slope = ex * d.FirstDerivative.X + ey * d.FirstDerivative.Y;
                var speed = Sq(d.FirstDerivative.X, d.FirstDerivative.Y);
                var curving = speed + ex * d.SecondDerivative.X + ey * d.SecondDerivative.Y;
                // Where the curve bends away faster than the point (curving ≤ 0), Gauss-Newton's step, which still descends
                var next = Math.Clamp(t - slope / (curving > 0 ? curving : speed), t0, t1);
                if (Math.Abs(next - t) <= 1e-15 * Math.Max(1, Math.Abs(t)))
                    break;
                t = next;
            }
            if (Sq(curve(t, 0).Point.X - x, curve(t, 0).Point.Y - y) > nearest)
                t = nearestT;
            d = curve(t, 1);
            var length = Math.Sqrt(Sq(d.FirstDerivative.X, d.FirstDerivative.Y));
            return (Math.Sqrt(Sq(d.Point.X - x, d.Point.Y - y)), e, t, d.Point.X, d.Point.Y, d.FirstDerivative.Y / length, -d.FirstDerivative.X / length);
        }
    }
}
