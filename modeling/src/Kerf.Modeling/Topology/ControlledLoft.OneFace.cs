namespace Kerf.Modeling;

// A loop of a loft whose sections have no corners, lofted as one face round (decision 94601): the columns' surfaces joined
// along their shared breakpoints by knot insertion alone; through coaxial circles, the exact cylinder, cone or surface of
// revolution they lie on (decision 94602). Decision 2712 cut every closed loop into two faces at least.
internal static partial class ControlledLoft
{
    /// <summary>
    /// A loop's columns joined into one surface round it (decision 94601): its homogeneous poles, its bases across (u, from 0
    /// to <see cref="End"/>, the columns' widths summed) and along the loft, the kernel's surface of them, and each
    /// section's curve round it, joined as the columns' are. Where every section is a circle on one axis, the exact
    /// surfaces of its bands (decision 94602); null where they don't hold.
    /// </summary>
    private sealed class JoinedLoop
    {
        public required H4[,] Grid { get; init; }
        public required LoftBasis U { get; init; }
        public required LoftBasis V { get; init; }
        public required BSplineSurface Surface { get; init; }
        public required HCurve[] Curves { get; init; }
        public required int Count { get; init; }
        // Where u ends: the columns' widths summed
        public required double End { get; init; }
        public ExactBand[]? Exact { get; set; }
        public Vector3D Axis { get; set; }
        public Circle3D[]? Circles { get; set; }
    }

    /// <summary>
    /// A band's exact surface (decision 94602): a cylinder, cone or surface of revolution whose u is the angle about the
    /// loft's axis from its seam, from 0 to a whole turn; its v at the band's bottom and top rows; its seam's curve, over
    /// its range, and the seam's curves on the surface at u = a whole turn (as the face runs up its right side) and at 0.
    /// </summary>
    private sealed record ExactBand(Surface Surface, double Bottom, double Top, Curve3D Seam, Interval SeamRange, Curve2D SeamAtTurn, Curve2D SeamAtStart);

    // For tests: the joins and the exact surfaces turned off, so a loft can be compared with its faces as decision 2712 cut them
    internal static readonly AsyncLocal<bool> JoinsOff = new();

    // For tests and until the kernel's shell opens every joined face: loops joined into one B-spline face kept so
    // (decision 94603); off, such loops stay split and say so
    internal static readonly AsyncLocal<bool> BSplineJoinsOn = new();

    // For measures: the exact surfaces (decision 94602) turned off, a joined loop kept its B-spline
    internal static readonly AsyncLocal<bool> ExactOff = new();

    // For tests and measures, until a Boolean on one costs no more than on the faces cut: surfaces of revolution of a
    // curved meridian made (decision 94604)
    internal static readonly AsyncLocal<bool> RevolutionOn = new();

    /// <summary>
    /// The loop's columns joined into one surface (decision 94601), or null where the loop keeps a face per column: an open
    /// loop; a section with a corner or a smooth join (decision 3376: where its shape changes, a rounded rectangle's eight,
    /// kept as edges as its own vertices are); a connector that isn't the seam (given, by a tag, or a rail's), which asks
    /// for an edge; a column cut along the loft, closed to a point at a section, or beside a rail; and a loop whose columns
    /// can't be made to run on into each other at one pace (below). The join is exact, each step the same surface: the
    /// columns' degrees raised to one; each column's weights scaled by one factor to meet the one before's, and a column of
    /// one span given the Möbius reparametrization that matches the weights' slope too; its width in the joined u set so
    /// the slopes across agree; the columns placed end to end, each shared breakpoint's knot, `degree` times there, taken
    /// out once, which drops the shared pole and moves no other (C1 across, as the kernel's offset asks of a surface).
    /// Checked at five points of each span across and along every column against the column's own surface (at the
    /// reparametrized u), and each section's curve so joined against the column's, to 1e-12 of the loft's size or its
    /// reach from the origin, whichever is larger; past that, null.
    /// </summary>
    private static JoinedLoop? JoinOf(Loop loop, bool open, out string? why)
    {
        why = null;
        if (JoinsOff.Value || open)
            return null;
        var columns = loop.Columns;
        var count = columns.Length;
        if (count < 1 || loop.C.Connectors.Any(x => !x.IsSeam) || loop.C.Marks.Count > 0)
            return null;
        foreach (var section in loop.Sections)
            if (section.Open || section.Corners().Any(x => x) || section.SmoothJoins().Any(x => x))
                return null;
        var vBasis = columns[0].VBasis;
        foreach (var column in columns)
            if (column.Cuts.Count > 0 || column.Collapsed.Any(x => x) || column.Rails.Count > 0
                || column.VBasis.Degree != vBasis.Degree || !column.VBasis.Knots.AsSpan().SequenceEqual(vBasis.Knots))
                return null;
        var nv = columns[0].Grid.GetLength(1);
        var degree = columns.Max(x => x.Basis.Degree);
        var k = loop.Sections.Count;

        // Each column at the one degree: raised exactly where it is lower (the kernel's degree elevation)
        var grids = new H4[count][,];
        var knots = new double[count][];
        var curves = new HCurve[count][];
        for (int j = 0; j < count; j++)
        {
            var column = columns[j];
            curves[j] = new HCurve[k];
            if (column.Basis.Degree == degree)
            {
                (grids[j], knots[j]) = (column.Grid, column.Basis.Knots);
                for (int s = 0; s < k; s++)
                    curves[j][s] = column.Curves[s];
                continue;
            }
            var raised = SurfaceOf(column.Grid, column.Basis, column.VBasis).WithDegree(degree, vBasis.Degree);
            var (nu, poles, weights) = (raised.UControlPointCount, raised.ControlPoints, raised.Weights);
            var grid = new H4[nu, nv];
            for (int i = 0; i < nu; i++)
                for (int m = 0; m < nv; m++)
                    grid[i, m] = H4.Of(poles[i, m], weights.IsEmpty ? 1 : weights[i, m]);
            grids[j] = grid;
            knots[j] = [.. raised.UKnotSequence];
            if (knots[j][0] != 0 || knots[j][^1] != 1)
                return Unjoined(out why, Unjoin.Odd);
            for (int s = 0; s < k; s++)
                curves[j][s] = column.Curves[s].Degree == degree ? column.Curves[s] : HCurve.Of(column.Curves[s].ToBSpline().WithDegree(degree), false);
        }

        var oneSpanAll = knots.All(x => x.Length == 2 * (degree + 1));
        if (degree < 2)
            return Unjoined(out why, Unjoin.Odd);
        // Each column made to run on from the one before at the same pace, in homogeneous coordinates, which is what
        // taking the shared knot out asks (each step the same surface): its weights scaled by one factor to meet the one
        // before's at the row they share; a column of one span (a conic's arc, decision 2712) given the Möbius
        // reparametrization that matches the weights' slope there too (its i-th poles scaled by λ^i: the same surface, its
        // parameter s = λu / (1 − u + λu)); and its width in the joined u set so the slopes across agree. Where no such
        // λ and width make the two sides' slopes one on every row (they meet at an angle between sections, or a column of
        // several rational spans), the loop stays split: a crease is an edge, and a joined face with one would leave the
        // kernel's offset a surface it can't take
        var factors = new double[count];
        var lambdas = new double[count];
        var widths = new double[count];
        (factors[0], lambdas[0], widths[0]) = (1, 1, 1);
        var made = new H4[count][,];
        made[0] = grids[0];
        // The fit is made about the loop's center and in units of its size, so it is the same wherever the loft lies and
        // at any scale (the conditions are unchanged by moving the points and scaling them: homogeneous coordinates
        // (w (P − O) / L, w) are a linear map of (w P, w)), and the weights and the coordinates weigh alike
        var center = loop.Sections[0].Centroid;
        var unit = 1 / Math.Max(loop.Sections.Max(x => x.Size), double.Epsilon);
        H4 Near(H4 h) => new((h.X - h.W * center.X) * unit, (h.Y - h.W * center.Y) * unit, (h.Z - h.W * center.Z) * unit, h.W);
        for (int j = 1; j < count; j++)
        {
            var before = made[j - 1];
            var here = grids[j];
            var (last, nu) = (before.GetLength(0) - 1, here.GetLength(0));
            var (kb, kh) = (knots[j - 1], knots[j]);
            var factor = before[last, 0].W / here[0, 0].W;
            for (int m = 0; m < nv; m++)
                if (!(Math.Abs(before[last, m].W / here[0, m].W - factor) <= 1e-12 * Math.Abs(factor)))
                    return Unjoined(out why, Unjoin.Weights);
            var endPace = degree / (1 - kb[last]);
            var startPace = degree / kh[degree + 1];
            // The slope the one before ends at, over this one's pace at its start: what λ·H1 − H0 must be a positive
            // multiple c of, on every row
            var ends = new H4[nv];
            for (int m = 0; m < nv; m++)
                ends[m] = (endPace / startPace) * (Near(before[last, m]) - Near(before[last - 1, m]));
            var oneSpan = kh.Length == 2 * (degree + 1);
            double lambda = 1, c;
            if (oneSpan)
            {
                // Least squares in (λ, c) over the rows: λ·G1 − c·E = G0
                double a11 = 0, a12 = 0, a22 = 0, r1 = 0, r2 = 0;
                for (int m = 0; m < nv; m++)
                {
                    var (g0, g1, e) = (factor * Near(here[0, m]), factor * Near(here[1, m]), ends[m]);
                    a11 += Dot4(g1, g1);
                    a12 -= Dot4(g1, e);
                    a22 += Dot4(e, e);
                    r1 += Dot4(g1, g0);
                    r2 -= Dot4(e, g0);
                }
                var det = a11 * a22 - a12 * a12;
                lambda = (r1 * a22 - a12 * r2) / det;
                c = (a11 * r2 - a12 * r1) / det;
            }
            else
            {
                double dot = 0, square = 0;
                for (int m = 0; m < nv; m++)
                {
                    var d = factor * (Near(here[1, m]) - Near(here[0, m]));
                    dot += Dot4(ends[m], d);
                    square += Dot4(ends[m], ends[m]);
                }
                c = dot / square;
            }
            if (!(lambda > 0) || !(c > 0) || !double.IsFinite(lambda) || !double.IsFinite(c))
                return Unjoined(out why, Unjoin.Crease, oneSpanAll);
            for (int m = 0; m < nv; m++)
            {
                var d = lambda * (factor * Near(here[1, m])) - factor * Near(here[0, m]);
                var off = d - c * ends[m];
                if (!(Math.Sqrt(Dot4(off, off)) <= 1e-9 * Math.Sqrt(Dot4(d, d))))
                    return Unjoined(out why, Unjoin.Crease, oneSpanAll);
            }
            var grid = new H4[nu, nv];
            var power = factor;
            for (int i = 0; i < nu; i++, power *= lambda)
                for (int m = 0; m < nv; m++)
                    grid[i, m] = power * here[i, m];
            made[j] = grid;
            (factors[j], lambdas[j], widths[j]) = (factor, lambda, widths[j - 1] * c);
        }
        var origins = new double[count + 1];
        for (int j = 0; j < count; j++)
            origins[j + 1] = origins[j] + widths[j];

        // The columns end to end, each shared breakpoint a knot of multiplicity one less than the degree: the knot the
        // join leaves there `degree` times taken out once, which drops the pole the two columns share and moves no other
        // (The NURBS Book, A5.8, where the knot is `degree` times: exact where the surface runs on at the same speed)
        var flat = new List<double>();
        var sizes = new List<int>();
        for (int j = 0; j < count; j++)
        {
            var own = knots[j];
            var nu = grids[j].GetLength(0);
            double At(double x) => j == count - 1 && x == 1 ? origins[count] : origins[j] + widths[j] * x;
            if (j == 0)
                for (int i = 0; i <= degree; i++)
                    flat.Add(0);
            for (int i = degree + 1; i < own.Length - degree - 1; i++)
                flat.Add(At(own[i]));
            for (int i = 0; i < (j == count - 1 ? degree + 1 : degree - 1); i++)
                flat.Add(j == count - 1 ? origins[count] : origins[j + 1]);
            sizes.Add(nu);
        }
        var total = 1 + sizes.Sum(n => n - 1) - (count - 1);
        var joined = new H4[total, nv];
        var at = 0;
        for (int j = 0; j < count; j++)
        {
            var nu = grids[j].GetLength(0);
            var to = j == count - 1 ? nu : nu - 1;
            for (int i = j == 0 ? 0 : 1; i < to; i++, at++)
                for (int m = 0; m < nv; m++)
                    joined[at, m] = made[j][i, m];
        }
        var uBasis = new LoftBasis(degree, [.. flat]);
        if (at != total || uBasis.PoleCount != total)
            return Unjoined(out why, Unjoin.Odd);
        var surface = SurfaceOf(joined, uBasis, vBasis);

        // Checked against each column's own surface at five points of each span across and along
        var reach = 0.0;
        foreach (var p in loop.Points)
            reach = Math.Max(reach, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
        var size = loop.Sections.Max(x => x.Size);
        // 1e-12 of the size, and no finer than the coordinates' own rounding (eight units in the last place of the reach
        // from the origin: no surface there is held nearer, the columns' own neither)
        var tolerance = 1e-12 * size + 8 * 2.220446049250313e-16 * reach;
        var (vValues, _) = vBasis.Distinct();
        for (int j = 0; j < count; j++)
        {
            var own = SurfaceOf(columns[j].Grid, columns[j].Basis, columns[j].VBasis);
            var (uValues, _) = columns[j].Basis.Distinct();
            for (int a = 0; a + 1 < uValues.Length; a++)
                for (int b = 0; b + 1 < vValues.Length; b++)
                    for (int x = 0; x <= 4; x++)
                        for (int y = 0; y <= 4; y++)
                        {
                            var u = uValues[a] + (uValues[a + 1] - uValues[a]) * x / 4;
                            var w = vValues[b] + (vValues[b + 1] - vValues[b]) * y / 4;
                            if (!(surface.Evaluate(origins[j] + widths[j] * u, w).DistanceTo(own.Evaluate(Mobius(u, lambdas[j]), w)) <= tolerance))
                                return Unjoined(out why, Unjoin.Strays);
                        }
        }

        // Each section's curve round the loop, joined as the columns are (its own weights scaled to meet at each shared
        // breakpoint), and checked as they are against each column's curve
        var rows = new HCurve[k];
        for (int s = 0; s < k; s++)
        {
            var list = new List<H4>();
            var (scale, lastWeight) = (1.0, 1.0);
            for (int j = 0; j < count; j++)
            {
                var curve = curves[j][s];
                if (curve.Knots.Length != knots[j].Length || !curve.Knots.AsSpan().SequenceEqual(knots[j]))
                    return Unjoined(out why, Unjoin.Odd);
                // Its last pole as made here, λ^n of the one before's (its first is the one before's last, kept)
                if (j > 0)
                    scale *= lastWeight / curve.Poles[0].W;
                var to = j == count - 1 ? curve.Poles.Length : curve.Poles.Length - 1;
                var power = scale;
                for (int i = 0; i < curve.Poles.Length; i++, power *= lambdas[j])
                    if (i >= (j == 0 ? 0 : 1) && i < to)
                        list.Add(power * curve.Poles[i]);
                lastWeight = (power / lambdas[j]) * curve.Poles[^1].W;
            }
            var row = new HCurve(degree, [.. flat], [.. list]);
            if (row.Poles.Length != total)
                return Unjoined(out why, Unjoin.Odd);
            for (int j = 0; j < count; j++)
            {
                var (uValues, _) = LoftBasis.DistinctKnots(curves[j][s].Knots);
                for (int a = 0; a + 1 < uValues.Length; a++)
                    for (int x = 0; x <= 4; x++)
                    {
                        var u = uValues[a] + (uValues[a + 1] - uValues[a]) * x / 4;
                        if (!(row.PointAt(origins[j] + widths[j] * u).DistanceTo(curves[j][s].PointAt(Mobius(u, lambdas[j]))) <= tolerance))
                            return Unjoined(out why, Unjoin.Strays);
                    }
            }
            rows[s] = row;
        }
        return new JoinedLoop { Grid = joined, U = uBasis, V = vBasis, Surface = surface, Curves = rows, Count = count, End = origins[count] };
    }

    private enum Unjoin { Odd, Weights, Crease, Strays }

    // Why a loop without corners stays split, for the info modeling.loft-faces-split (decision 94603)
    private static JoinedLoop? Unjoined(out string? why, Unjoin reason, bool oneSpan = true)
    {
        why = reason switch
        {
            Unjoin.Crease when !oneSpan => "its faces are rational B-splines of several spans (as fitted to pair evenly, or a conic beside a spline), which can't be joined smooth across exactly",
            Unjoin.Crease => "its faces meet at a slight angle between the sections (the pairing joins the sections' curves at paces in different ratios there), and one face round would hold that crease",
            Unjoin.Weights => "its faces' weights don't meet in one ratio along a shared edge",
            Unjoin.Strays => "joined, its surface or a section's curve would stray from its faces' past 1e-12 of its size",
            _ => "its faces couldn't be brought to one form to join",
        };
        return null;
    }

    // A Möbius reparametrization of [0, 1] (λ^i on a Bézier's i-th poles gives the same curve at s(u))
    private static double Mobius(double u, double lambda) => lambda * u / (1 - u + lambda * u);

    private static double Dot4(H4 a, H4 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z + a.W * b.W;

    /// <summary>
    /// The exact surfaces of a joined loop's bands (decision 94602), or null: every section a circle (one or more arcs of
    /// it) on one axis, no tip, not a ring. Each band's surface, from the joined surface's curve along its seam (its
    /// meridian, in the plane of the axis and the seam): where that is straight, the cylinder or cone through the band's two
    /// circles; else the surface of revolution of the meridian over the band. Each is checked against the joined surface
    /// at seventeen points of each span across it and five along, within <paramref name="tolerance"/> (the plain faces' of decision
    /// 3377), and its normal must point the way the joined surface's does; where either fails, null, and the loop keeps
    /// the joined B-spline surface.
    /// </summary>
    private static ExactBand[]? ExactOf(Loop loop, JoinedLoop join, (int Bottom, int Top, double V0, double V1)[] bands, (double V, int Section)[] rows,
                                        Func<int, bool> plain, int first, double tolerance)
    {
        var sections = loop.Sections;
        if (rows.Any(r => !plain(r.Section)))
            return null;
        // Each section's circle: all its pieces arcs of one circle
        var circles = new Circle3D[sections.Count];
        for (int s = 0; s < sections.Count; s++)
        {
            Circle3D? one = null;
            foreach (var piece in sections[s].Pieces)
            {
                if (piece.Curve.Kind != CurveKind.Circle || !piece.Curve.TryGetCircle(out var circle))
                    return null;
                if (one is { } c && !(c.Axis.Origin.DistanceTo(circle.Axis.Origin) <= tolerance && Math.Abs(c.Radius - circle.Radius) <= tolerance
                                      && new Vector3D(c.Axis.Direction).Cross(new Vector3D(circle.Axis.Direction)).Magnitude <= 1e-9))
                    return null;
                one ??= circle;
            }
            if (one is null)
                return null;
            circles[s] = one.Value;
        }
        // One axis: the first section's normal (the loft's way there), through its center
        var axis = sections[0].Normal.Normalized();
        var origin = circles[0].Axis.Origin;
        for (int s = 0; s < sections.Count; s++)
        {
            var d = circles[s].Axis.Origin - origin;
            if (!(new Vector3D(circles[s].Axis.Direction).Cross(axis).Magnitude <= 1e-9) || !((d - axis * d.Dot(axis)).Magnitude <= tolerance))
                return null;
        }
        // The meridian: the joined surface's curve along its seam, in the plane of the axis and the first seam point
        var meridian = IsoAcross(join.Grid, join.U, join.V, 0);
        var seam0 = meridian.Evaluate(join.V.Knots[0]);
        var radial = seam0 - origin - axis * (seam0 - origin).Dot(axis);
        if (!(radial.Magnitude > tolerance))
            return null;
        var ex = radial.Normalized();
        var ey = axis.Cross(ex);
        var (vValues, _) = join.V.Distinct();
        foreach (var w in vValues.SelectMany((x, i) => i + 1 < vValues.Length ? Enumerable.Range(0, 4).Select(m => x + (vValues[i + 1] - x) * m / 4) : [x]))
        {
            var p = meridian.Evaluate(w) - origin;
            if (!(Math.Abs(p.Dot(ey)) <= tolerance) || !(p.Dot(ex) > 0))
                return null;
        }
        var frameOf = (Point3D at) => new CoordinateSystem(at, axis.ToDirection(), ex.ToDirection());
        var made = new ExactBand[bands.Length];
        var (uValues, _) = join.U.Distinct();
        for (int b = 0; b < bands.Length; b++)
        {
            var (v0, v1) = (bands[b].V0, bands[b].V1);
            var (bottom, top) = (rows[bands[b].Bottom].Section - first, rows[bands[b].Top].Section - first);
            var (p0, p1) = (meridian.Evaluate(v0), meridian.Evaluate(v1));
            var piece = (BSplineCurve3D)meridian.Segmented(v0, v1, 1e-15);
            // Straight: every pole of the band's meridian on the chord between its ends
            var chord = p1 - p0;
            var length = chord.Magnitude;
            var straight = length > tolerance && piece.ControlPoints.ToArray().All(q =>
            {
                var d = q - p0;
                var along = d.Dot(chord) / (length * length);
                return (d - chord * along).Magnitude <= tolerance && along >= -1e-12 && along <= 1 + 1e-12;
            });
            Func<Point3D, double> distance;
            ExactBand band;
            if (straight)
            {
                var (ca, cb) = (circles[bottom], circles[top]);
                var h = (cb.Axis.Origin - ca.Axis.Origin).Dot(axis);
                if (!(Math.Abs(h) > tolerance))
                    return null;
                var (ra, rb) = (ca.Radius, cb.Radius);
                var frame = frameOf(ca.Axis.Origin);
                if (Math.Abs(rb - ra) <= tolerance)
                {
                    var surface = new CylindricalSurface(frame, ra);
                    distance = p =>
                    {
                        var d = p - ca.Axis.Origin;
                        return Math.Abs((d - axis * d.Dot(axis)).Magnitude - ra);
                    };
                    var line = new LineCurve3D(p0, chord.ToDirection());
                    band = new ExactBand(surface, 0, h, line, new Interval(0, length),
                        Segment2D(new Point2D(2 * Math.PI, 0), new Point2D(2 * Math.PI, h), 0, length), Segment2D(new Point2D(0, 0), new Point2D(0, h), 0, length));
                }
                else
                {
                    var angle = Math.Atan2(rb - ra, h);
                    var (sin, cos) = (Math.Sin(angle), Math.Cos(angle));
                    // A cone's semi-angle must be under a right angle either way: a section side on to its neighbor isn't one
                    if (!(cos > 1e-9) || h < 0)
                        return null;
                    var surface = new ConicalSurface(frame, Kerf.Geometry.Angle.FromRadians(angle), ra);
                    distance = p =>
                    {
                        var d = p - ca.Axis.Origin;
                        var along = d.Dot(axis);
                        return Math.Abs((d - axis * along).Magnitude - (ra + along * sin / cos)) * cos;
                    };
                    var line = new LineCurve3D(p0, chord.ToDirection());
                    var vTop = h / cos;
                    band = new ExactBand(surface, 0, vTop, line, new Interval(0, length),
                        Segment2D(new Point2D(2 * Math.PI, 0), new Point2D(2 * Math.PI, vTop), 0, length), Segment2D(new Point2D(0, 0), new Point2D(0, vTop), 0, length));
                }
            }
            else
            {
                // A surface of revolution of a curved meridian is held back (decision 94604): a Boolean on it cost up to
                // three times the split loft's (10 rings of radius 10 − 3|sin 0.9i|: a box cut 307 ms against 119), where
                // a cylinder or cone costs a fifth; such a loop is a joined B-spline, held back too (94603), so split
                if (!RevolutionOn.Value)
                    return null;
                var surface = new RevolutionSurface(piece, new Axis3D(origin, axis.ToDirection()));
                distance = null!;
                band = new ExactBand(surface, v0, v1, piece, new Interval(v0, v1),
                    new LineCurve2D(new Point2D(2 * Math.PI, 0), new Direction2D(0, 1)), new LineCurve2D(new Point2D(0, 0), new Direction2D(0, 1)));
            }
            // The joined surface on it at seventeen points of each span across (every 11° of a half circle) and five along the band (review F5), and facing the same way
            var inBand = vValues.Where(x => x > v0 && x < v1).Prepend(v0).Append(v1).ToArray();
            for (int a = 0; a + 1 < uValues.Length; a++)
                for (int c = 0; c + 1 < inBand.Length; c++)
                    for (int x = 0; x <= 16; x++)
                        for (int y = 0; y <= 4; y++)
                        {
                            var u = uValues[a] + (uValues[a + 1] - uValues[a]) * x / 16;
                            var w = inBand[c] + (inBand[c + 1] - inBand[c]) * y / 4;
                            var d = join.Surface.Derivatives(u, w, 1);
                            var p = d.Point;
                            var off = p - origin;
                            var turn = Math.Atan2(off.Dot(ey), off.Dot(ex));
                            if (turn < 0)
                                turn += 2 * Math.PI;
                            double gap;
                            Vector3D normal;
                            if (band.Surface is RevolutionSurface revolution)
                            {
                                var e = revolution.Derivatives(turn, w, 1);
                                gap = e.Point.DistanceTo(p);
                                normal = e.DerivativeU.Cross(e.DerivativeV);
                            }
                            else
                            {
                                gap = distance(p);
                                // A cylinder's and a cone's normal there: out from the axis (less the cone's lean), as u runs
                                // anticlockwise about the axis and v along it
                                var r = off - axis * off.Dot(axis);
                                normal = band.Surface is ConicalSurface cone ? r.Normalized() * Math.Cos(cone.SemiAngle.Radians) - axis * Math.Sin(cone.SemiAngle.Radians) : r;
                            }
                            if (!(gap <= tolerance))
                                return null;
                            var own = d.DerivativeU.Cross(d.DerivativeV);
                            if (own.Magnitude > 0 && normal.Magnitude > 0 && !(own.Dot(normal) > 0))
                                return null;
                        }
            made[b] = band;
        }
        (join.Axis, join.Circles) = (axis, circles);
        return made;
    }

    /// <summary>A grid's curve along the loft at <paramref name="u"/> across it, exactly (its poles' columns there).</summary>
    private static BSplineCurve3D IsoAcross(H4[,] grid, LoftBasis uBasis, LoftBasis vBasis, double u)
    {
        var (nu, nv) = (grid.GetLength(0), grid.GetLength(1));
        var row = uBasis.Row(u, 0);
        var poles = new H4[nv];
        for (int m = 0; m < nv; m++)
        {
            var h = new H4(0, 0, 0, 0);
            for (int i = 0; i < nu; i++)
                if (row[i] != 0)
                    h += row[i] * grid[i, m];
            poles[m] = h;
        }
        return new HCurve(vBasis.Degree, [.. vBasis.Knots], poles).ToBSpline();
    }

    /// <summary>A grid's curve across it at <paramref name="v"/> along the loft, exactly (its poles' rows there).</summary>
    private static BSplineCurve3D IsoAlong(H4[,] grid, LoftBasis uBasis, LoftBasis vBasis, double v)
    {
        var (nu, nv) = (grid.GetLength(0), grid.GetLength(1));
        var row = vBasis.Row(v, 0);
        var poles = new H4[nu];
        for (int i = 0; i < nu; i++)
        {
            var h = new H4(0, 0, 0, 0);
            for (int m = 0; m < nv; m++)
                if (row[m] != 0)
                    h += row[m] * grid[i, m];
            poles[i] = h;
        }
        return new HCurve(uBasis.Degree, [.. uBasis.Knots], poles).ToBSpline();
    }
}
