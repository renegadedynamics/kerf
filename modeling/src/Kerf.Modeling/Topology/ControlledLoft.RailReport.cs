using System.Globalization;

namespace Kerf.Modeling;

// What a loft reports of each rail (decision 3283), measured on the faces as made: how far its edge strays from
// the rail, how sharply it bends beside the rail against its inputs, how differently the rails are spaced, and the jump in
// curvature where a rail's map is only slope-continuous.
internal static partial class ControlledLoft
{
    // The strain past which a rail's report warns (the owner's ruling, 11 December 2026: ordinary cases measure about 1, a
    // fluted body drawn on purpose 3.7, a ridge forced between rails 10° apart 20.8)
    private const double StrainWarning = 5;

    private static LoftReport.RailReport RailReportOf(RailPath rail, List<RailPath> rails, List<Loop> loops, int first, int count, double[] v,
        Frame frame, double size, LoftInterpolation rule)
    {
        var r = rail.Index;
        var tol = 1e-7 * Math.Max(1, size);
        // Its edge: the boundary of the column that starts at its crossing (or ends there, at an open loop's end)
        Func<double, Point3D>? edge = null;
        List<Column> beside = [];
        foreach (var loop in loops)
        {
            var n = loop.Columns.Length;
            var breaks = loop.Sections[0].Open ? n + 1 : n;
            for (int j = 0; j < breaks && edge is null; j++)
                if (loop.Points[0, j].DistanceTo(rail.Crossings[first]) <= tol)
                {
                    var column = loop.Columns[Math.Min(j, n - 1)];
                    var side = j == n ? 1.0 : 0.0;
                    edge = x => EvalH(column.Grid, column.Basis, column.VBasis, side, x).Point;
                }
            beside.AddRange(loop.Columns.Where(c => c.Rails.Contains(r)));
        }
        // No edge runs along it: the loft isn't led by it, so its deviation isn't 0 but unknown, and the loft is refused
        // (decision 83302; before, the report said 0). Where its crossing lies within a millionth of the way round of the
        // seam or another joined point, the faces are cut there and not at it
        if (edge is null)
        {
            var nearest = loops.Min(loop => Enumerable.Range(0, loop.Points.GetLength(1)).Min(j => loop.Points[0, j].DistanceTo(rail.Crossings[first])));
            throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                $"The loft doesn't follow rail {r + 1}: none of its edges starts where the rail crosses section {first + 1}, the nearest starting {nearest:G3} mm away. Start the rail exactly at that point (a seam, a connector's or a tag's point, or another rail), or move it further off."),
                [("rail", r), ("section", first), ("distance", nearest), ("tolerance", tol)]);
        }
        // How far its edge strays from the rail (decision 98702): on every span of the edge's basis and of the rail's own
        // (its knots and cuts along the loft), at the degree plus two points a span (eight at least), every local largest
        // above rounding's level refined by Brent's method between its neighbors; and at each crossing
        double deviation = 0;
        var scale = RailScale(rail, loops);
        var basis = beside.Count > 0 ? beside[0].VBasis : loops[0].Columns[0].VBasis;
        var (values, _) = basis.Distinct();
        var along = DenseMeasure.Sites(0, 1, values.Concat(rail.Knots.Select(x => x.V)).Concat(rail.Cuts).Concat(v.Take(count)),
                                       Math.Max(8, Math.Max(basis.Degree, rail.Degree) + 2));
        // Against the rail as drawn: where it was fitted, each place's nearest point on the drawn rail (review 1, S3)
        double Off(double x) => rail.Drawn is { } drawn ? Nearest(drawn, edge(x)).Distance : edge(x).DistanceTo(rail.AtV(x).Point);
        deviation = DenseMeasure.LargestAt(Off, along, Figure.RoundingAllowance(0, scale)).Value;
        for (int s = 0; s < count; s++)
            deviation = Math.Max(deviation, edge(v[s]).DistanceTo(rail.Crossings[s]));
        // Raised by its rounding (decision 98701), and judged against the edges' tolerance as stated
        var figure = Figure.Measured(deviation, scale);
        deviation = figure.Value;
        if (!(deviation <= EdgeTolerance))
            throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                $"The loft strays {deviation:G3} mm from rail {r + 1}, beyond {EdgeTolerance:G1} mm."), [("rail", r), ("largest", deviation), ("tolerance", EdgeTolerance)]);

        // Strain: its faces' sharpest bending over the sharpest of what they're made from (the loft without rails there,
        // the sections, the rails)
        double made = 0, inputs = 0;
        foreach (var column in beside)
        {
            for (int a = 1; a <= 5; a++)
                for (int b = 1; b <= 19; b++)
                {
                    var (u, x) = (a / 6.0, b / 20.0);
                    made = Math.Max(made, Bending(column.Grid, column.Basis, column.VBasis, u, x));
                    if (column.Plain is { } plain)
                        inputs = Math.Max(inputs, Bending(plain.Grid, plain.U, plain.V, u, x));
                }
            for (int s = 0; s < count; s++)
                for (int a = 0; a <= 8; a++)
                    inputs = Math.Max(inputs, CurveBending(column.Curves[s], a / 8.0));
        }
        foreach (var other in rails.Where(x => beside.Any(c => c.Rails.Contains(x.Index))))
            for (int b = 0; b <= 40; b++)
                inputs = Math.Max(inputs, RailBending(other, b / 40.0));
        var strain = inputs > 0 ? made / inputs : 0;
        if (strain > StrainWarning)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftRailStrained, string.Create(CultureInfo.InvariantCulture,
                $"Beside rail {r + 1} the loft bends {strain:G3} times as sharply as anything it is made from there: a ridge the rail forces between its neighbors. Ease the rail, or give the rails beside it more room."))
                .WithValue("rail", r).WithValue("strain", strain));

        // How differently it and the rails it is blended with are spaced: their heights along the axis at one v, less their
        // difference at the sections
        double spread = 0;
        foreach (var other in rails.Where(x => x != rail && beside.Any(c => c.Rails.Contains(x.Index) && c.Rails.Contains(r))))
        {
            double Diff(double x) => frame.Of(rail.AtV(x).Point).Z - frame.Of(other.AtV(x).Point).Z;
            var atSections = Enumerable.Range(0, count).Select(s => Diff(v[s])).ToArray();
            double Spread(double x)
            {
                int s = 0;
                while (s < count - 2 && x > v[s + 1])
                    s++;
                var f = (x - v[s]) / (v[s + 1] - v[s]);
                return Math.Abs(Diff(x) - (atSections[s] + f * (atSections[s + 1] - atSections[s])));
            }
            // Measured (decision 98702): at 201 even places and on every span of both rails along the loft (their knots,
            // cuts and the sections), every local largest above rounding's level refined
            double[] sites = [.. DenseMeasure.Sites(0, 1, rail.Knots.Select(x => x.V).Concat(other.Knots.Select(x => x.V)).Concat(rail.Cuts).Concat(other.Cuts).Concat(v.Take(count)),
                                                    Math.Max(8, Math.Max(rail.Degree, other.Degree) + 2))
                .Concat(Enumerable.Range(0, 201).Select(b => b / 200.0)).Distinct().Order()];
            spread = Math.Max(spread, DenseMeasure.LargestAt(Spread, sites, Figure.RoundingAllowance(0, scale)).Value);
        }
        // (warned by the loft, once its poles are counted: WarnParametersDiffer)

        // The jump in curvature across a middle section, where its map is slope-continuous only (a Möbius span's end)
        double jump = 0;
        var firstBreak = -1;
        // What the jump, a relative curvature, rounds with (decision 98701): the shortest span of the faces beside the rail
        // across and along, their largest degree
        double jumpSpan = 0;
        int jumpDegree = 2;
        foreach (var column in beside)
        {
            jumpDegree = Math.Max(jumpDegree, Math.Max(column.Basis.Degree, column.VBasis.Degree));
            foreach (var curve in column.Curves)
            {
                var (knots, _) = curve.Basis.Distinct();
                for (int a = 0; a + 1 < knots.Length; a++)
                {
                    // Its polyline through its middle; spans under a billionth of the size are knots within rounding
                    var middle = curve.PointAt(0.5 * (knots[a] + knots[a + 1]));
                    double length = curve.PointAt(knots[a]).DistanceTo(middle) + middle.DistanceTo(curve.PointAt(knots[a + 1]));
                    if (length > 1e-9 * size)
                        jumpSpan = jumpSpan > 0 ? Math.Min(jumpSpan, length) : length;
                }
            }
        }
        double jumpScale = PatchBuilder.CurvatureScale(scale, size, jumpSpan, jumpDegree);
        // Measured across each face (decision 98702): on every span of its basis across (its knots in u), at the degree plus
        // two places a span (five at least), every local largest refined
        foreach (var cut in rail.Cuts.Where(x => v.Take(count).Any(vs => Math.Abs(vs - x) < 1e-12)))
            foreach (var column in beside)
            {
                double Jump(double u)
                {
                    var (below, above) = (IsoBending(column, u, cut - 1e-7), IsoBending(column, u, cut + 1e-7));
                    return Math.Abs(above - below) / Math.Max(1e-300, Math.Max(above, below));
                }
                var (knots, _) = column.Basis.Distinct();
                var (here, _) = DenseMeasure.LargestAt(Jump, DenseMeasure.Sites(0, 1, knots, Math.Max(4, column.Basis.Degree + 2)),
                                                       Figure.RoundingAllowance(0, jumpScale));
                if (here > jump)
                    (jump, firstBreak) = (here, Array.FindIndex(v, vs => Math.Abs(vs - cut) < 1e-12));
            }
        rail.CurvatureJump = jump;
        if (rule == LoftInterpolation.Smooth && jump > 1e-7)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftRailCurvatureBreak, string.Create(CultureInfo.InvariantCulture,
                $"Rail {r + 1}'s crossings aren't spaced as the sections are, so beside it this Smooth loft is only slope-continuous across section {firstBreak + 1}, its curvature jumping by {jump:P2} there. Space the rail's points as the sections are spaced, or use RailsByHeight."))
                .WithValue("rail", r).WithValue("section", firstBreak).WithValue("jump", jump));

        return new LoftReport.RailReport
        {
            Crossings = [.. rail.Crossings],
            // Measured on every span, every peak refined (decision 98702); the strain a ratio of two figures on a fixed grid, an
            // estimate (decision 97601)
            Deviation = figure,
            TrimmedStart = rail.TrimmedStart,
            TrimmedEnd = rail.TrimmedEnd,
            Strain = new Figure(strain, FigureBasis.Estimate),
            ParameterSpread = Figure.Measured(spread, scale),
            CurvatureJump = Figure.Measured(jump, jumpScale),
            Fitted = rail.Fitted,
        };
    }

    /// <summary>What a rail's figures round with (decision 98701): the largest coordinate magnitude of its pieces' poles, its
    /// crossings and the loft's columns' poles.</summary>
    private static double RailScale(RailPath rail, List<Loop> loops)
    {
        static double Of(Point3D p) => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)));
        double most = rail.Crossings.Select(Of).DefaultIfEmpty(0).Max();
        foreach (var piece in rail.Pieces)
            foreach (var h in piece.Poles)
                if (h.W != 0)
                    most = Math.Max(most, Of(h.Point));
        foreach (var loop in loops)
            foreach (var column in loop.Columns)
                foreach (var h in column.Grid)
                    if (h.W != 0)
                        most = Math.Max(most, Of(h.Point));
        return most;
    }

    /// <summary>A surface's largest principal curvature at (u, v), from its homogeneous derivatives; 0 where its normal vanishes.</summary>
    private static double Bending(H4[,] grid, LoftBasis uBasis, LoftBasis vBasis, double u, double v)
    {
        var (us, vs) = (uBasis.Span(u), vBasis.Span(v));
        var du = uBasis.Derivatives(us, u, 2);
        var dv = vBasis.Derivatives(vs, v, 2);
        H4 Sum(int a, int b)
        {
            var h = H4.Zero;
            for (int i = 0; i <= uBasis.Degree; i++)
                for (int m = 0; m <= vBasis.Degree; m++)
                    h += (du[a, i] * dv[b, m]) * grid[us - uBasis.Degree + i, vs - vBasis.Degree + m];
            return h;
        }
        var (a0, au, av, auu, auv, avv) = (Sum(0, 0), Sum(1, 0), Sum(0, 1), Sum(2, 0), Sum(1, 1), Sum(0, 2));
        var w = a0.W;
        var s = a0.Spatial / w;
        var su = (au.Spatial - au.W * s) / w;
        var sv = (av.Spatial - av.W * s) / w;
        var suu = (auu.Spatial - 2 * au.W * su - auu.W * s) / w;
        var svv = (avv.Spatial - 2 * av.W * sv - avv.W * s) / w;
        var suv = (auv.Spatial - au.W * sv - av.W * su - auv.W * s) / w;
        var cross = su.Cross(sv);
        if (!(cross.Magnitude > 1e-300))
            return 0;
        var n = cross / cross.Magnitude;
        // The first and second fundamental forms
        double e1 = su.Dot(su), f1 = su.Dot(sv), g1 = sv.Dot(sv), e2 = suu.Dot(n), f2 = suv.Dot(n), g2 = svv.Dot(n);
        var det = e1 * g1 - f1 * f1;
        var mean = (e1 * g2 - 2 * f1 * f2 + g1 * e2) / (2 * det);
        var gauss = (e2 * g2 - f2 * f2) / det;
        var root = Math.Sqrt(Math.Max(0, mean * mean - gauss));
        return Math.Max(Math.Abs(mean + root), Math.Abs(mean - root));
    }

    private static double CurveBending(HCurve curve, double u)
    {
        if (curve.Degree == 0)
            return 0;
        var (a0, a1, a2) = (curve.Evaluate(u), curve.Evaluate(u, 1), curve.Evaluate(u, 2));
        var w = a0.W;
        var p = a0.Spatial / w;
        var d1 = (a1.Spatial - a1.W * p) / w;
        var d2 = (a2.Spatial - 2 * a1.W * d1 - a2.W * p) / w;
        var speed = d1.Magnitude;
        return speed > 1e-300 ? d1.Cross(d2).Magnitude / (speed * speed * speed) : 0;
    }

    private static double RailBending(RailPath rail, double v)
    {
        const double h = 1e-5;
        var (a, b, c) = (rail.AtV(Math.Max(0, v - h)).Point, rail.AtV(v).Point, rail.AtV(Math.Min(1, v + h)).Point);
        var (d1, d2) = ((c - a) / (2 * h), ((c - b) - (b - a)) / (h * h));
        var speed = d1.Magnitude;
        return speed > 1e-300 ? d1.Cross(d2).Magnitude / (speed * speed * speed) : 0;
    }

    /// <summary>The curvature of a column's curve along the loft at (u, v).</summary>
    private static double IsoBending(Column column, double u, double v)
    {
        var row = column.Basis.Row(u, 0);
        var poles = new H4[column.Grid.GetLength(1)];
        for (int m = 0; m < poles.Length; m++)
        {
            var h = H4.Zero;
            for (int i = 0; i < row.Length; i++)
                if (row[i] != 0)
                    h += row[i] * column.Grid[i, m];
            poles[m] = h;
        }
        return CurveBending(new HCurve(column.VBasis.Degree, [.. column.VBasis.Knots], poles), v);
    }

    /// <summary>
    /// The warning for rails parametrized differently (review 2, S6): their spread, what it costs (the loft's poles against
    /// about as many as rails on one parameter would give: each column's poles across times the most poles along of the
    /// loft and of its rails) and the remedy that works, drawing the rails on one parameter.
    /// </summary>
    private static void WarnParametersDiffer(List<RailPath> rails, IReadOnlyList<LoftReport.RailReport> reports, List<Loop> loops, int poleCount, double size)
    {
        var differ = Enumerable.Range(0, reports.Count).Where(i => reports[i].ParameterSpread.Value > 1e-7 * Math.Max(1, size)).ToList();
        if (differ.Count == 0)
            return;
        var along = rails.Max(rail => rail.Pieces.Sum(p => p.Poles.Length) - (rail.Pieces.Count - 1));
        var light = 0;
        foreach (var loop in loops)
            foreach (var column in loop.Columns)
            {
                var plain = column.Plain;
                var (across, alongPlain) = plain is null ? (column.Grid.GetLength(0), column.Grid.GetLength(1)) : (plain.Grid.GetLength(0), plain.Grid.GetLength(1));
                light += across * Math.Max(alongPlain, along);
            }
        var spread = differ.Max(i => reports[i].ParameterSpread.Value);
        var which = differ.Count == 1 ? $"Rail {differ[0] + 1} is" : $"Rails {string.Join(", ", differ.Select(i => i + 1))} are";
        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftRailParametersDiffer, string.Create(CultureInfo.InvariantCulture,
            $"{which} parametrized differently from the rails blended with them (at one parameter they lie up to {spread:G3} mm apart along the loft), so the loft blends them as rails that differ and needs {poleCount} poles instead of about {light}, which makes later Booleans and meshing slower. Draw the rails on one parameter to make it lighter: Béziers of one degree, or BSplines with the same knots, each reaching the sections at the same parameters (a Spline is parametrized by its points' spacing, so Splines through points at the same heights still differ where the rails' shapes do)."))
            .WithValue("rail", differ[0]).WithValue("spread", spread).WithValue("poles", poleCount).WithValue("lighter", light));
    }
}
