namespace Kerf.Modeling;

/// <summary>
/// A network surface fitted within a tolerance (<see cref="NetworkFit.WithinTolerance"/>, decisions 3543 to 3546): each
/// family's curves refitted as cubic B-splines on one knot vector the family shares, every curve crossing the other family
/// at the same parameters and through the same points, and the Gordon surface (the sections' skin plus the rails' skin
/// less the surface through the crossings) summed directly on those knots, so it has exactly the fitted curves' poles
/// each way: no knots merged, no degree raised.
/// </summary>
/// <remarks>
/// The kernel's Gordon isn't used: it finds the crossings again by its own search, to about 1e-8 of a parameter, takes
/// curves more than 1e-9 off the shared parameters as needing reparametrization, and gives each one knots of its own,
/// which the skins then merge (decision 3543). Here the crossing parameters are shared by construction. The blending
/// functions across each family are the cubic spline through the crossing parameters, whose knots (the averages of three
/// parameters running) are knots of the fit, so the skins lie in the fitted curves' own spline space, and the surface's
/// line along each fitted curve is that curve to rounding. How far each fitted curve is from the curve given is measured
/// here, at matched parameters, densely and refined about the largest; the surface is measured against the curves given
/// afterwards like any other.
/// </remarks>
internal static class NetworkFitting
{
    private const int Degree = 3;
    // The most spans a family's knots may take before the fit is given up as not within the limit
    internal const int MostSpans = 128;
    // Points per span each curve is fitted to, and (other) points per span it is checked at
    private const int FitsPerSpan = 6, ChecksPerSpan = 8;

    /// <summary>One curve of a family: its curve and range; by the other family's curves as given, the parameter where it
    /// crosses each, the point where the two meet (the same point for both curves), and whether that point is within the
    /// tolerance of its start or its end; and its knots inside the range, where it is a B-spline.</summary>
    internal readonly record struct Curve(Curve3D Shape, Interval Range, double[] Crossings, Point3D[] Meets, bool[] AtStart, bool[] AtEnd,
                                          double[] Knots, bool Closed);

    /// <summary>A fitted curve past the limit at the most spans: which, how far, and where.</summary>
    internal readonly record struct Loose(bool IsSection, int Index, double Deviation, Point3D At, int Spans);

    /// <summary>The fitted surface; the v of each section and the u of each rail on it, ascending; and each curve's
    /// fitted curve's distance from the curve given at matched parameters, in the order given.</summary>
    internal sealed record Fitted(BSplineSurface Surface, double[] SectionV, double[] RailU, double[] SectionDeviation, double[] RailDeviation);

    /// <summary>What came of fitting: the surface; or why this network isn't one this fits (a closed curve); or the curve
    /// that couldn't be fitted within the limit.</summary>
    internal readonly record struct Outcome(Fitted? Fit, string? Unsupported, Loose? Loose);

    internal static Outcome Fit(IReadOnlyList<Curve> sections, IReadOnlyList<Curve> rails, double within, CancellationToken token)
    {
        if (sections.Any(c => c.Closed) || rails.Any(c => c.Closed))
            return new(null, "a closed curve", null);
        var s = Fit(sections, true, within, token);
        if (s.Family is not { } fs)
            return new(null, s.Unsupported, s.Loose);
        var r = Fit(rails, false, within, token);
        if (r.Family is not { } fr)
            return new(null, r.Unsupported, r.Loose);

        // The Gordon sum on the shared knots. With M the blending functions across the rails (in u, one a rail, 1 at its
        // own u and 0 at the others'), L those across the sections (in v), C the sections, D the rails and P the crossings:
        //   G(u, v) = sum_i C_i(u) L_i(v) + sum_j M_j(u) D_j(v) - sum_ij P_ij M_j(u) L_i(v)
        // which is C_i along v_i and D_j along u_j because every C_i(u_j) and D_j(v_i) is P_ij
        int nu = fs.PoleCount, nv = fr.PoleCount, ns = sections.Count, nr = rails.Count;
        var flat = new Point3D[nu * nv];
        var x = new double[nu * nv];
        var y = new double[nu * nv];
        var z = new double[nu * nv];
        for (int k = 0; k < ns; k++)
        {
            // Sections in their order along the rails: fr.Order; rails in their order along the sections: fs.Order
            Cancellation.ThrowIfRequested(token);
            int i = fr.Order[k];
            var l = fr.Cardinal[k];
            for (int a = 0; a < nu; a++)
            {
                var c = fs.Poles[i][a];
                double cx = c.X, cy = c.Y, cz = c.Z;
                for (int q = 0; q < nr; q++)
                {
                    var p = sections[i].Meets[fs.Order[q]];
                    double m = fs.Cardinal[q][a];
                    (cx, cy, cz) = (cx - m * p.X, cy - m * p.Y, cz - m * p.Z);
                }
                for (int b = 0; b < nv; b++)
                {
                    x[a * nv + b] += cx * l[b];
                    y[a * nv + b] += cy * l[b];
                    z[a * nv + b] += cz * l[b];
                }
            }
        }
        for (int q = 0; q < nr; q++)
        {
            var d = fr.Poles[fs.Order[q]];
            var m = fs.Cardinal[q];
            for (int a = 0; a < nu; a++)
                for (int b = 0; b < nv; b++)
                {
                    x[a * nv + b] += m[a] * d[b].X;
                    y[a * nv + b] += m[a] * d[b].Y;
                    z[a * nv + b] += m[a] * d[b].Z;
                }
        }
        for (int k = 0; k < flat.Length; k++)
            flat[k] = new Point3D(x[k], y[k], z[k]);
        var (uk, um) = Distinct(fs.Knots);
        var (vk, vm) = Distinct(fr.Knots);
        var surface = new BSplineSurface(new Grid<Point3D>(flat, nu, nv), uk, vk, um, vm, Degree, Degree);
        return new(new Fitted(surface, fr.Targets, fs.Targets, fs.Deviation, fr.Deviation), null, null);
    }

    // A family fitted: the other family's curves in their order along it, the parameters they cross at, the clamped knot
    // sequence, each crossing's blending function on those knots, and each curve's poles (by the order given)
    private sealed record Family(int[] Order, double[] Targets, double[] Knots, int PoleCount, double[][] Cardinal, Point3D[][] Poles, double[] Deviation);

    private static (Family? Family, string? Unsupported, Loose? Loose) Fit(IReadOnlyList<Curve> family, bool isSection, double within, CancellationToken token)
    {
        // Each curve's crossings as fractions of its range, turned so the first curve's order runs forward on every one
        int m = family[0].Crossings.Length, count = family.Count;
        var fractions = new double[count][];
        var turned = new bool[count];
        var nearStart = new bool[count][];
        var nearEnd = new bool[count][];
        int[] order = [.. Enumerable.Range(0, m).OrderBy(j => family[0].Crossings[j])];
        for (int i = 0; i < count; i++)
        {
            var c = family[i];
            double span = c.Range.Maximum - c.Range.Minimum;
            var f = order.Select(j => Math.Clamp((c.Crossings[j] - c.Range.Minimum) / span, 0, 1)).ToArray();
            (nearStart[i], nearEnd[i]) = ([.. order.Select(j => c.AtStart[j])], [.. order.Select(j => c.AtEnd[j])]);
            if (f[^1] < f[0])
                (f, turned[i], nearStart[i], nearEnd[i]) = ([.. f.Select(x => 1 - x)], true, nearEnd[i], nearStart[i]);
            fractions[i] = f;
        }
        // A crossing at an end: where the first (or last) crossing is within the tolerance of that end of every curve, each
        // curve is taken from (or to) its crossing, what little runs on past it left off (measured afterwards with the
        // rest), so the surface ends on the curve across. On some curves and not others, there is no one place for the
        // surface to end: not fitted
        var low = new double[count];
        var high = Enumerable.Repeat(1.0, count).ToArray();
        for (int k = 0; k < m; k++)
        {
            bool anyStart = nearStart.Any(n => n[k]), anyEnd = nearEnd.Any(n => n[k]);
            bool allStart = nearStart.All(n => n[k]), allEnd = nearEnd.All(n => n[k]);
            if ((anyStart && !(allStart && k == 0)) || (anyEnd && !(allEnd && k == m - 1)))
                return (null, "curves of a family that end on a curve across them where others run on past it", null);
            for (int i = 0; i < count; i++)
                if (allStart)
                    low[i] = fractions[i][k];
                else if (allEnd)
                    high[i] = fractions[i][k];
        }
        for (int i = 0; i < count; i++)
        {
            if (!(high[i] - low[i] > 1e-9))
                return (null, "a curve with no length between its end crossings", null);
            for (int k = 0; k < m; k++)
                fractions[i][k] = nearStart[i][k] ? 0 : nearEnd[i][k] ? 1 : (fractions[i][k] - low[i]) / (high[i] - low[i]);
        }
        // Where the crossings go: their mean fractions, so every curve crosses the other family at the same parameters
        var targets = Enumerable.Range(0, m).Select(k => nearStart[0][k] ? 0 : nearEnd[0][k] ? 1 : fractions.Average(f => f[k])).ToArray();
        for (int i = 0; i < count; i++)
            for (int k = 0; k + 1 < m; k++)
                if (!(fractions[i][k + 1] - fractions[i][k] > 1e-9) || !(targets[k + 1] - targets[k] > 1e-9))
                    return (null, "crossings that aren't in one order along every curve of a family, or run together", null);

        // The blending functions: the spline through the crossing parameters (cubic from four crossings, else of degree
        // one less than their count), 1 at one and 0 at the others, clamped over the whole curve so it carries past the
        // outermost crossings
        var blend = Interpolant.Through(targets);
        if (blend is null)
            return (null, "crossing parameters no spline interpolates", null);
        // Each curve's map from the shared parameter to the fraction along it: through its ends and crossings
        var nodes = new List<double> { 0 };
        nodes.AddRange(targets.Where(t => t > 1e-12 && t < 1 - 1e-12));
        nodes.Add(1);
        var mapSpace = Interpolant.Through([.. nodes]);
        var maps = new Func<double, double>[count];
        for (int i = 0; i < count; i++)
        {
            var values = new List<double> { 0 };
            for (int k = 0; k < m; k++)
                if (targets[k] > 1e-12 && targets[k] < 1 - 1e-12)
                    values.Add(fractions[i][k]);
            values.Add(1);
            maps[i] = Map([.. nodes], [.. values], mapSpace);
        }
        Point3D Given(int i, double w)
        {
            var c = family[i];
            double f = low[i] + (high[i] - low[i]) * Math.Clamp(maps[i](w), 0, 1);
            return c.Shape.Evaluate(c.Range.Minimum + (c.Range.Maximum - c.Range.Minimum) * (turned[i] ? 1 - f : f));
        }
        // Each curve's own knots, as shared parameters (its map inverted by halving: the map rises): the fitted curve is
        // checked on every span of the curve given, so a feature of a few short spans isn't stepped over (decision 3546)
        var own = new double[count][];
        for (int i = 0; i < count; i++)
        {
            Cancellation.ThrowIfRequested(token);
            var c = family[i];
            var at = new List<double>();
            foreach (double knot in c.Knots)
            {
                double g = (knot - c.Range.Minimum) / (c.Range.Maximum - c.Range.Minimum);
                double f = ((turned[i] ? 1 - g : g) - low[i]) / (high[i] - low[i]);
                if (!(f > 0 && f < 1))
                    continue;
                double a = 0, b = 1;
                for (int step = 0; step < 60; step++)
                {
                    double mid = 0.5 * (a + b);
                    if (maps[i](mid) < f)
                        a = mid;
                    else
                        b = mid;
                }
                at.Add(0.5 * (a + b));
            }
            own[i] = [.. at];
        }

        // The knots: the blending functions' own, then a knot more in each span where a curve of the family is past the
        // limit, and only there, until every curve fits (decision 84104). Every span halved alike sometimes fits in fewer,
        // where a knot of the curves' own is a poor place to split: tried after, in as many spans as are fewer. Where the
        // first comes to nothing, every span halved alike as far as the most spans allow, once
        double[] coarse = [0, .. blend.InteriorKnots, 1];
        List<double> knots = [.. coarse];
        double[] natural = [.. own.SelectMany(at => at).Order()];
        Loose? loose = null;
        Family? refined = null;
        int pieces = 1;
        List<double> Even() => [.. Enumerable.Range(0, coarse.Length - 1).SelectMany(k => Enumerable.Range(0, pieces)
            .Select(g => coarse[k] + (coarse[k + 1] - coarse[k]) * g / pieces)), 1];
        for (bool isEven = false; ;)
        {
            loose = null;
            int spans = knots.Count - 1, poles = spans + Degree;
            double[] full = [.. Enumerable.Repeat(0.0, Degree), .. knots, .. Enumerable.Repeat(1.0, Degree)];

            // The blending functions on these knots: each is in their spline space, so interpolating it at the Greville
            // points gives it back
            var greville = new double[poles];
            var collocation = new double[poles, poles];
            var basis = new double[Degree + 1];
            for (int a = 0; a < poles; a++)
            {
                greville[a] = (full[a + 1] + full[a + 2] + full[a + 3]) / 3;
                int first = Basis(full, Degree, greville[a], basis);
                for (int c = 0; c <= Degree; c++)
                    collocation[a, first + c] = basis[c];
            }
            var lu = Lu.Factor(collocation, poles);
            if (lu is null)
                return (null, "knots no spline interpolates on", null);
            var cardinal = new double[m][];
            for (int k = 0; k < m; k++)
                cardinal[k] = lu.Solve([.. greville.Select(g => blend.Cardinal(k, g))]);

            // Least squares on points of each span, the same for every curve, so one factorization
            var ws = new List<double> { 0 };
            for (int k = 0; k < spans; k++)
                for (int g = 0; g < FitsPerSpan; g++)
                    ws.Add(knots[k] + (knots[k + 1] - knots[k]) * (g + 0.5) / FitsPerSpan);
            ws.Add(1);
            var normal = new double[poles, poles];
            var rows = new (int First, double[] B)[ws.Count];
            for (int s = 0; s < ws.Count; s++)
            {
                var b = new double[Degree + 1];
                int first = Basis(full, Degree, ws[s], b);
                rows[s] = (first, b);
                for (int r = 0; r <= Degree; r++)
                    for (int c = 0; c <= Degree; c++)
                        normal[first + r, first + c] += b[r] * b[c];
            }
            if (!Cholesky(normal, poles))
                return (null, "knots no spline can be fitted on", null);

            var fitted = new Point3D[count][];
            var deviation = new double[count];
            bool allWithin = true;
            var past = new SortedSet<int>();
            for (int i = 0; i < count && (allWithin || !isEven); i++)
            {
                Cancellation.ThrowIfRequested(token);
                double[] bx = new double[poles], by = new double[poles], bz = new double[poles];
                for (int s = 0; s < ws.Count; s++)
                {
                    var p = Given(i, ws[s]);
                    var (first, b) = rows[s];
                    for (int r = 0; r <= Degree; r++)
                    {
                        bx[first + r] += b[r] * p.X;
                        by[first + r] += b[r] * p.Y;
                        bz[first + r] += b[r] * p.Z;
                    }
                }
                double[] px = Solve(normal, bx, poles), py = Solve(normal, by, poles), pz = Solve(normal, bz, poles);
                // Through the crossings exactly: what the fit misses each by, carried by that crossing's blending function
                Point3D At(double w)
                {
                    int first = Basis(full, Degree, w, basis);
                    double ax = 0, ay = 0, az = 0;
                    for (int c = 0; c <= Degree; c++)
                        (ax, ay, az) = (ax + basis[c] * px[first + c], ay + basis[c] * py[first + c], az + basis[c] * pz[first + c]);
                    return new Point3D(ax, ay, az);
                }
                var misses = new Vector3D[m];
                for (int k = 0; k < m; k++)
                    misses[k] = family[i].Meets[order[k]] - At(targets[k]);
                for (int k = 0; k < m; k++)
                    for (int a = 0; a < poles; a++)
                    {
                        px[a] += cardinal[k][a] * misses[k].X;
                        py[a] += cardinal[k][a] * misses[k].Y;
                        pz[a] += cardinal[k][a] * misses[k].Z;
                    }
                fitted[i] = [.. Enumerable.Range(0, poles).Select(a => new Point3D(px[a], py[a], pz[a]))];

                // Measured against the curve given at other points (decision 3516): nine to each stretch between the fit's
                // knots and the given curve's own, the ends among them, and every local largest above rounding's level
                // (decision 3515, of the fit's poles) refined by Brent's method between its neighbors
                double Off(double w) => At(w).DistanceTo(Given(i, w));
                var breaks = new SortedSet<double>(knots);
                breaks.UnionWith(own[i]);
                var checks = new List<double>();
                double previous = double.NaN;
                foreach (double next in breaks)
                {
                    if (!double.IsNaN(previous))
                        for (int g = checks.Count == 0 ? 0 : 1; g <= ChecksPerSpan; g++)
                            checks.Add(previous + (next - previous) * g / ChecksPerSpan);
                    previous = next;
                }
                double floor = Figure.RoundingAllowance(0, fitted[i].Max(p => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)))));
                var (worst, worstAt) = DenseMeasure.LargestAt(Off, [.. checks], floor);
                deviation[i] = worst;
                if (!(worst <= within))
                {
                    allWithin = false;
                    loose ??= new Loose(isSection, i, worst, Given(i, worstAt), spans);
                    // The spans it is past the limit on: that of its largest, and any with a check past it
                    past.Add(Span(knots, worstAt));
                    foreach (double w in checks)
                        if (Span(knots, w) is var span && !past.Contains(span) && Off(w) > within)
                            past.Add(span);
                }
            }
            if (allWithin)
            {
                var made = new Family(order, targets, full, poles, cardinal, fitted, deviation);
                if (isEven)
                    return (made, null, null);
                (refined, isEven) = (made, true);
            }
            if (refined is not null)
            {
                pieces *= 2;
                if ((coarse.Length - 1) * pieces + Degree >= refined.PoleCount)
                    return (refined, null, null);
                knots = Even();
                continue;
            }
            if (isEven)
                return (null, null, loose);
            if (Refined(knots, past, coarse, natural) is { } finer)
            {
                knots = finer;
                continue;
            }
            isEven = true;
            while ((coarse.Length - 1) * pieces * 2 <= MostSpans)
                pieces *= 2;
            knots = Even();
        }
    }

    // The span of the knots w is on
    private static int Span(List<double> knots, double w)
    {
        int at = knots.BinarySearch(w);
        return Math.Clamp(at >= 0 ? at : ~at - 1, 0, knots.Count - 2);
    }

    // The knots with one more in each span named: at the curves' own knot nearest its middle, where one is in its middle
    // half (a fit bends freely where the curve does), else at its middle. Null where that takes more than the most spans,
    // or a span under a 128th of the coarse one it is in
    private static List<double>? Refined(List<double> knots, SortedSet<int> spans, double[] coarse, double[] natural)
    {
        if (knots.Count - 1 + spans.Count > MostSpans)
            return null;
        var finer = new List<double>(knots.Count + spans.Count);
        for (int k = 0; k < knots.Count; k++)
        {
            finer.Add(knots[k]);
            if (!spans.Contains(k))
                continue;
            double a = knots[k], h = knots[k + 1] - a, middle = a + 0.5 * h;
            int c = Span([.. coarse], middle);
            if (h < (coarse[c + 1] - coarse[c]) / 64)
                return null;
            double nearest = natural.Where(x => Math.Abs(x - middle) <= 0.25 * h).DefaultIfEmpty(middle).MinBy(x => Math.Abs(x - middle));
            finer.Add(nearest);
        }
        return finer;
    }

    // A curve's map from the shared parameter to its own fraction: the spline through the points where that rises all the
    // way (smooth, so the fit needs few spans), else the monotone cubic (Fritsch-Carlson), which never runs back
    private static Func<double, double> Map(double[] nodes, double[] values, Interpolant? space)
    {
        bool same = true;
        for (int k = 0; k < nodes.Length; k++)
            same &= Math.Abs(nodes[k] - values[k]) <= 1e-15;
        if (same)
            return w => w;
        if (space is { } smooth && smooth.Coefficients(values) is { } coefficients)
        {
            double Smooth(double w) => smooth.Value(coefficients, w);
            bool rises = true;
            int checks = 16 * nodes.Length;
            double least = 0.05 / checks, last = Smooth(0);
            for (int k = 1; k <= checks && rises; k++)
            {
                double next = Smooth((double)k / checks);
                rises = next - last >= least;
                last = next;
            }
            if (rises)
                return Smooth;
        }
        var monotone = new Monotone(nodes, values);
        return monotone.Value;
    }

    private static (double[] Knots, int[] Multiplicities) Distinct(double[] full)
    {
        var knots = new List<double>();
        var multiplicities = new List<int>();
        foreach (double k in full)
            if (knots.Count > 0 && knots[^1] == k)
                multiplicities[^1]++;
            else
            {
                knots.Add(k);
                multiplicities.Add(1);
            }
        return ([.. knots], [.. multiplicities]);
    }

    // The spline of the highest degree up to three through values at increasing parameters in [0, 1]: clamped at 0 and 1,
    // its interior knots the averages of that many parameters running (so each parameter has a function of its own)
    private sealed class Interpolant
    {
        private readonly double[] _full;
        private readonly int _degree, _count;
        private readonly Lu _lu;
        private readonly double[][] _cardinal;

        private Interpolant(double[] full, int degree, int count, Lu lu)
        {
            (_full, _degree, _count, _lu) = (full, degree, count, lu);
            _cardinal = new double[count][];
            for (int k = 0; k < count; k++)
            {
                var unit = new double[count];
                unit[k] = 1;
                _cardinal[k] = lu.Solve(unit);
            }
        }

        public IEnumerable<double> InteriorKnots => _full.Skip(_degree + 1).Take(_count - _degree - 1);

        public static Interpolant? Through(double[] parameters)
        {
            int n = parameters.Length, degree = Math.Min(Degree, n - 1);
            var full = new List<double>(Enumerable.Repeat(0.0, degree + 1));
            for (int k = 0; k < n - degree - 1; k++)
            {
                double sum = 0;
                for (int g = 1; g <= degree; g++)
                    sum += parameters[k + g];
                full.Add(sum / degree);
            }
            full.AddRange(Enumerable.Repeat(1.0, degree + 1));
            double[] knots = [.. full];
            var collocation = new double[n, n];
            var basis = new double[degree + 1];
            for (int k = 0; k < n; k++)
            {
                int first = Basis(knots, degree, parameters[k], basis);
                for (int c = 0; c <= degree; c++)
                    collocation[k, first + c] = basis[c];
            }
            return Lu.Factor(collocation, n) is { } lu ? new Interpolant(knots, degree, n, lu) : null;
        }

        // The spline's coefficients through the values
        public double[] Coefficients(double[] values) => _lu.Solve(values);

        public double Value(double[] coefficients, double w)
        {
            Span<double> basis = stackalloc double[Degree + 1];
            int first = Basis(_full, _degree, w, basis);
            double sum = 0;
            for (int c = 0; c <= _degree; c++)
                sum += basis[c] * coefficients[first + c];
            return sum;
        }

        // The function that is 1 at parameter k and 0 at the others
        public double Cardinal(int k, double w) => Value(_cardinal[k], w);
    }

    // The degree + 1 basis functions not zero at w on the clamped knot sequence (Cox-de Boor), and the index of the first
    private static int Basis(double[] full, int degree, double w, Span<double> n)
    {
        int low = degree, high = full.Length - degree - 2;
        while (low < high)
        {
            int mid = (low + high + 1) / 2;
            if (w >= full[mid])
                low = mid;
            else
                high = mid - 1;
        }
        int span = low;
        Span<double> left = stackalloc double[degree + 1], right = stackalloc double[degree + 1];
        n[0] = 1;
        for (int j = 1; j <= degree; j++)
        {
            left[j] = w - full[span + 1 - j];
            right[j] = full[span + j] - w;
            double saved = 0;
            for (int r = 0; r < j; r++)
            {
                double temp = n[r] / (right[r + 1] + left[j - r]);
                n[r] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            n[j] = saved;
        }
        return span - degree;
    }

    // A = P L U with partial pivoting
    private sealed class Lu
    {
        private readonly double[,] _a;
        private readonly int[] _pivot;
        private readonly int _n;

        private Lu(double[,] a, int[] pivot, int n) => (_a, _pivot, _n) = (a, pivot, n);

        public static Lu? Factor(double[,] a, int n)
        {
            var pivot = new int[n];
            for (int j = 0; j < n; j++)
            {
                int p = j;
                for (int i = j + 1; i < n; i++)
                    if (Math.Abs(a[i, j]) > Math.Abs(a[p, j]))
                        p = i;
                if (!(Math.Abs(a[p, j]) > 1e-300))
                    return null;
                pivot[j] = p;
                if (p != j)
                    for (int c = 0; c < n; c++)
                        (a[j, c], a[p, c]) = (a[p, c], a[j, c]);
                for (int i = j + 1; i < n; i++)
                {
                    double f = a[i, j] / a[j, j];
                    if (f == 0)
                        continue;
                    a[i, j] = f;
                    for (int c = j + 1; c < n; c++)
                        a[i, c] -= f * a[j, c];
                }
            }
            return new Lu(a, pivot, n);
        }

        public double[] Solve(double[] b)
        {
            double[] x = [.. b];
            for (int j = 0; j < _n; j++)
            {
                if (_pivot[j] != j)
                    (x[j], x[_pivot[j]]) = (x[_pivot[j]], x[j]);
                for (int i = j + 1; i < _n; i++)
                    x[i] -= _a[i, j] * x[j];
            }
            for (int i = _n - 1; i >= 0; i--)
            {
                double s = x[i];
                for (int c = i + 1; c < _n; c++)
                    s -= _a[i, c] * x[c];
                x[i] = s / _a[i, i];
            }
            return x;
        }
    }

    // In place: the lower triangle becomes L, with A = L Lᵀ; false where A isn't positive definite
    private static bool Cholesky(double[,] a, int n)
    {
        for (int j = 0; j < n; j++)
        {
            double d = a[j, j];
            for (int k = 0; k < j; k++)
                d -= a[j, k] * a[j, k];
            if (!(d > 0))
                return false;
            a[j, j] = Math.Sqrt(d);
            for (int i = j + 1; i < n; i++)
            {
                double s = a[i, j];
                for (int k = 0; k < j; k++)
                    s -= a[i, k] * a[j, k];
                a[i, j] = s / a[j, j];
            }
        }
        return true;
    }

    private static double[] Solve(double[,] l, double[] b, int n)
    {
        var y = new double[n];
        for (int i = 0; i < n; i++)
        {
            double s = b[i];
            for (int k = 0; k < i; k++)
                s -= l[i, k] * y[k];
            y[i] = s / l[i, i];
        }
        var x = new double[n];
        for (int i = n - 1; i >= 0; i--)
        {
            double s = y[i];
            for (int k = i + 1; k < n; k++)
                s -= l[k, i] * x[k];
            x[i] = s / l[i, i];
        }
        return x;
    }

    // A monotone cubic through increasing points (Fritsch-Carlson), so the map never runs back
    private sealed class Monotone
    {
        private readonly double[] _x, _y, _m;

        public Monotone(double[] x, double[] y)
        {
            (_x, _y) = (x, y);
            int n = x.Length;
            var d = new double[n - 1];
            for (int k = 0; k + 1 < n; k++)
                d[k] = (y[k + 1] - y[k]) / (x[k + 1] - x[k]);
            _m = new double[n];
            _m[0] = d[0];
            _m[n - 1] = d[n - 2];
            for (int k = 1; k + 1 < n; k++)
                _m[k] = d[k - 1] * d[k] <= 0 ? 0 : 0.5 * (d[k - 1] + d[k]);
            for (int k = 0; k + 1 < n; k++)
            {
                if (d[k] == 0)
                {
                    _m[k] = _m[k + 1] = 0;
                    continue;
                }
                double a = _m[k] / d[k], b = _m[k + 1] / d[k], h = a * a + b * b;
                if (h > 9)
                {
                    double t = 3 / Math.Sqrt(h);
                    _m[k] = t * a * d[k];
                    _m[k + 1] = t * b * d[k];
                }
            }
        }

        public double Value(double x)
        {
            int k = Math.Clamp(Array.BinarySearch(_x, x) is var i && i >= 0 ? i : ~i - 1, 0, _x.Length - 2);
            double h = _x[k + 1] - _x[k], t = (x - _x[k]) / h, t2 = t * t, t3 = t2 * t;
            return (2 * t3 - 3 * t2 + 1) * _y[k] + (t3 - 2 * t2 + t) * h * _m[k] + (-2 * t3 + 3 * t2) * _y[k + 1] + (t3 - t2) * h * _m[k + 1];
        }
    }
}
