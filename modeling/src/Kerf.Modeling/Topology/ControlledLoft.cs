using Kerf.Construction;
using System.Collections.Immutable;
using System.Globalization;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// The loft, <see cref="Operations.Loft(IEnumerable{Shape}, ModelLoftOptions?)"/> (decisions 2711 to 2717; called the controlled loft until decision 3309): a loft whose sections' points are joined as asked (connectors and seams),
/// paired between them by arc length or parameter, shaped between them by one rule (smooth, straight or without
/// overshoot, decision 3296), and whose ends leave free, square to their sections, along a direction, or tangent to
/// faces, each with a weight.
/// </summary>
/// <remarks>
/// <para>
/// Each face runs between two neighboring breakpoints round the sections (every vertex of every section, every connector
/// and seam, carried to the first section's fractions), so it holds one edge, or part of one, of every section. Across it,
/// each section's part is its own curve, exact: a line as a line, a circular or elliptical arc as one rational span (the
/// quasi-angular form, whose parameter is within 1e-5 of the angle up to half a turn), a B-spline as its own segment.
/// These are made compatible (one degree, one set of knots) by exact steps only, so the loft passes through each section
/// exactly. Along the loft, each pole row is interpolated through the sections in homogeneous form by the loft's rule, with
/// the derivative an end condition asks; the faces share their edges as built, with no sewing.
/// </para>
/// <para>
/// Before it returns, the loft proves from its surfaces' poles that their normal never vanishes (no fold or pinch) and that
/// parts of it that don't touch lie apart; where that fails and an end weight is the cause, it says the largest weights
/// that build. Every curve it made is checked against its section, and how far it strays past its sections between them is
/// proved or measured (decision 3301).
/// </para>
/// </remarks>
internal static partial class ControlledLoft
{
    // The edges' tolerance, which every section's curve and every curve on a surface is checked to: the loft's own while one
    // is built (ModelLoftOptions.Tolerance, or the loft rule's, decision 97806), else the rule's floor, 1e-7
    private static double EdgeTolerance => EdgeToleranceInForce.Value ?? LeastEdgeTolerance;
    private const double LeastEdgeTolerance = 1e-7;
    private static readonly AsyncLocal<double?> EdgeToleranceInForce = new();
    // How closely a tangent end must follow its faces' tangent planes, in radians
    private const double AngularTolerance = ContinuityRule.AngularTolerance;
    // The pairing departure past which the loft warns (modeling.loft-pairing-approximate), as a share of a face's width
    private const double PairingWarning = 1e-3;
    // The pairing's tolerance by arc length throughout, as a share of a face's width (decisions 3075 and 3050): a face
    // whose sections' exact curves pair further apart is reparametrized until they don't, and the loft warns only where
    // that can't be done
    private const double PairingTolerance = 1e-5;
    // How many times a tangent end's direction may be refined before the loft is refused
    private const int MostRefinements = 6;
    // A sampled measure past this share of its tolerance is measured again across its span at DensePoints more points
    // (decision 3263): between samples it may be up to a quarter larger
    private const double NearLimit = 0.5;
    private const int DensePoints = 16;
    // A Curvature end's G2 across a span (decision 3271): at least this many Chebyshev–Lobatto points, and searched about
    // every local maximum of them that could hide the tolerance between samples (decision 3272), by SearchSteps
    // golden-section steps
    private const int SpanPoints = 21;
    private const int SearchSteps = 12;

    /// <summary>
    /// A Curvature end's G2 measured across a span [lo, hi] of a column of u degree <paramref name="degree"/> (decision
    /// 3271): <paramref name="measure"/> at max(21, 2(degree + 1) + 1) Chebyshev–Lobatto points, which gather toward the
    /// span's ends as an interpolant's error does, the span's ends among them; then, about every sample larger than both
    /// its neighbors and past <see cref="SearchFloor"/>, a golden-section search for the largest between those
    /// neighbors. The measure keeps its own largest and where; this only chooses where it looks. It is a search, not a
    /// bound: a bump narrower than the points' spacing that raises no sample can still pass unseen, which is why a span is
    /// first broken at its faces' knot lines (<see cref="PiecesSearched"/>, decision 3272).
    /// </summary>
    private static void SpanSearched(double lo, double hi, int degree, Func<double, double> measure)
    {
        var n = Math.Max(SpanPoints, 2 * (degree + 1) + 1);
        var at = Lobatto(lo, hi, n);
        var values = new double[n];
        for (int j = 0; j < n; j++)
            values[j] = measure(at[j]);
        Searched(at, values, SearchFloor(n), measure);
    }

    /// <summary>n Chebyshev–Lobatto points across [lo, hi], its ends among them.</summary>
    private static double[] Lobatto(double lo, double hi, int n)
    {
        var at = new double[n];
        for (int j = 0; j < n; j++)
            at[j] = j == 0 ? lo : j == n - 1 ? hi : (lo + hi) / 2 - (hi - lo) / 2 * Math.Cos(Math.PI * j / (n - 1));
        return at;
    }

    /// <summary>
    /// About every sample of <paramref name="values"/> (at the rising points <paramref name="at"/>) larger than both its
    /// neighbors and past <paramref name="floor"/>, a golden-section search of <see cref="SearchSteps"/> steps for the
    /// largest of <paramref name="measure"/> between those neighbors (one side alone at the ends).
    /// </summary>
    private static void Searched(double[] at, double[] values, double floor, Func<double, double> measure)
    {
        var n = at.Length;
        for (int j = 0; j < n; j++)
        {
            var v = values[j];
            if (!(v >= floor) || !double.IsFinite(v) || j > 0 && !(v >= values[j - 1]) || j + 1 < n && !(v >= values[j + 1]))
                continue;
            // Golden-section search for the largest between the neighbors (one side alone at the span's ends)
            var (a, b) = (at[Math.Max(0, j - 1)], at[Math.Min(n - 1, j + 1)]);
            const double g = 0.6180339887498949;
            var (c, d) = (b - g * (b - a), a + g * (b - a));
            var (fc, fd) = (measure(c), measure(d));
            for (int k = 2; k < SearchSteps && double.IsFinite(fc) && double.IsFinite(fd); k++)
                if (fc >= fd)
                {
                    (b, d, fd) = (d, c, fc);
                    c = b - g * (b - a);
                    fc = measure(c);
                }
                else
                {
                    (a, c, fc) = (c, d, fd);
                    d = a + g * (b - a);
                    fd = measure(d);
                }
        }
    }

    /// <summary>
    /// The value below which a local maximum of <paramref name="n"/> Chebyshev–Lobatto samples isn't searched about
    /// (decision 3272): the tolerance over 2Λ, Λ = (2/π) ln(n − 1) + 1 the points' Lebesgue constant. Where the
    /// difference forms' across and twist entries are polynomials of degree under n in the parameter the points are spread
    /// over, neither exceeds Λ times its largest sample anywhere between, and the measure is at most their sum, at most
    /// twice its own largest sample: so a piece whose every sample is under this can't reach the tolerance. Across a piece
    /// of one face patch (<see cref="PiecesSearched"/>) the loft's side is near such a polynomial in the loft's parameter
    /// and the face's in the face's own, which is why a piece is sampled in both (decision 3273); it is not a proof, as
    /// their difference is only near such a polynomial in either.
    /// </summary>
    private static double SearchFloor(int n) => CurvatureTolerance / (2 * (2 / Math.PI * Math.Log(n - 1) + 1));

    // A piece whose face parameter's speed along the section varies by more than this factor (or turns) is split where it
    // does (decision 3273): with speeds within a factor ρ, the face's parameter strays from proportional to the loft's by
    // at most (√ρ − 1)/(√ρ + 1) of its travel across the piece, a sixth at 2
    private const double MostSpeedRatio = 2;
    // How many times a piece may be split for its speed or a turn; past it (or MostSpeedPieces) the piece is no longer
    // split for those, but is still split where the section changes face and keeps its points in the face's parameter
    // (review 9's S1, decision 3273)
    private const int MostPieceDepth = 6;
    // How many pieces a span may be searched in for its faces' speeds and turns, its knot lines' pieces among them
    private const int MostSpeedPieces = 256;
    // How many changes of face a span may hold past four for each face given before the end is refused: faces meet along
    // a section a few times, but one at the edge of the hold distance can be taken and passed over at alternate points
    private const int MostFaceChanges = 16;
    // How narrow, of the distance between the two points read either side of the one nearest a soft knot line, the golden
    // section looking for a graze brackets the parameter's farthest toward it (review 9's S2, decision 3273)
    private const double GrazeNarrowing = 1e-4;
    // How far, against the farther, the face's other parameter must run across a piece, each against its own range, to be
    // sampled and checked for speed and turns too (review 9's S3)
    private const double SecondRun = 0.1;

    /// <summary>
    /// A Curvature end's G2 across a span [lo, hi] of a column of u degree <paramref name="degree"/> (decisions 3272 and
    /// 3273): the span broken wherever the section, mapped onto the face it lies on (<paramref name="on"/>: that face and
    /// the point at u), crosses one of the face's knot lines in u or v, or grazes one across which the face is only C1 or
    /// C0 between two of its points; each piece searched with points for the loft's degree and the face's degrees
    /// together, Chebyshev–Lobatto in the loft's parameter and again in the face's own across the piece, in u and in v
    /// where both run (each side is a polynomial in its own parameter, not in the other's: a face whose parameter runs
    /// unevenly along the section packs a broad bump of its patch into a narrow stretch of the section, review 8 of L5;
    /// review 9's S3), the piece split further where either of the face's parameters turns or runs at speeds varying by
    /// more than <see cref="MostSpeedRatio"/>, or the section changes face, and the floor and search run over all the
    /// points together. Faces without knot structure (<see cref="Patches"/>:
    /// planes, quadrics, tori, and surfaces known only through another of none) cost nothing here: the span is searched
    /// whole, as before.
    /// </summary>
    private static void PiecesSearched(double lo, double hi, int degree, ImmutableArray<Face> faces, FaceCache cache, double holds, Func<double, (Face Face, Point3D At)> on, Func<double, double> measure)
    {
        if (!faces.Any(f => cache.PatchesOf(f) is not null))
        {
            SpanSearched(lo, hi, degree, measure);
            return;
        }
        // The face and its parameters at the span's own points (its ends among them)
        var n = Math.Max(SpanPoints, 2 * (degree + 1) + 1);
        var ts = Lobatto(lo, hi, n);
        var held = new Face[n];
        var uvs = new (double U, double V)?[n];
        var extra = 0;
        for (int j = 0; j < n; j++)
        {
            var (face, p) = on(ts[j]);
            held[j] = face;
            if (cache.PatchesOf(face) is { } patches)
            {
                extra = Math.Max(extra, patches.Degree);
                uvs[j] = FaceNormal(face, p, cache, holds).Uv;
            }
        }
        // The face's parameter in one direction at t, if t is still on that face
        double ParameterAt(double t, Face face, bool inU)
        {
            var (here, p) = on(t);
            if (!SameFace(here, face) || FaceNormal(face, p, cache, holds).Uv is not { } uv)
                return double.NaN;
            return inU ? uv.U : uv.V;
        }
        // Where the parameter crosses knot k between l and r (xl and xr there, either side of it): regula falsi, four steps
        // at most, to exact
        double Crossing(double l, double xl, double r, double xr, double k, Face face, bool inU, double exact)
        {
            double t = double.NaN;
            for (int step = 0; step < 4; step++)
            {
                if (!(Math.Abs(xr - xl) > 0))
                    break;
                t = Math.Clamp(l + (k - xl) / (xr - xl) * (r - l), Math.Min(l, r), Math.Max(l, r));
                var x = ParameterAt(t, face, inU);
                if (!double.IsFinite(x) || Math.Abs(x - k) <= exact)
                    break;
                if ((x - k > 0) == (xl - k > 0))
                    (l, xl) = (t, x);
                else
                    (r, xr) = (t, x);
            }
            return t;
        }
        double Exact(Face face, bool inU)
        {
            var (ub, vb) = cache.UvBounds(face);
            return 1e-9 * (inU ? ub.Length : vb.Length);
        }
        var breaks = new List<double> { lo, hi };
        for (int j = 0; j + 1 < n; j++)
        {
            if (uvs[j] is not { } a || uvs[j + 1] is not { } b || !SameFace(held[j], held[j + 1]))
                continue;
            var patches = cache.PatchesOf(held[j])!;
            foreach (var inU in new[] { true, false })
            {
                var knots = inU ? patches.U : patches.V;
                if (knots.Length < 3)
                    continue;
                var (xa, xb) = inU ? (a.U, b.U) : (a.V, b.V);
                var range = knots[^1] - knots[0];
                // Across a periodic or closed surface's seam the parameter jumps by its range: no knot is crossed between
                // (review 8's N1: a closed face not flagged periodic counted every knot crossed there)
                if ((inU ? patches.UWraps : patches.VWraps) && Math.Abs(xb - xa) > range / 2)
                    continue;
                // Within a billionth of the face's own parameter range (not the surface's knots', which can run far past a
                // trimmed face: review 10's S3) the parameter is on the knot
                var exact = Exact(held[j], inU);
                var rising = xb > xa;
                var crossed = knots.Where(k => k > Math.Min(xa, xb) + exact && k < Math.Max(xa, xb) - exact);
                var (l, xl) = (ts[j], xa);
                foreach (var k in rising ? crossed : crossed.Reverse())
                {
                    // Regula falsi on the parameter's crossing of the knot, from the last crossing found
                    var t = Crossing(l, xl, ts[j + 1], xb, k, held[j], inU, exact);
                    if (double.IsFinite(t))
                    {
                        breaks.Add(t);
                        (l, xl) = (t, k);
                    }
                }
            }
        }
        // A graze (review 8's S1): the section can cross a knot line and come back between two points, which adds no break
        // above. Across a knot where the face is C2 what it sees past the line grows as the cube of the distance, so only
        // those where it is C1 or C0 are looked for (review 9's S2). The parameter is read at each gap's quarter points
        // too; at each of these points where it runs farthest toward a soft knot line, nearer than both its neighbors, the
        // farthest it reaches between them is found by golden section, to GrazeNarrowing of their distance apart (or until
        // past the line), and where that is past the line, both crossings of every knot line it passes
        foreach (var inU in new[] { true, false })
        {
            if (!held.Any(f => cache.PatchesOf(f) is { } q && (inU ? q.USoft : q.VSoft).Length > 0))
                continue;
            var seq = new List<(double T, double X, int Gap)>(4 * n);
            for (int j = 0; j < n; j++)
            {
                if (uvs[j] is not { } a)
                    continue;
                seq.Add((ts[j], inU ? a.U : a.V, j));
                if (j + 1 >= n || uvs[j + 1] is null || !SameFace(held[j], held[j + 1]) || (cache.PatchesOf(held[j]) is not { } q || (inU ? q.USoft : q.VSoft).Length == 0))
                    continue;
                foreach (var f in new[] { 0.25, 0.5, 0.75 })
                {
                    var t = ts[j] + f * (ts[j + 1] - ts[j]);
                    var x = ParameterAt(t, held[j], inU);
                    if (double.IsFinite(x))
                        seq.Add((t, x, j));
                }
            }
            for (int i = 1; i + 1 < seq.Count; i++)
            {
                var (before, here, after) = (seq[i - 1], seq[i], seq[i + 1]);
                var face = held[here.Gap];
                if (!SameFace(held[before.Gap], face) || !SameFace(held[after.Gap], face) || cache.PatchesOf(face) is not { } patches)
                    continue;
                var knots = inU ? patches.U : patches.V;
                var soft1 = inU ? patches.USoft : patches.VSoft;
                if (soft1.Length == 0 || knots.Length < 3)
                    continue;
                var range = knots[^1] - knots[0];
                var exact = Exact(face, inU);
                // Across a seam the parameter jumps: no graze read there
                if ((inU ? patches.UWraps : patches.VWraps) && (Math.Abs(here.X - before.X) > range / 2 || Math.Abs(after.X - here.X) > range / 2))
                    continue;
                foreach (var toward in new[] { 1, -1 })
                {
                    var (rise, fall) = (toward * (here.X - before.X), toward * (here.X - after.X));
                    if (!(rise >= 0 && fall >= 0 && Math.Max(rise, fall) > exact))
                        continue;
                    // The nearest soft knot line beyond it
                    var beyond = soft1.Where(k => toward * (k - here.X) > exact).ToArray();
                    if (beyond.Length == 0)
                        continue;
                    var k1 = toward > 0 ? beyond.Min() : beyond.Max();
                    const double g = 0.6180339887498949;
                    var (ga, gb) = (before.T, after.T);
                    var (c, d) = (gb - g * (gb - ga), ga + g * (gb - ga));
                    var (fc, fd) = (toward * ParameterAt(c, face, inU), toward * ParameterAt(d, face, inU));
                    var narrowest = GrazeNarrowing * (after.T - before.T);
                    while (gb - ga > narrowest && double.IsFinite(fc) && double.IsFinite(fd) && !(Math.Max(fc, fd) - toward * k1 > exact))
                        if (fc >= fd)
                        {
                            (gb, d, fd) = (d, c, fc);
                            c = gb - g * (gb - ga);
                            fc = toward * ParameterAt(c, face, inU);
                        }
                        else
                        {
                            (ga, c, fc) = (c, d, fd);
                            d = ga + g * (gb - ga);
                            fd = toward * ParameterAt(d, face, inU);
                        }
                    var (tm, xm) = fc >= fd ? (c, toward * fc) : (d, toward * fd);
                    if (!double.IsFinite(xm) || !(toward * (xm - k1) > exact))
                        continue;
                    // Every knot line it passes, crossed on the way out and back
                    foreach (var k in knots.Where(k => toward * (k - here.X) > exact && toward * (xm - k) > exact))
                        foreach (var t in new[] { Crossing(before.T, before.X, tm, xm, k, face, inU, exact), Crossing(tm, xm, after.T, after.X, k, face, inU, exact) })
                            if (double.IsFinite(t))
                                breaks.Add(t);
                }
            }
        }
        breaks.Sort();
        // Pieces narrower than a millionth of the span are taken with their neighbors: their ends are sampled anyway
        var merge = 1e-6 * (hi - lo);
        var (pieces, changes) = (0, 0);
        var start = lo;
        foreach (var x in breaks)
        {
            var end = Math.Min(x, hi);
            if (end - start <= merge && end < hi)
                continue;
            if (end > start)
                PieceSearched(start, end, 0);
            start = end;
            if (end >= hi)
                break;
        }

        // A piece searched at points in the loft's parameter and in its face's, split where the face's parameter turns,
        // the face changes, or its speed varies by more than MostSpeedRatio (decision 3273)
        void PieceSearched(double from, double to, int depth)
        {
            pieces++;
            var m = Math.Max(SpanPoints, 2 * (degree + extra + 1) + 1);
            var floor = SearchFloor(m);
            var at = Lobatto(from, to, m);
            var on1 = new Face[m];
            var uv = new (double U, double V)?[m];
            for (int j = 0; j < m; j++)
            {
                var (face, p) = on(at[j]);
                on1[j] = face;
                uv[j] = cache.PatchesOf(face) is not null ? FaceNormal(face, p, cache, holds).Uv : null;
            }
            var splits = depth < MostPieceDepth && pieces < MostSpeedPieces;
            void Plain()
            {
                var values = new double[m];
                for (int j = 0; j < m; j++)
                    values[j] = measure(at[j]);
                Searched(at, values, floor, measure);
            }
            // A change of face inside: split there, found by bisection to a ten-millionth of the span
            var change = -1;
            for (int j = 0; j + 1 < m && change < 0; j++)
                if (!SameFace(on1[j], on1[j + 1]))
                    change = j;
            // Past the cap too (review 9's S1): each face's part keeps its own face-parameter points, and a piece can hold
            // no more changes of face than the span's faces make, so these splits end
            if (change >= 0)
            {
                if (uv.All(x => x is null))
                {
                    Plain();
                    return;
                }
                // Faces taking turns far more often than a span's faces can meet in it (one holding the section only at
                // the edge of the hold distance, taken at some points and not at others, review 12's round): refused, not
                // split down to a millionth of the span (it ran for hours)
                if (++changes > MostFaceChanges + 4 * faces.Length)
                {
                    var (_, q) = on(at[change]);
                    throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                        $"The faces an end carries on take turns along its section near ({q.X:G6}, {q.Y:G6}, {q.Z:G6}), more than {MostFaceChanges + 4 * faces.Length} times in one span: the section lies at the edge of the distance within which a face holds it (a millionth of its size), so which face the loft follows there can't be told. Move the section onto the faces, or clear of the one it grazes."),
                        [("x", q.X), ("y", q.Y), ("z", q.Z)], [.. faces.Select(f => (Shape)f)]);
                }
                var (l, r) = (at[change], at[change + 1]);
                while (r - l > 1e-7 * (hi - lo))
                {
                    var mid = (l + r) / 2;
                    if (SameFace(on(mid).Face, on1[change]))
                        l = mid;
                    else
                        r = mid;
                }
                foreach (var (a, b) in new[] { (from, l), (r, to) })
                    if (b - a > merge)
                        PieceSearched(a, b, depth + 1);
                    else
                    {
                        measure(a);
                        measure(b);
                    }
                return;
            }
            var patches = cache.PatchesOf(on1[0]);
            if (patches is null || uv.Any(x => x is null))
            {
                Plain();
                return;
            }
            // The face's parameter that runs farthest across the piece, against the face's own range, unwrapped across a
            // seam
            var (ub, vb) = cache.UvBounds(on1[0]);
            double[] Run(bool inU)
            {
                var xs = new double[m];
                var period = inU ? patches.UPeriod : patches.VPeriod;
                for (int j = 0; j < m; j++)
                {
                    var x = inU ? uv[j]!.Value.U : uv[j]!.Value.V;
                    xs[j] = j > 0 && period > 0 ? Unwrap(x, xs[j - 1], period) : x;
                }
                return xs;
            }
            static double Unwrap(double x, double near, double period) => x + period * Math.Round((near - x) / period);
            static double Variation(double[] xs) { var s = 0.0; for (int j = 0; j + 1 < xs.Length; j++) s += Math.Abs(xs[j + 1] - xs[j]); return s; }
            var (us, vs) = (Run(true), Run(false));
            var (tu, tv) = (Variation(us) / Math.Max(ub.Length, double.Epsilon), Variation(vs) / Math.Max(vb.Length, double.Epsilon));
            if (!(Math.Max(tu, tv) > 1e-9))
            {
                Plain();
                return;
            }
            // Both of the face's parameters where both travel (review 9's S3): the one that runs farther against its range,
            // and the other where it runs at least SecondRun as far; each is a polynomial on the patch, and either can run
            // unevenly along the section
            var runs = new List<(bool InU, double[] Xs)> { tu >= tv ? (true, us) : (false, vs) };
            if (Math.Min(tu, tv) >= SecondRun * Math.Max(tu, tv))
                runs.Add(tu >= tv ? (false, vs) : (true, us));
            // A turn: split at the run's extreme inside the piece, so each side runs one way
            if (splits)
                foreach (var (inU1, xs1) in runs)
                {
                    var still = 1e-12 * (inU1 ? ub.Length : vb.Length);
                    var sense = xs1[^1] >= xs1[0] ? 1 : -1;
                    var turns = false;
                    for (int j = 0; j + 1 < m; j++)
                        turns |= (xs1[j + 1] - xs1[j]) * sense < -still;
                    if (!turns)
                        continue;
                    var (most, least) = (0, 0);
                    for (int j = 1; j < m; j++)
                    {
                        if (xs1[j] > xs1[most])
                            most = j;
                        if (xs1[j] < xs1[least])
                            least = j;
                    }
                    var turn = most > 0 && most < m - 1 ? most : least;
                    if (turn > 0 && turn < m - 1)
                    {
                        PieceSearched(from, at[turn], depth + 1);
                        PieceSearched(at[turn], to, depth + 1);
                        return;
                    }
                }
            // The points measured: the loft's set and, for each parameter's, the nearest found to it
            var chosen = new List<double>(3 * m);
            chosen.AddRange(at);
            var cuts = new List<double>();
            foreach (var (inU1, xs1) in runs)
            {
                var still = 1e-12 * (inU1 ? ub.Length : vb.Length);
                // Points at Chebyshev–Lobatto points of the face's parameter across the piece, carried back to the loft's
                // by Illinois-modified regula falsi between the points known either side, to a tenth of their spacing
                var known = new List<(double T, double X)>(3 * m);
                for (int j = 0; j < m; j++)
                    known.Add((at[j], xs1[j]));
                // Past the cap a piece may still turn: its points then run over all the parameter it reaches
                var targets = splits || Variation(xs1) <= Math.Abs(xs1[^1] - xs1[0]) + still ? Lobatto(xs1[0], xs1[^1], m) : Lobatto(xs1.Min(), xs1.Max(), m);
                var period1 = inU1 ? patches.UPeriod : patches.VPeriod;
                for (int j = 1; j + 1 < m; j++)
                {
                    var target = targets[j];
                    var spacing = Math.Min(Math.Abs(targets[j] - targets[j - 1]), Math.Abs(targets[j + 1] - targets[j]));
                    var i = 0;
                    while (i + 1 < known.Count && !((known[i].X - target) * (known[i + 1].X - target) <= 0))
                        i++;
                    if (i + 1 >= known.Count)
                        continue;
                    var ((l, fl), (r, fr)) = (known[i], known[i + 1]);
                    (fl, fr) = (fl - target, fr - target);
                    var kept = 0;
                    var (best, off) = (double.NaN, double.PositiveInfinity);
                    for (int step = 0; step < 8 && Math.Abs(fr - fl) > 0; step++)
                    {
                        var t = Math.Clamp((l * fr - r * fl) / (fr - fl), l, r);
                        if (!(t > l && t < r))
                            break;
                        var raw = ParameterAt(t, on1[0], inU1);
                        if (!double.IsFinite(raw))
                            break;
                        var x = period1 > 0 ? Unwrap(raw, target, period1) : raw;
                        var k = known.FindIndex(i, e => e.T > t);
                        known.Insert(k < 0 ? known.Count : k, (t, x));
                        var f = x - target;
                        if (Math.Abs(f) < off)
                            (best, off) = (t, Math.Abs(f));
                        if (Math.Abs(f) <= spacing / 10)
                            break;
                        // Illinois: an end kept twice running has its value halved
                        if (f > 0 == fl > 0)
                        {
                            (l, fl) = (t, f);
                            if (kept == 1)
                                fr /= 2;
                            kept = 1;
                        }
                        else
                        {
                            (r, fr) = (t, f);
                            if (kept == -1)
                                fl /= 2;
                            kept = -1;
                        }
                    }
                    if (double.IsFinite(best))
                        chosen.Add(best);
                }
                // Speeds between all the points: split where they vary by more than MostSpeedRatio, or turn
                if (!splits)
                    continue;
                var (slow, fast, sense) = (double.PositiveInfinity, 0.0, 0);
                var last = from;
                for (int k = 0; k + 1 < known.Count; k++)
                {
                    var dt = known[k + 1].T - known[k].T;
                    if (!(dt > 1e-9 * (to - from)))
                        continue;
                    var dx = known[k + 1].X - known[k].X;
                    var speed = Math.Abs(dx) <= still ? 0 : Math.Abs(dx) / dt;
                    var sign = Math.Abs(dx) <= still ? 0 : Math.Sign(dx);
                    var (lower, upper) = (Math.Min(slow, speed), Math.Max(fast, speed));
                    if (sense != 0 && sign != 0 && sign != sense || upper > MostSpeedRatio * lower)
                    {
                        if (known[k].T - last > merge)
                            cuts.Add(last = known[k].T);
                        (slow, fast, sense) = (speed, speed, sign);
                    }
                    else
                        (slow, fast, sense) = (lower, upper, sense != 0 ? sense : sign);
                }
            }
            if (cuts.Count > 0)
            {
                // Both parameters' cuts together, those nearer than the merge width to one before or to the piece's end
                // dropped
                cuts.Sort();
                var kept = new List<double>();
                foreach (var c in cuts)
                    if (c - (kept.Count > 0 ? kept[^1] : from) > merge && to - c > merge)
                        kept.Add(c);
                if (kept.Count > 0)
                {
                    var a = from;
                    foreach (var c in kept.Append(to))
                    {
                        PieceSearched(a, c, depth + 1);
                        a = c;
                    }
                    return;
                }
            }
            // The floor and the search over both sets together
            chosen.Sort();
            var points = new List<double>(chosen.Count);
            foreach (var t in chosen)
                if (points.Count == 0 || t - points[^1] > 1e-14 * (to - from))
                    points.Add(t);
            var all = points.ToArray();
            var measured = new double[all.Length];
            for (int j = 0; j < all.Length; j++)
                measured[j] = measure(all[j]);
            Searched(all, measured, floor, measure);
        }
    }

    /// <summary>
    /// A face's knot structure for <see cref="PiecesSearched"/> (decisions 3272 and 3273): its surface's distinct knots in
    /// u and in v, whether each direction closes on itself (periodic, or closed, its ends meeting) and its period there
    /// (else 0), the interior knots across which the face is only C1 or C0 (a graze of which is looked for), and the degree
    /// its patches add (u's and v's together); a trimmed surface's and an offset's from the surface under them (an offset
    /// a degree less smooth), a swept one's from its curve. Null where there is none: elementary surfaces, and any other
    /// known only through projection.
    /// </summary>
    private sealed record Patches(double[] U, double[] V, bool UWraps, bool VWraps, double UPeriod, double VPeriod, double[] USoft, double[] VSoft, int Degree)
    {
        public static Patches? Of(Surface? surface) => Of(surface, 0);

        // lost: the orders of smoothness the face's normal loses against the surface it is read from (an offset's one)
        private static Patches? Of(Surface? surface, int lost) => surface switch
        {
            TrimmedSurface t => Of(t.BasisSurface, lost),
            // An offset's normal is its basis's, which takes the basis's derivatives: one degree more each way
            OffsetSurface o => Of(o.BasisSurface, lost + 1) is { } b ? b with { Degree = b.Degree + 2 } : null,
            BSplineSurface b => new([.. b.UKnots.Distinct().Order()], [.. b.VKnots.Distinct().Order()], Wraps(b, true), Wraps(b, false),
                Period(b, true), Period(b, false), Soft(b.UKnots, b.UMultiplicities, b.UDegree, lost), Soft(b.VKnots, b.VMultiplicities, b.VDegree, lost),
                b.UDegree + b.VDegree),
            BezierSurface z => new([], [], Wraps(z, true), Wraps(z, false), Period(z, true), Period(z, false), [], [], z.UDegree + z.VDegree),
            // A linear extrusion: u its curve's, v straight; a revolution: u the angle (two for the circle), v its curve's
            ExtrusionSurface e => Knots(e.BasisCurve, lost) is { } c ? new(c.Knots, [], c.Wraps, false, c.Period, 0, c.Soft, [], c.Degree + 1) : null,
            RevolutionSurface r => Knots(r.BasisCurve, lost) is { } c ? new([], c.Knots, true, c.Wraps, 2 * Math.PI, c.Period, [], c.Soft, c.Degree + 2) : null,
            _ => null,
        };

        private static bool Wraps(Surface s, bool inU) => inU ? s.IsUPeriodic || s.IsUClosed : s.IsVPeriodic || s.IsVClosed;

        private static double Period(Surface s, bool inU)
        {
            if (!Wraps(s, inU))
                return 0;
            var (u, v) = s.Bounds;
            var length = inU ? u.Length : v.Length;
            return double.IsFinite(length) && length > 0 ? length : 0;
        }

        // The interior knots of multiplicity at least degree − 1 − lost: C1 or less there
        private static double[] Soft(IReadOnlyList<double> knots, IReadOnlyList<int> counts, int degree, int lost) =>
            [.. Enumerable.Range(1, Math.Max(0, knots.Count - 2)).Where(i => counts[i] >= degree - 1 - lost).Select(i => knots[i])];

        private static (double[] Knots, bool Wraps, double Period, double[] Soft, int Degree)? Knots(Curve3D curve, int lost) => curve switch
        {
            TrimmedCurve3D t => Knots(t.BasisCurve, lost),
            BSplineCurve3D b => ([.. b.Knots.Distinct().Order()], b.IsPeriodic || b.IsClosed, b.IsPeriodic || b.IsClosed ? b.LastParameter - b.FirstParameter : 0,
                Soft(b.Knots, b.Multiplicities, b.Degree, lost), b.Degree),
            BezierCurve3D z => ([], z.IsClosed, z.IsClosed ? z.LastParameter - z.FirstParameter : 0, [], z.Degree),
            _ => null,
        };
    }

    /// <summary>A column's surface as the loft without rails made it: its poles and bases.</summary>
    private sealed record PlainLoft(H4[,] Grid, LoftBasis U, LoftBasis V);

    private sealed class Column
    {
        public required double B0 { get; init; }
        public required double B1 { get; init; }
        public required int[] Piece { get; init; }
        public required double[] TA { get; init; }
        public required double[] TB { get; init; }
        // Each section where the column closes to a point (decision 3286)
        public bool[] Collapsed { get; init; } = [];
        public HCurve[] Curves { get; set; } = [];
        // Each section's derivative poles along the loft (homogeneous), where it has a condition
        public H4[]?[] Derivatives { get; set; } = [];
        // Each section's second derivative poles along the loft (homogeneous), where a Curvature end asks one (decision
        // 3256); empty for a loft without one
        public H4[]?[] SecondDerivatives { get; set; } = [];
        // For each section reparametrized to pair evenly, its own parameter at u (a start that Newton's method settles);
        // null where its curve is as made, whose parameter runs with u
        public Func<double, double>?[] Guess { get; set; } = [];
        public LoftBasis Basis => UBasis ?? Curves[0].Basis;
        public H4[,] Grid { get; set; } = new H4[0, 0];
        // Its surface's basis across, where a rail's blend raised it (decision 3282); else its sections' curves'
        public LoftBasis? UBasis { get; set; }
        // Its surface's basis along the loft: the loft's, or, beside a rail, its own (decision 3282)
        public LoftBasis VBasis { get; set; } = null!;
        // Where its faces are cut along the loft besides the loft's own rows (decisions 3283 and 3286)
        public IReadOnlyList<double> Cuts { get; set; } = [];
        // Beside rails: the loft without rails there, and the rails that shape it, for the report's measures
        public PlainLoft? Plain { get; set; }
        public IReadOnlyList<int> Rails { get; set; } = [];
        // Beside rails: how far, at span s and (u, v), the rails' maps carry the sections past them (decision 3283), which
        // the overshoot measure allows; infinite where one similar map carries the column
        public Func<int, double, double, double>? RailAllowance { get; set; }
    }

    /// <summary>
    /// One loop of the loft (decision 3250): the outer wires' (the first), or one hole's through every section; its
    /// sections' pairing, its columns between breakpoints, each column's start at each section (made once, so the faces
    /// either side share them to the bit), and its columns too narrow for the fold check to tell apart.
    /// </summary>
    private sealed class Loop
    {
        public required List<Section> Sections { get; init; }
        public required Correspondence C { get; init; }
        public Column[] Columns { get; set; } = [];
        public Point3D[,] Points { get; set; } = new Point3D[0, 0];
        public bool[] Sliver { get; set; } = [];
        // Each section's breakpoints where the pairing put them, before one was moved to a vertex or a knot a hair away
        // (BreakCoordinates): beside Points, where they are
        public Point3D[][] Paired { get; set; } = [];

        /// <summary>
        /// Where the loft runs through section s for a seam or connector the pairing put at a point: the breakpoint made
        /// of it, which may have been moved up to a millionth of the way round to a knot (<see cref="OntoKnot"/>) or a
        /// hundred thousandth to a vertex. The report states this one, an end of the solid's edge (decision 99701).
        /// </summary>
        public Point3D Placed(int s, Point3D at)
        {
            if (s >= Paired.Length || Paired[s].Length == 0)
                return at;
            int nearest = 0;
            for (int j = 1; j < Paired[s].Length; j++)
                if (Paired[s][j].DistanceTo(at) < Paired[s][nearest].DistanceTo(at))
                    nearest = j;
            // (breakpoints within a millionth are merged into one, so a point may be that far from its own)
            var length = Sections[s].Length(LoftPairing.ArcLength);
            var placed = Points[s, nearest];
            return Paired[s][nearest].DistanceTo(at) <= 2e-6 * length && placed.DistanceTo(at) > 1e-12 * length ? placed : at;
        }

        /// <summary>The loop's seams and connectors, each where the loft runs through it.</summary>
        public LoftReport.Connector Placed(LoftReport.Connector x) =>
            x with { From = Placed(x.Section, x.From), To = Placed((x.Section + 1) % Sections.Count, x.To) };
    }

    /// <summary>
    /// A loop's columns between its breakpoints, and its sections' curves across each, exact, compatible (of degree
    /// <paramref name="least"/> at least) and pinned to the breakpoints' points, each checked against its section.
    /// </summary>
    private static void MakeColumns(Loop loop, LoftPairing pairing, bool closed, bool even, ref bool evened, int least)
    {
        var (sections, c) = (loop.Sections, loop.C);
        var k = sections.Count;
        var breaks = Breakpoints(sections, c, pairing);
        var columnCount = breaks.Count;
        var columns = new Column[columnCount];
        // An open loop's last column ends at its sections' ends, a breakpoint of its own (decision 3251)
        var open = sections[0].Open;
        int Next(int j) => open ? j + 1 : (j + 1) % columnCount;
        var paired = new Point3D[k][];
        var coordinates = Enumerable.Range(0, k).Select(s => BreakCoordinates(sections[s], c, s, breaks, pairing, out paired[s])).ToArray();
        loop.Paired = paired;
        if (open)
            for (int s = 0; s < k; s++)
                coordinates[s] = [.. coordinates[s], sections[s].Length(pairing)];
        for (int j = 0; j < columnCount; j++)
        {
            var (b0, b1) = (breaks[j], j + 1 < columnCount ? breaks[j + 1] : 1.0);
            var (piece, ta, tb) = (new int[k], new double[k], new double[k]);
            var collapsed = new bool[k];
            for (int s = 0; s < k; s++)
            {
                // A column closed to a point on a section (decision 3286): its piece there is where the point is
                var total = sections[s].Length(pairing);
                var gap = ((coordinates[s][Next(j)] - coordinates[s][j]) % total + total) % total;
                if (c.Collapses.Contains(s) && !open && (gap < 1e-12 * total || total - gap < 1e-12 * total))
                {
                    var (at, t) = sections[s].Locate(coordinates[s][j], pairing);
                    (piece[s], ta[s], tb[s], collapsed[s]) = (at, t, t, true);
                    continue;
                }
                (piece[s], ta[s], tb[s]) = ColumnPiece(sections[s], coordinates[s][j], coordinates[s][Next(j)], pairing);
            }
            columns[j] = new Column { B0 = b0, B1 = b1, Piece = piece, TA = ta, TB = tb, Collapsed = collapsed };
        }

        // The breakpoints' points, made once so the faces either side share them to the bit: each column's start (and an
        // open loop's end)
        var points = new Point3D[k, open ? columnCount + 1 : columnCount];
        for (int s = 0; s < k; s++)
        {
            for (int j = 0; j < columnCount; j++)
                points[s, j] = sections[s].Pieces[columns[j].Piece[s]].At(columns[j].TA[s]);
            if (open)
                points[s, columnCount] = sections[s].Pieces[columns[^1].Piece[s]].At(columns[^1].TB[s]);
        }

        foreach (var column in columns)
        {
            var curves = new HCurve[k];
            var approximated = new bool[k];
            for (int s = 0; s < k; s++)
                curves[s] = column.Collapsed[s]
                    ? new HCurve(1, [0, 0, 1, 1], [H4.Of(sections[s].Pieces[column.Piece[s]].At(column.TA[s]), 1), H4.Of(sections[s].Pieces[column.Piece[s]].At(column.TA[s]), 1)])
                    : Exact(sections[s], column.Piece[s], column.TA[s], column.TB[s], out approximated[s]);
            column.Curves = curves;
            column.Guess = new Func<double, double>?[k];
            // Where the curves as made pair further apart than the tolerance, some are reparametrized (decision 3075)
            if (even && !column.Collapsed.Any(x => x))
                evened |= Evened(sections, column, pairing, closed, approximated, least);
            Compatible(curves, least);
            // A point's curve takes its neighbor's weights, so the loft's rulings to it are its iso-lines (as a tip's)
            for (int s = 0; s < k; s++)
                if (column.Collapsed[s])
                {
                    var neighbor = curves[s == 0 ? 1 : s - 1];
                    var point = curves[s].Poles[0].Point;
                    curves[s] = new HCurve(neighbor.Degree, [.. neighbor.Knots], [.. neighbor.Poles.Select(h => H4.Of(point, h.W))]);
                }
            column.Curves = curves;
        }
        for (int j = 0; j < columnCount; j++)
            for (int s = 0; s < k; s++)
            {
                // Pinned to the shared breakpoints, so the faces either side meet to the bit
                var curve = columns[j].Curves[s];
                curve.Poles[0] = H4.Of(points[s, j], 1);
                curve.Poles[^1] = H4.Of(points[s, Next(j)], 1);
                var fit = Checked(sections[s], columns[j], s);
                if (!(fit <= EdgeTolerance))
                    throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                        $"Section {s + 1}'s curve couldn't be made within {EdgeTolerance:G1} mm: it strays {fit:G3} mm."),
                        [("largest", fit), ("tolerance", EdgeTolerance)], sections[s].Given);
            }
        (loop.Columns, loop.Points) = (columns, points);
    }

    /// <summary>How far a hole's wire strays from its outer wire's plane, at seventeen points of each edge.</summary>
    private static double OffPlane(Section hole, Section outer)
    {
        var off = 0.0;
        foreach (var piece in hole.Pieces)
            for (int i = 0; i <= 16; i++)
                off = Math.Max(off, Math.Abs((piece.At(piece.T0 + (piece.T1 - piece.T0) * i / 16) - outer.Centroid).Dot(outer.Normal)));
        return off;
    }

    internal static LoftedPart Build(IReadOnlyList<Shape> given, ModelLoftOptions options, IReadOnlyList<IShape>? objects = null)
    {
        var (made, report) = Toleranced(given, options, () => Netted(() => Run(given, options, false, objects)));
        // Its report's figures are the loft's assurance (decision 98601)
        Assured.Loft(report, options, objects);
        return new LoftedPart((Part)made, report);
    }

    // The loft built with its inner fits held to its tolerance (decision 97806): the one given, or the loft rule's for the
    // sections' size, in force on this flow while it is built, and stated in its report
    private static (ModelShape Made, LoftReport Report) Toleranced(IReadOnlyList<Shape> given, ModelLoftOptions options, Func<(ModelShape, LoftReport)> build)
    {
        var (size, extent) = ToleranceSizes.Of(given);
        var applied = ToleranceSizes.Applied(options.Tolerance, ModelingTolerances.Current.Loft, "loft", size, size, extent, state: false);
        var outer = EdgeToleranceInForce.Value;
        EdgeToleranceInForce.Value = applied.Value;
        try
        {
            var (made, report) = build();
            return (made, report with { AppliedTolerance = applied });
        }
        finally
        {
            EdgeToleranceInForce.Value = outer;
        }
    }

    /// <summary>
    /// The loft's safety net (decision 3306): an exception the loft didn't mean to let out, met on legitimate input, is a
    /// failure of the loft, <c>kerf.engine-fault</c> (as a fault in the port is where the kernel's operations, the Booleans
    /// among them, meet one), never a crash of the application calling a method that returns a result. Caught: one of the
    /// kernel's own failures, a geometry it couldn't make or an index it refused (as the kernel's <c>Refusal.IsFailure</c>: "vector has zero
    /// norm" from a tangent taken where a curve stops, decision 3304; Geom_BSplineCurve::Pole, decision 3305), and an
    /// exception of a bug's kind (as the kernel's <c>Refusal.IsBugKind</c>: a null reference, a bad cast, an index out of range, a division
    /// by zero), but .NET's own ArgumentOutOfRangeException, which the layer throws as misuse itself (IsFault). Not caught: the layer's own
    /// argument exceptions (a section of no kind a loft takes, a point not near its section; the caller's broken
    /// precondition, decision 3034), the loft's own failures (ModelingExceptions, its work budget's among them: the net
    /// changes nothing about how much work a loft may do), cancellation, and anything else.
    /// </summary>
    internal static T Netted<T>(Func<T> build)
    {
        try
        {
            return build();
        }
        catch (Exception e) when (IsFault(e))
        {
            throw Failures.Failed([Diagnostic.Error(DiagnosticCode.EngineFault,
                $"The loft met a fault in Kerf, a bug, and built nothing: {e.GetType().Name}: {e.Message}")], e);
        }
    }

    // The kernel's own failure (Diagnostic.Whose: one of its failures, or one it marked as its bug), or a refusal of the
    // kernel's holding one (as the kernel's Refusal.IsFailure, internal to it), or any argument exception of the kernel's
    // own types (Failures.IsKernelRefusal: the loft gives the kernel its arguments itself, so one refused is the loft's
    // bug); or an exception of a bug's kind (as the kernel's Refusal.IsBugKind) but .NET's ArgumentOutOfRangeException,
    // which the layer throws as misuse itself (a LoftInterpolation not one of its values) and can't be told from a list's
    // index out of range there. Never a failure the layer said, nor cancellation
    static bool IsFault(Exception e)
    {
        if (e is ModelingException or OperationCanceledException)
            return false;
        if (Diagnostic.Whose(e) == Whose.Bug)
            return true;
        if (e is ArgumentException or InvalidOperationException or NotSupportedException && e.InnerException is { } inner
            && inner is not ModelingException && Diagnostic.Whose(inner) == Whose.Bug)
            return true;
        return Failures.IsKernelRefusal(e) || e is NullReferenceException or InvalidCastException or IndexOutOfRangeException or DivideByZeroException;
    }

    /// <summary>The surface loft (decision 3251): open or closed wires, and points at its ends, lofted into one shell, uncapped.</summary>
    internal static LoftedSurface BuildSurface(IReadOnlyList<Shape> given, ModelLoftOptions options, IReadOnlyList<IShape>? objects = null)
    {
        var (made, report) = Toleranced(given, options, () => Netted(() => Run(given, options, true, objects)));
        return new LoftedSurface((Sketch)made, report);
    }

    private static (ModelShape Made, LoftReport Report) Run(IReadOnlyList<Shape> given, ModelLoftOptions options, bool surface, IReadOnlyList<IShape>? objects, ProofBudget? budget = null)
    {
        // Where a pair was matched by its smooth joins (decision 3376) and the loft so built is refused as folding or
        // unproved, it is built again with the pairs paired as before 0.12 (by arc length from the seams the shapes
        // choose), so the match never refuses a loft the base builds (review 4 of SW1, S7: two sections whose sides were
        // drawn cut 0.05 from a corner made bands too thin for the crossing proof to tell apart). The fall back is warned
        // (review 5 of SW1, S9; as decision 3051's): the loft is not the one Matched defines for these sections, but one
        // paired by arc length from the seams, and why
        // (only the loft asked for, not its weight hint's trials, which pass their budget and whose refusals are their answer)
        if (budget is not null || SmoothJoinsOff.Value)
            return RunPaired(given, options, surface, objects, budget ?? new ProofBudget(options.WorkLimitScale));
        budget = new ProofBudget(options.WorkLimitScale);
        var matched = SmoothJoinsMatched.Value;
        SmoothJoinsMatched.Value = false;
        try
        {
            using var trial = WarningLog.Trying();
            try
            {
                var built = RunPaired(given, options, surface, objects, budget);
                trial.Stands();
                return built;
            }
            catch (Exception e) when (!FallsBack(e))
            {
                // A refusal not built again is the step's, with the warnings raised on the way to it, as without the match
                // (as Build's): dropping them lost the warning that says which way a loft leaves its tube, beside the fold
                // it is refused for (LoftEndsAdversarialTests, full run of trial 05ac68a42)
                trial.Stands();
                throw;
            }
        }
        catch (ModelingException e) when (FallsBack(e))
        {
            System.Diagnostics.Trace.TraceInformation($"Loft: matched by smooth joins it was refused ({e.Error.Code}: {e.Error.Message}); built again paired as before (decision 3376).");
            SmoothJoinsOff.Value = true;
            try
            {
                var built = RunPaired(given, options, surface, objects, budget);
                WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftPairingApproximate, string.Create(CultureInfo.InvariantCulture,
                    $"The loft with its sections' smooth joins joined feature to feature was refused ({e.Error.Code}: {e.Error.Message}), so its sections are paired by arc length from their seams instead, not joined feature to feature. Connectors place points exactly where they matter."))
                    .WithValue("fell-back", 1));
                return built;
            }
            finally
            {
                SmoothJoinsOff.Value = false;
            }
        }
        finally
        {
            SmoothJoinsMatched.Value = matched;
        }
    }

    // Whether a refusal of the loft is built again paired as before: a pair was matched by its smooth joins, and the loft
    // was refused as folding or unproved (decision 3376)
    // (never one for the loft's work budget, decision 97503: it is spent, and the refusal says so as it is)
    private static bool FallsBack(Exception e) =>
        e is ModelingException m && SmoothJoinsMatched.Value && !BudgetSpent(e)
        && (m.Error.Code == ModelingDiagnostics.LoftNotProved || m.Error.Code == ConstructionDiagnostics.LoftFolds);

    // A refusal for the loft's work budget, its proofs' budget spent (decision 97503)
    private static bool BudgetSpent(Exception e) =>
        e is ModelingException m && m.Error.Code == ModelingDiagnostics.LoftNotProved && m.Error.TryGetValue("work-limit", out _);

    // Whether pairs are matched by their smooth joins in this build (off for the build again after a refusal), and whether
    // any was (decision 3376)
    internal static readonly AsyncLocal<bool> SmoothJoinsOff = new();
    private static readonly AsyncLocal<bool> SmoothJoinsMatched = new();

    private static (ModelShape Made, LoftReport Report) RunPaired(IReadOnlyList<Shape> given, ModelLoftOptions options, bool surface, IReadOnlyList<IShape>? objects, ProofBudget budget)
    {
        Conflicts(options);
        CenterlineConflicts(options);
        var evened = false;
        // One budget for every proof the loft's builds run, its weight hint's trials' too (decision 97503)
        // By arc length or parameter, each face's sections' curves as made, paired by their parameters (decision 3050)
        if (options.Pairing != LoftPairing.ArcLengthThroughout)
            return Build(given, options, surface, false, ref evened, objects, budget);
        // By arc length throughout, paired evenly where the sections' curves don't run evenly together (decision 3075).
        // Where that loft is refused for any reason, most often that it can't be shown free of folds and crossings (a
        // reparametrized section's weights, against its neighbors', can bend the surface between them more sharply), the
        // loft as its curves were made is built instead, warned of as uneven and why, so a loft that builds by arc length
        // builds by arc length throughout (decisions 3078 and 3051). The first try's warnings stand only if it succeeds
        (ModelShape, LoftReport)? built = null;
        ModelingException? refused = null;
        // The first try is a trial: its warnings are the step's, handed on as any step's, only where it is kept
        using (var first = WarningLog.Trying())
        {
            try
            {
                built = Build(given, options, surface, true, ref evened, objects, budget);
                first.Stands();
            }
            catch (ModelingException e) when (evened && !BudgetSpent(e))
            {
                refused = e;
            }
        }
        if (built is { } kept)
            return kept;
        var unused = false;
        return Build(given, options, surface, false, ref unused, objects, budget, refused!.Error.Code);
    }

    /// <summary>
    /// The loft built (<see cref="BuildOnce"/>), and built again where a Curvature end's proof left pieces unresolved that a
    /// finer field would settle: their places refined, at most <see cref="MostProofRetries"/> times, the last refusing
    /// with loft-not-proved (decision 3211). A try built again drops its warnings; the try kept, or refused, keeps its own.
    /// </summary>
    private static (ModelShape Made, LoftReport Report) Build(IReadOnlyList<Shape> given, ModelLoftOptions options, bool surface, bool even, ref bool evened, IReadOnlyList<IShape>? objects, ProofBudget budget, DiagnosticCode? fellBack = null)
    {
        ProofRefinement? refine = null;
        Shortened? shortened = null;
        for (int retry = 0; shortened is null; retry++)
        {
            var last = retry >= MostProofRetries;
            using var trial = WarningLog.Trying();
            try
            {
                var built = BuildOnce(given, options, surface, even, ref evened, objects, fellBack, ProofRefinement.Of(refine, last, budget));
                trial.Stands();
                return built;
            }
            catch (ProofUnresolved unresolved) when (!last)
            {
                refine = ProofRefinement.With(refine, unresolved.Places, retry + 1);
            }
            catch (Shortened built)
            {
                // The loft built with its curvature ends shortened (decision 3206) stands in place of this try, whose
                // warnings are dropped with it (the try isn't kept), and its own are the step's
                shortened = built;
                break;
            }
            catch
            {
                // A refusal is the step's, with the warnings raised on the way to it
                trial.Stands();
                throw;
            }
        }
        foreach (var warning in shortened!.Warnings)
            WarningLog.Raise(warning);
        return shortened.Built;
    }

    private static (ModelShape Made, LoftReport Report) BuildOnce(IReadOnlyList<Shape> given, ModelLoftOptions options, bool surface, bool even, ref bool evened, IReadOnlyList<IShape>? objects, DiagnosticCode? fellBack, ProofRefinement refine)
    {
        var closed = options.Closed;
        // By arc length throughout is by arc length between the joined points; within the faces it differs only in what
        // the curves are made to (decision 3050)
        var throughout = options.Pairing == LoftPairing.ArcLengthThroughout;
        var pairing = Between(options.Pairing);
        // A vertex first or last closes the loft to a tip (decision 3252): every section along the loft, `count`, the
        // tips among them; `k` those with edges, the first of them `first` along the loft
        var (startTip, endTip) = Tips(given, options);
        var tipped = startTip is not null || endTip is not null;
        var count = given.Count;
        var first = startTip is null ? 0 : 1;
        var k = count - first - (endTip is null ? 0 : 1);
        bool IsTip(int s) => (s == 0 && startTip is not null) || (s == count - 1 && endTip is not null);
        var read = Enumerable.Range(first, k).Select(i => ReadLoops(given[i], i, surface)).ToList();
        var sections = read.Select(x => x.Outer).ToList();
        // Open sections make a surface, and are never mixed with closed ones (decision 3251)
        var open = sections[0].Open;
        if (sections.FindIndex(x => x.Open != open) is var differs and >= 0)
            throw Failures.Failed([Diagnostic.Error(ConstructionDiagnostics.LoftSectionsDiffer, string.Create(CultureInfo.InvariantCulture,
                $"The loft's sections are open and closed: section {first + 1} is {(open ? "open" : "closed")} and section {differs + first + 1} {(open ? "closed" : "open")}, and a loft goes through sections all open (a surface) or all closed."))
                .WithValue("section", differs + first).WithValue("open", sections[differs].Open ? 1 : 0).WithShapes(sections[0].Given, sections[differs].Given)]);
        if (open)
            Directions(sections, options, first);
        // Each face's holes, in its inner wires' order (decision 3249)
        var holes = read.Select(x => x.Holes).ToList();
        var holed = holes.Any(h => h.Count > 0);
        if (holed && tipped)
        {
            var s = holes.FindIndex(h => h.Count > 0);
            throw Failures.Failed([Diagnostic.Error(ConstructionDiagnostics.LoftSectionsDiffer, string.Create(CultureInfo.InvariantCulture,
                $"The loft's sections have different numbers of holes: section {s + first + 1} has {holes[s].Count} and the point {(startTip is not null ? "starting" : "ending")} the loft has none, and a loft carries each hole through every section."))
                .WithValue("section", s + first).WithValue("holes", holes[s].Count).WithValue("first-holes", startTip is not null ? 0 : holes[0].Count).WithShapes(sections[s].Given)]);
        }
        // Where each section stands along the loft: its center, or a tip
        var centers = Enumerable.Range(0, count).Select(i => i < first ? startTip!.Value : i >= first + k ? endTip!.Value : sections[i - first].Centroid).ToArray();
        // Along a centerline (decision 3234): each section's place and frame on it, its tangent the loft's way there
        CenterlinePath? centerline = null;
        if (options.Centerline is not null)
        {
            if ((startTip is not null && options.Start is not SectionCondition.Free) || (endTip is not null && options.End is not SectionCondition.Free))
                throw Refusal(ModelingDiagnostics.LoftOptionsConflict,
                    "A point end along a centerline is sharp in this version: free its condition, or loft without the centerline.", []);
            centerline = ReadCenterline(options.Centerline);
            PlaceOnCenterline(centerline, count, IsTip, first, sections, holes, centers, given, !options.Rails.IsEmpty);
        }

        // Each section turned so the loft runs anticlockwise round it about the loft's way there
        for (int i = 0; i < k; i++)
        {
            var at = i + first;
            var way = centerline is not null ? centerline.Frames[at].E3
                : closed ? centers[(at + 1) % count] - centers[(at + count - 1) % count]
                : at == 0 ? centers[1] - centers[0]
                : at == count - 1 ? centers[count - 1] - centers[count - 2]
                : centers[at + 1] - centers[at - 1];
            // An open section's direction was chosen by its neighbors; its normal is turned the loft's way, a straight one's
            // the way square to it (decision 3251)
            if (open)
            {
                var section = sections[i];
                if (section.Straight)
                {
                    var chord = (section.Pieces[^1].At(section.Pieces[^1].T1) - section.Pieces[0].At(section.Pieces[0].T0)).Normalized();
                    var square = way - chord * way.Dot(chord);
                    if (square.Magnitude > 1e-12 * Math.Max(1, way.Magnitude))
                        section.Normal = square.Normalized();
                }
                else if (section.Normal.Dot(way) < 0)
                    section.Normal = -section.Normal;
                continue;
            }
            // A section whose plane holds the loft's way (side on) can't be told round: refused rather than guessed
            if (!(way.Magnitude > 1e-9 * Math.Max(1, sections[i].Size)) || Math.Abs(way.Normalized().Dot(sections[i].Normal)) < 1e-3)
                // Named by its place among the sections given (a point first counts), as the other loft refusals name it:
                // the value from 0, the words from 1 (decision 3378)
                throw Refusal(ModelingDiagnostics.LoftSectionEdgeOn,
                    $"Section {at + 1} lies edge on to the loft's way there (or the sections either side of it are at its center), so which way round it runs can't be told.",
                    [("section", at)], sections[i].Given);
            sections[i].Orient(way);
            // A hole is lofted as the outer is, anticlockwise about the loft's way, and its faces turned to face into it
            // when the solid is made; its conditions are its face's, so it takes the outer's normal (decision 3250)
            foreach (var hole in holes[i])
            {
                hole.Orient(way);
                hole.Normal = sections[i].Normal;
            }
        }
        var rule = options.Interpolation;
        // The ends along the loft, and each end's section (with edges) among `sections`
        var ends = closed ? [] : new[] { (Section: 0, End: options.Start), (Section: count - 1, End: options.End) };
        // Which way the loft lies from each end's section, along its normal (the loft's way): on at the first, back at the
        // last; the faces an end carries on lie the other way (decision 3275)
        foreach (var (s, end) in ends)
            if (!IsTip(s))
            {
                sections[s - first].Side = s == 0 ? 1 : -1;
                sections[s - first].Bending = end is SectionCondition.Curvature;
                foreach (var hole in holes[s - first])
                    (hole.Side, hole.Bending) = (s == 0 ? 1 : -1, end is SectionCondition.Curvature);
            }
        foreach (var (s, end) in ends)
            if (!IsTip(s) && end is SectionCondition.Perpendicular && !sections[s - first].Planar)
                throw Refusal(ModelingDiagnostics.NotPlanar, sections[s - first].Straight ? $"Section {s + 1} is straight, so it has no plane, and no normal for the loft to leave it along."
                        : string.Create(CultureInfo.InvariantCulture, $"Section {s + 1} is {sections[s - first].Flatness:G3} mm out of its plane, so it has no normal for the loft to leave it along."),
                    [("section", s), ("distance", sections[s - first].Flatness)], sections[s - first].Given);
        if (!closed && !surface)
            foreach (var s in new[] { startTip is null ? 0 : -1, endTip is null ? k - 1 : -1 }.Where(x => x >= 0))
            {
                // Which end: with a point first and one section with edges, section 0 is the loft's last (decision 3378)
                var end = s == 0 && startTip is null ? "first" : "last";
                if (!sections[s].Planar)
                    throw Refusal(ModelingDiagnostics.NotPlanar, string.Create(CultureInfo.InvariantCulture,
                        $"The loft's {end} section is {sections[s].Flatness:G3} mm out of its plane, so the solid's end there can't be capped."),
                        [("section", s + first), ("distance", sections[s].Flatness)], sections[s].Given);
                // A cap with holes lies on the outer's plane, so its holes must too
                foreach (var hole in holes[s])
                {
                    var off = OffPlane(hole, sections[s]);
                    if (!(off <= EdgeTolerance))
                        throw Refusal(ModelingDiagnostics.NotPlanar, string.Create(CultureInfo.InvariantCulture,
                            $"Hole {hole.Hole + 1} of the loft's {end} section is {off:G3} mm off its outer wire's plane, so the solid's end there can't be capped."),
                            [("section", s + first), ("hole", hole.Hole), ("distance", off)], sections[s].Given);
                }
            }
        foreach (var (s, end) in ends)
            if (!IsTip(s))
            {
                CheckAlong(sections[s - first], s, end);
                // A taper leans the loft into the face its section bounds, which an open section hasn't (decision 3255)
                if (open && Tapered(end))
                    throw Refusal(ModelingDiagnostics.LoftOptionsConflict,
                        $"The loft's {(s == 0 ? "first" : "last")} section is open, so it bounds no face for a taper to lean into or away from: leave it square, or give it a direction with Along.",
                        [("section", s)], sections[s - first].Given);
            }
        // A Curvature end's section lying off its B-spline or Bézier faces, within the hold, is brought onto them, its faces
        // chosen first on the section given (decision 3221): the cache that chose them is the loft's then
        // Not where rails are given (review 3's B1): a rail is drawn through the section given, and must meet it within
        // RailMeets, far less than a move; such a loft is built as before the snap
        FaceCache? snapped = null, scratch = null;
        if (options.Rails.IsEmpty)
            snapped = Snapped(ends, IsTip, first, sections, holes, given, refine, out scratch);
        // A rounded nose's axis at each point end with a condition, and the neighbor's reach from it (decision 3253)
        var noses = new (Vector3D Axis, double Reach)?[2];
        foreach (var (s, end) in ends)
            if (IsTip(s) && end is not SectionCondition.Free)
                noses[s == 0 ? 0 : 1] = NoseAxis(centers[s], sections[s == 0 ? 0 : k - 1], s, s != 0, end, given[s]);

        // Tag sets become connectors (decision 3280), each said in the report as the tag's
        // (made only where there are tags or rails, so a loft without them makes nothing more)
        var sources = options.Tags.IsEmpty && options.Rails.IsEmpty ? null : new Dictionary<LoftConnector, (string? Tag, int? Rail)>();
        if (sources is not null)
            foreach (var (connector, tag) in TagConnectors(objects, options, count, IsTip, first, sections, holes, pairing))
                sources.TryAdd(connector, (tag, null));
        // Rails (decision 3281): read, crossed with the sections, their crossings joined as connectors (the rail's own,
        // and its tag's); a lone rail on a loop without corners reaches half way round, where it stops (decision 3282)
        List<RailPath> rails = [];
        List<Point3D> halfway = [];
        if (!options.Rails.IsEmpty)
        {
            if (closed)
                throw Refusal(ModelingDiagnostics.LoftOptionsConflict, "A ring takes no rails: the loft follows rails between a first section and a last.", []);
            rails = ReadRails(options, objects, count, IsTip, first, sections, holes, centers, options.Interpolation != LoftInterpolation.Smooth, pairing);
            foreach (var (connector, rail, tag) in RailConnectors(rails, count, closed, IsTip))
                if (!sources!.TryAdd(connector, (tag, rail)))
                    sources[connector] = (sources[connector].Tag ?? tag, rail);
            var stops = HalfwayStops(rails, count, closed, IsTip, first, sections, pairing, out var alone);
            foreach (var (connector, point) in stops)
            {
                sources!.TryAdd(connector, (null, null));
                halfway.Add(point);
            }
            if (alone is { } stop)
                halfway.Add(stop);
        }
        // One section and a point (or a point either side) has no pair of sections, so none of those connectors: the tags'
        // points, the rails' crossings and the halfway stop cut its faces as marks (decision 83301). Before, a rail that met
        // the section between its corners was dropped, and reported 0 from the loft
        List<Point3D>? marks = null;
        if (k == 1 && sources is not null)
            marks = [.. options.Tags.Select(tag => TagPointOn(objects, first, tag, sections[0], pairing)), .. rails.Select(rail => rail.Crossings[first]), .. halfway];
        if (sources is { Count: > 0 })
            options = options with { Connectors = [.. options.Connectors, .. sources.Keys] };
        // Counted among the sections with edges, as the pairing counts them
        IReadOnlyDictionary<LoftConnector, (string? Tag, int? Rail)>? sourcesHere = sources is null || first == 0 ? sources
            : sources.ToDictionary(x => x.Key with { Section = x.Key.Section - first }, x => x.Value);

        // The connectors given on holes join holes (decision 3249); the rest, the outer wires
        var outerOptions = tipped ? TipOptions(options, first, k, count, startTip, endTip) : options;
        List<(LoftConnector Connector, int From, int To)> holeJoins = [];
        if (holed)
        {
            (var onOuter, holeJoins) = RouteConnectors(sections, holes, options, pairing);
            outerOptions = options with { Connectors = [.. onOuter] };
        }
        var c = Correspond(sections, outerOptions, sourcesHere, first, marks);
        var loops = new List<Loop> { new() { Sections = sections, C = c } };
        if (holed)
            foreach (var chain in HoleChains(sections, holes, c, holeJoins, pairing, closed))
            {
                var chained = Enumerable.Range(0, k).Select(s => holes[s][chain[s]]).ToList();
                var joins = holeJoins.Where(x => x.From == chain[x.Connector.Section]).Select(x => x.Connector);
                loops.Add(new Loop { Sections = chained, C = Correspond(chained, options with { Seams = [], Connectors = [.. joins] }, sourcesHere, first) });
            }

        // Along the loft, v runs by the mean distance between the outer wires' partners, section to section, from 0 to 1;
        // the holes share it, and the outer's rule and conditions (decision 3250)
        // To a tip, by the mean distance from its neighbor's points (decision 3252)
        var v = new double[count + 1];
        // Along a centerline, v is its length to each section's crossing (decision 3233)
        for (int s = 0; centerline is null && s < (closed ? count : count - 1); s++)
        {
            double sum = 0;
            var next = (s + 1) % count;
            if (IsTip(s) || IsTip(next))
            {
                var (r, tip) = IsTip(s) ? (next - first, centers[s]) : (s - first, centers[next]);
                for (int i = 0; i < 64; i++)
                    sum += sections[r].AtFraction(c.ToSection(r, (i + 0.5) / 64), pairing).DistanceTo(tip);
            }
            else
            {
                var (a, b) = (s - first, next - first);
                for (int i = 0; i < 64; i++)
                {
                    var f = (i + 0.5) / 64;
                    var here = c.ToSection(a, f);
                    sum += sections[b].AtFraction(c.Map(a, here), pairing).DistanceTo(sections[a].AtFraction(here, pairing));
                }
            }
            v[s + 1] = v[s] + sum / 64;
        }
        var length = centerline?.Length ?? (closed ? v[count] : v[count - 1]);
        if (!(length > 1e-9))
            throw Refusal(ModelingDiagnostics.LoftFailed, "The loft's sections lie on one another, so there is nothing to loft between them.", [], [.. sections.Select(x => x.Given)]);
        if (centerline is not null)
            Array.Copy(centerline.V, v, count);
        else
            for (int s = 0; s <= count; s++)
                v[s] /= length;
        if (!closed)
            v[count - 1] = 1;
        // With rails, the sections' places along the loft are the rails' spacing (decision 3283); along a centerline, its
        // own (decision 3239)
        if (rails.Count > 0 && centerline is null)
            Spacing(rails, v, count, options.RailsByHeight);

        // Each loop's columns, its sections' curves across each exact and compatible. A tangent end's direction is blended
        // to the corners' by cubics: at degree 3 or more a face whose sections are lines takes that blend exactly, where a
        // degree-1 face would be refined many times to follow it
        var least = ends.Any(e => e.End is SectionCondition.Tangent or SectionCondition.Curvature || Tapered(e.End)) ? 3 : 1;
        foreach (var loop in loops)
            MakeColumns(loop, pairing, closed, even, ref evened, least);
        var columns = loops[0].Columns;
        var points = loops[0].Points;
        var columnCount = columns.Length;
        // Every loop's columns, for what is done to each alike
        var allColumns = loops.Count == 1 ? columns : [.. loops.SelectMany(x => x.Columns)];

        // How far the pairing within each face strays from the rule, said where it is more than a thousandth of a face; by
        // arc length throughout, where it is past the tolerance: where the sections' curves couldn't be reparametrized
        var departure = PairingDeparture(sections, columns, pairing, closed);
        var ofHole = "";
        var parts = columns.Length;
        for (int h = 1; h < loops.Count; h++)
        {
            var d = PairingDeparture(loops[h].Sections, loops[h].Columns, pairing, closed);
            if (d.Largest > departure.Largest)
                (departure, ofHole, parts) = (d, $" round hole {loops[h].Sections[0].Hole + 1} of the first section", loops[h].Columns.Length);
        }
        // Where it is: the part of the side between two neighboring joined points, a face of its own where the loop is
        // split, a part of one face round where it is joined (decision 94601); `face` counts those parts, from the seam
        var between = string.Create(CultureInfo.InvariantCulture, $"Between joined points {departure.Face + 1} and {(sections[0].Open ? departure.Face + 1 : (departure.Face + 1) % parts) + 1}{ofHole}");
        // The figure as the report states it, raised by its rounding (decision 98701), in the warnings too
        var stated = Figure.Measured(departure.Largest, departure.Scale).Value;
        if (!throughout && departure.Largest > PairingWarning)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftPairingApproximate, string.Create(CultureInfo.InvariantCulture,
                $"{between}, sections {departure.Section + first + 1} and {(departure.Section + 1) % k + first + 1} are paired up to {stated:P1} of the width between them from equal {(pairing == LoftPairing.ArcLength ? "arc length" : "parameter")}: their exact curves don't run evenly together there. Connectors place points exactly where they matter."))
                .WithValue("largest", stated).WithValue("face", departure.Face).WithValue("section", departure.Section));
        if (throughout && departure.Largest > PairingTolerance)
        {
            // Why: where the loft paired evenly was refused and this one built in its place, that refusal (decision 3051)
            var why = fellBack is null ? "their exact curves couldn't be made to run evenly together there"
                : fellBack == ModelingDiagnostics.LoftNotProved || fellBack == ConstructionDiagnostics.LoftFolds
                    ? "the loft with their curves made to run evenly together couldn't be proved free of folds and crossings, so it is built with its curves as made"
                    : $"the loft with their curves made to run evenly together was refused ({fellBack}), so it is built with its curves as made";
            var warning = Diagnostic.Warning(ModelingDiagnostics.LoftPairingApproximate, string.Create(CultureInfo.InvariantCulture,
                $"{between}, sections {departure.Section + first + 1} and {(departure.Section + 1) % k + first + 1} are paired up to {stated:P3} of the width between them from equal {(pairing == LoftPairing.ArcLength ? "arc length" : "parameter")}, past {PairingTolerance:G1}: {why}. Connectors place points exactly where they matter."))
                .WithValue("largest", stated).WithValue("face", departure.Face).WithValue("section", departure.Section);
            WarningLog.Raise(fellBack is null ? warning : warning.WithValue("fell-back", 1));
        }

        // The derivatives the ends ask, at the breakpoints made once, then across each column; a hole's from its face's
        // normal, or the faces given that hold its points
        // Each column given its tips' curves: from here on its curves run along the whole loft, a curve for each of `count`
        if (tipped)
            foreach (var column in columns)
                WithTips(column, startTip, endTip);
        var faces = snapped ?? new FaceCache { Refine = refine };
        if (snapped is null && scratch is not null)
            faces.Share(scratch);
        // Each end's picks, checked to name its faces (decision 3279); where the section was brought onto its faces, they
        // were placed then
        if (snapped is null)
            foreach (var (s, end) in ends)
                faces.Picked(s, end, given[s]);
        foreach (var (s, end) in ends)
            if (IsTip(s))
            {
                if (noses[s == 0 ? 0 : 1] is { } nose)
                    TipConditions(columns, s, s == 0 ? 1 : count - 2, centers[s], nose.Axis, WeightOf(end)!.Value, s == 0 ? v[1] - v[0] : v[count - 1] - v[count - 2]);
            }
            else if (centerline is null)
                foreach (var loop in loops)
                    Conditions(loop.Sections[s - first], s, s - first, end, loop.Columns, loop.Points, length, faces);
            // Along a centerline a tangent or tapered end is fitted at the centerline's pace; the others are set in its
            // frame below
            else if (end is SectionCondition.Tangent || Tapered(end))
                foreach (var loop in loops)
                    Conditions(loop.Sections[s - first], s, s - first, end, loop.Columns, loop.Points, length, faces, CenterlineSpeed(centerline, s));
        // A pick placed on no run of its end's section is refused (decision 3279)
        foreach (var (s, end) in ends)
            faces.Unpicked(s, end, given[s]);
        // Along a centerline, each column in its sections' frames, where the loft is built by its rule (decision 3233)
        Dictionary<Column, Column>? local = null;
        if (centerline is not null)
        {
            local = [];
            foreach (var column in allColumns)
                local[column] = LocalColumn(centerline, column, ends);
        }

        // Along the loft, by its rule, at the end weights asked (and smaller, to find the largest that builds where they fold)
        var conditioned = ends.Where(e => e.End is not SectionCondition.Free).Select(e => e.Section).ToHashSet();
        // A Curvature end adds a second derivative row there (decision 3257)
        var curved = ends.Where(e => e.End is SectionCondition.Curvature).Select(e => e.Section).ToHashSet();
        List<(double V, int Order, int Section, int Closure)> rows = [];
        LoftLu? vLu = null;
        LoftBasis vBasis;
        // Two free sections: NoOvershoot's secant is the segment between them, built as Straight (and Smooth) build it
        var shape = rule == LoftInterpolation.NoOvershoot && count == 2 && conditioned.Count == 0 ? LoftInterpolation.Straight : rule;
        if (shape == LoftInterpolation.Smooth)
            (rows, vBasis, vLu) = AlongLoft(count, v, closed, conditioned, curved);
        else
            // NoOvershoot's spans cubics, quintics where an end asks curvature (decision 3265)
            vBasis = BandedBasis(v, count, closed, shape == LoftInterpolation.Straight ? 1 : curved.Count > 0 ? 5 : 3);
        // The caps, at the ends that aren't tips
        var caps = new List<Cap>();
        if (!closed && !surface && startTip is null)
            caps.Add(new Cap(sections[0].Centroid, sections[0].Normal, Corners(sections[0]).Min, Corners(sections[0]).Max, 0.0));
        if (!closed && !surface && endTip is null)
            caps.Add(new Cap(sections[k - 1].Centroid, -sections[k - 1].Normal, Corners(sections[k - 1]).Min, Corners(sections[k - 1]).Max, 1.0));
        var size = sections.Max(x => x.Size) + centers.Max(x => x.DistanceTo(centers[0]));
        // Rails along a centerline (decisions 3239 and 3240): each proved to cross every plane square to it once, and
        // written in its frames, where they are applied; their fits take half the tolerance where any is fitted
        List<RailAlong> railsAlong = [];
        List<RailPath> localRails = [];
        List<LoftReport.RailReport>? localReports = null;
        if (centerline is not null && rails.Count > 0)
        {
            // A rail of more spans than the loft takes poles along it, refused before the work (decision 3244)
            var spans = 0;
            foreach (var rail in rails)
            {
                var before = spans;
                if ((spans += RailSpans(rail)) > MostRailPoles)
                    throw TooComplex(centerline, rail, spans, before > 0, centerline.Tolerance / 2);
            }
            railsAlong = [.. rails.Select(rail => ProveRail(centerline, rail, v, count, size))];
            foreach (var railAlong in railsAlong)
                localRails.Add(LocalRail(centerline, railAlong, v, count, IsTip, conditioned.Contains(0), conditioned.Contains(count - 1), size, centerline.Tolerance / 2,
                                         localRails.Sum(x => x.Pieces[0].Poles.Length)));
            if (localRails.Any(x => x.Fitted))
                centerline.RailShare = centerline.Tolerance / 2;
        }
        // Each place along the loft as the measures along it take it: a tip's normal its nose's axis, else its neighbor's,
        // and a sharp tip's spans measured straight only (decision 3252)
        var stations = Enumerable.Range(0, count).Select(s =>
        {
            if (!IsTip(s))
                return new Station(centers[s], sections[s - first].Normal, sections[s - first].Size);
            var nose = noses[s == 0 ? 0 : 1];
            return new Station(centers[s], nose?.Axis ?? sections[s == 0 ? 0 : k - 1].Normal, 0, nose is not null);
        }).ToList();
        var frame = LoftFrame(centers[0], centers[count - 1], stations[0].Normal, points[0, 0], size);
        // A Straight loft turns a corner along each section within it (and round a ring, at every section)
        var creases = options.Interpolation != LoftInterpolation.Straight ? []
            : Enumerable.Range(closed ? 0 : 1, closed ? count : count - 2).Select(s => (v[s], stations[s].Normal)).ToList();
        var checkedStops = false;
        // Each loop's columns narrower than a thousandth of the loft at every section, which the fold check passes over
        foreach (var loop in loops)
        {
            var (n, at) = (loop.Columns.Length, loop.Points);
            loop.Sliver = new bool[n];
            for (int j = 0; j < n; j++)
                // A column closed to a point (decision 3286) is not: its own patches are proved as a tip's, and its
                // neighbors, which meet only at the point, are parted by their directions from it (review 2)
                loop.Sliver[j] = Enumerable.Range(0, k).All(s => at[s, j].DistanceTo(at[s, at.GetLength(1) > n ? j + 1 : (j + 1) % n]) < 1e-3 * size);
        }
        // A column's poles along the loft by its rule
        H4[,] GridOf(Column column, double startScale, double endScale, bool[] moving)
        {
            var grid = shape switch
            {
                LoftInterpolation.Straight => StraightGrid(column, count, closed),
                LoftInterpolation.NoOvershoot => MonotoneGrid(column, v, centerline is null ? frame : Unit, startScale, endScale, conditioned.Contains(0),
                                                              conditioned.Contains(count - 1), moving, 1e-12 * Math.Max(1, length),
                                                              curved.Contains(0), curved.Contains(count - 1)),
                LoftInterpolation.Smooth => Interpolated(column, rows, vLu!, vBasis.PoleCount, startScale, endScale, count - 1),
                _ => throw new LayerArgumentOutOfRangeException(nameof(options), options.Interpolation, "The loft's interpolation isn't one of LoftInterpolation's values."),
            };
            // A tip's row is the tip to the bit, as the fold proof's factor and the degenerate edges take it
            if (tipped)
                for (int i = 0; i < grid.GetLength(0); i++)
                {
                    if (startTip is not null)
                        grid[i, 0] = column.Curves[0].Poles[i];
                    if (endTip is not null)
                        grid[i, grid.GetLength(1) - 1] = column.Curves[count - 1].Poles[i];
                }
            return grid;
        }
        // Each rail mapped onto the loft's v: exactly (affine or Möbius, set above), or fitted where asked or needed
        if (rails.Count > 0 && centerline is null)
        {
            Func<double, double>? height = null;
            // At a Curvature end the rails' own bending is the loft's (decision 3266), which a rail fitted by height hasn't
            if (options.RailsByHeight && ends.FirstOrDefault(e => e.End is SectionCondition.Curvature && !IsTip(e.Section)) is { End: not null } byHeight)
                throw CurvedFit(rails[0], byHeight.Section, true);
            if (options.RailsByHeight)
            {
                var centerGrid = GridOf(CenterColumn(loops[0], count, first, IsTip, centers, frame, ends, length, noses, v), 1, 1, new bool[count]);
                var centerPoles = Enumerable.Range(0, centerGrid.GetLength(1)).Select(m => centerGrid[0, m]).ToArray();
                height = x => frame.Of(vBasis.Evaluate(centerPoles, x).Point).Z;
            }
            foreach (var rail in rails)
            {
                if (!rail.Fitted && !options.RailsByHeight)
                    continue;
                var unfitted = !options.RailsByHeight;
                FitRail(rail, v, count, height, frame, height is null ? 2 : shape switch { LoftInterpolation.Straight => 0, LoftInterpolation.NoOvershoot => 1, _ => 2 });
                if (unfitted)
                    WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftRailFitted, string.Create(CultureInfo.InvariantCulture,
                        $"Rail {rail.Index + 1}'s crossings are spaced too unevenly against the sections' for the loft to follow it exactly, so it is fitted to the loft's spacing within 5e-8 mm, with {rail.Pieces[0].Poles.Length} poles along the loft."))
                        .WithValue("rail", rail.Index).WithValue("poles", rail.Pieces[0].Poles.Length));
            }
            foreach (var rail in rails)
                RailKnots(rail, v, count);
            // At a Curvature end the rails' own bending is the loft's (decision 3266): a rail fitted to the loft's spacing
            // has no bending of its own there to take, only its fit's. A join of a rail's curves within the end's span is
            // no fit (review 5, S2): the rail's jet is its first piece's own, one-sided, so it is taken as the whole curve is
            foreach (var (s, end) in ends)
            {
                if (end is not SectionCondition.Curvature || IsTip(s))
                    continue;
                foreach (var rail in rails)
                    if (rail.Fitted)
                        throw CurvedFit(rail, s, false);
            }
        }
        // A column closed to a point at a middle section (decision 3286) is cut there: a face either side, each closing to it
        IReadOnlyList<double> MiddleCuts(Column column)
        {
            if (column.Collapsed.Length == 0)
                return Array.Empty<double>();
            var at = new List<double>();
            for (int s = 1; s + 1 < column.Collapsed.Length; s++)
                if (column.Collapsed[s])
                    at.Add(v[s + first]);
            return at.Count == 0 ? Array.Empty<double>() : at;
        }
        List<H4[,]>? localGrids = null;
        LoftBasis? localBasis = null;
        // The work the weight search below has spent, in the lateral Bézier patches' poles each build gives the fold proof
        // (deterministic, as the clock isn't): bounded, so a loft each of whose builds is slow is refused within seconds
        long searchWork = 0;
        var searching = false;
        FoldFinding? Built(double startScale, double endScale)
        {
            var patches = new List<Patch>();
            var moving = new bool[count];
            foreach (var loop in loops)
                for (int j = 0; j < loop.Columns.Length; j++)
                {
                    (loop.Columns[j].Grid, loop.Columns[j].VBasis, loop.Columns[j].UBasis, loop.Columns[j].Cuts, loop.Columns[j].Plain, loop.Columns[j].Rails, loop.Columns[j].RailAllowance) = (GridOf(local?[loop.Columns[j]] ?? loop.Columns[j], startScale, endScale, moving), vBasis, null, MiddleCuts(loop.Columns[j]), null, Array.Empty<int>(), null);
                    if (!WeightsPositive(loop.Columns[j].Grid))
                        return new FoldFinding(loop.Points[0, j], false, true);
                }
            // Along a centerline: its bends proved, then the local loft carried along it (decisions 3233 and 3235)
            if (centerline is not null)
            {
                // With rails, they are applied to the local loft first, in the centerline's frames (decision 3239); with a
                // tilted section, its tilt blended out (decision 3241)
                localBasis = vBasis;
                if (centerline.Tilted)
                {
                    localBasis = TiltBasis(vBasis, v, count);
                    foreach (var column in allColumns)
                        column.Grid = TiltField(centerline, column.Grid, vBasis, localBasis, local![column].Curves, v, count);
                }
                if (rails.Count > 0)
                {
                    if (RailsInFrame(centerline, loops, local!, localRails, halfway, column => GridOf(column, startScale, endScale, new bool[count]), vBasis,
                                     count, first, IsTip, ends, noses, v, size, rule, faces, startScale, endScale) is not { } applied)
                        return new FoldFinding(loops[0].Points[0, 0], false, true);
                    (localReports, localBasis) = applied;
                }
                localGrids = [.. allColumns.Select(x => x.Grid)];
                ProveBend(centerline, [.. allColumns.Select(x => (x.Grid, x.Basis))], localBasis, given);
                var (bent, grids) = Bend(centerline, localGrids, localBasis, conditioned.Contains(0), conditioned.Contains(count - 1));
                for (int g = 0; g < allColumns.Length; g++)
                {
                    (allColumns[g].Grid, allColumns[g].VBasis) = (grids[g], bent);
                    allColumns[g].Cuts = [.. centerline.Cuts.Concat(allColumns[g].Cuts).Distinct().Order()];
                    if (!WeightsPositive(grids[g]))
                        return new FoldFinding(centerline.Crossings[0], false, true);
                }
            }
            // The rails' faces, made from the loft without rails by the rails' maps (decision 3282)
            if (rails.Count > 0 && centerline is null)
            {
                ApplyRails(loops, rails, halfway, column => GridOf(column, startScale, endScale, new bool[count]), vBasis, count, first, IsTip,
                           centers, frame, ends, length, noses, v, size, faces, startScale, endScale);
                foreach (var loop in loops)
                    for (int j = 0; j < loop.Columns.Length; j++)
                        if (!WeightsPositive(loop.Columns[j].Grid))
                            return new FoldFinding(loop.Points[0, j], false, true);
            }
            // A NoOvershoot loft that would stop dead at a section (every pole's slope there nothing: it turns back the way
            // it came) is refused as that, before its folds are sought
            if (shape == LoftInterpolation.NoOvershoot && !checkedStops && centerline is null)
            {
                checkedStops = true;
                for (int s = 0; s < count; s++)
                    if (!moving[s] && !conditioned.Contains(s))
                        throw Refusal(ModelingDiagnostics.LoftMonotoneStops,
                            $"A NoOvershoot loft would stop dead at section {s + 1}: it lies beyond both its neighbors (or level with them) every way, so the loft can only turn back there. Make it Smooth, or move the section.",
                            [("section", s)], given[s]);
            }
            for (int l = 0; l < loops.Count; l++)
                for (int j = 0; j < loops[l].Columns.Length; j++)
                {
                    // A column closed to a point at an end is proved as a tip's (decision 3286)
                    var column = loops[l].Columns[j];
                    var closesFirst = startTip is null && column.Collapsed.Length > 0 && column.Collapsed[0];
                    var closesLast = endTip is null && column.Collapsed.Length > 0 && column.Collapsed[^1];
                    List<(double V, Point3D Tip)>? middle = null;
                    for (int s = 1; s + 1 < column.Collapsed.Length; s++)
                        if (column.Collapsed[s])
                            (middle ??= []).Add((v[s + first], loops[l].Points[s, j]));
                    // The points of the columns beside it closed to one, on its edges
                    List<(double V, Point3D At)>? corners = null;
                    var columnsHere = loops[l].Columns.Length;
                    foreach (var side in new[] { j - 1, j + 1 })
                    {
                        var other = (side + columnsHere) % columnsHere;
                        if (open && (side < 0 || side >= columnsHere) || other == j)
                            continue;
                        var beside = loops[l].Columns[other];
                        for (int s = 0; s < beside.Collapsed.Length; s++)
                            if (beside.Collapsed[s] && !column.Collapsed[s])
                                (corners ??= []).Add((v[s + first], loops[l].Points[s, other]));
                    }
                    patches.AddRange(BezierPatches(column.Grid, column.Basis, column.VBasis, j, l,
                        closesFirst ? loops[l].Points[0, j] : startTip, closesLast ? loops[l].Points[k - 1, j] : endTip, middle, corners));
                }
            if (searching)
                searchWork += patches.Sum(p => (long)p.Poles.Length);
            return Folds(patches, [.. loops.Select(x => x.Sliver)], closed, caps, size, creases, open, refine.Budget);
        }
        if (Built(1, 1) is { } finding)
        {
            // Along a centerline the ends take no weights to search
            if (centerline is not null)
                throw Folded(finding, options, null, sections);
            // Where two rails meet between the sections, that is why it folds
            if (rails.Count > 1 && RailsMeet(rails, size) is { } meet)
                throw Refusal(ModelingDiagnostics.LoftRailsCross, string.Create(CultureInfo.InvariantCulture,
                    $"Rails {meet.Rail + 1} and {meet.Other + 1} meet or cross near ({meet.At.X:G6}, {meet.At.Y:G6}, {meet.At.Z:G6}), between the sections, so the loft would fold between them."),
                    [("rail", meet.Rail), ("other", meet.Other), ("x", meet.At.X), ("y", meet.At.Y), ("z", meet.At.Z)], [.. sections.Select(x => x.Given)]);
            // In a rounded nose's span: between the tip and the section beside it (with one section, the whole loft)
            bool InNose(Point3D at) =>
                (noses[0] is not null && (k == 1 || (at - sections[0].Centroid).Dot(sections[0].Normal) <= 0))
                || (noses[1] is not null && (k == 1 || (at - sections[k - 1].Centroid).Dot(sections[k - 1].Normal) >= 0));
            searching = true;
            throw Folded(finding, options, Limits(options, Built, () => searchWork > MostSearchWork), sections, InNose(finding.At));
        }
        // Built(1) left each column's grid at the weights asked. The surfaces pass through every section as made, checked
        // at five points of each span: an interpolation along the loft between sections nearly on one another could stray
        foreach (var column in allColumns)
            for (int s = 0; s < count; s++)
            {
                var curve = column.Curves[s];
                var (values, _) = LoftBasis.DistinctKnots(curve.Knots);
                for (int a = 0; a + 1 < values.Length; a++)
                    for (int m = 0; m <= 4; m++)
                    {
                        var u = values[a] + (values[a + 1] - values[a]) * m / 4;
                        var off = Evaluate(column.Grid, column.Basis, column.VBasis, u, v[s]).S.DistanceTo(curve.PointAt(u));
                        if (!(off <= EdgeTolerance))
                            throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                                $"The loft's surface strays {off:G3} mm from section {s + 1}, beyond {EdgeTolerance:G1} mm: {(rails.Count > 0
                                    ? $"{(rails.Count == 1 ? "its rail" : "one of its rails")}, {string.Join(" or ", (column.Rails.Count > 0 ? column.Rails.Order() : Enumerable.Range(0, rails.Count)).Select(r => $"rail {r + 1}"))}, can't be followed without leaving the section. Move it, or start it at a corner of the section."
                                    : "its sections may lie too close along it.")}"),
                                [("largest", off), ("tolerance", EdgeTolerance)], given[s]);
                    }
            }

        var (startReport, startAsked) = closed ? (null, null)
            : startTip is { } st ? TipReport(options.Start, allColumns, 0, st, noses[0]?.Axis)
            : EndReport(sections[0], options.Start, allColumns, 0, shape != LoftInterpolation.Smooth ? v[1] : 1, faces, LoopSection(loops, 0));
        var (endReport, endAsked) = closed ? (null, null)
            : endTip is { } et ? TipReport(options.End, allColumns, 1, et, noses[1]?.Axis)
            : EndReport(sections[k - 1], options.End, allColumns, 1, shape != LoftInterpolation.Smooth ? v[count - 2] : 0, faces, LoopSection(loops, k - 1));
        // An end condition is met, measured on the surfaces as made, or the loft is refused: judged on the number measured,
        // so a NaN refuses as it always did (the report holds no angle for it)
        foreach (var (asked, s) in new[] { (startAsked, 0), (endAsked, count - 1) })
            if (asked is { } offAsked && !(offAsked <= AngularTolerance * 180 / Math.PI))
                // Where rails lead the loft, it is a rail that leaves the section other than as the condition asks
                throw rails.Count > 0
                    ? RailsAgainstEnd(rails, s, s == 0 ? 0.0 : 1.0, offAsked, given[s])
                    : Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The loft meets section {s + 1} {offAsked:G3}° from the condition asked, beyond {AngularTolerance * 180 / Math.PI:G2}°."),
                    [("largest", offAsked * Math.PI / 180), ("tolerance", AngularTolerance)], given[s]);
        // A curvature end's bending as measured on the surfaces, or the loft is refused, naming where (decision 3260)
        foreach (var (report, s) in new[] { (startReport, 0), (endReport, count - 1) })
            if (report?.CurvatureFromRequested is { Value: var bent })
            {
                // Far from the origin (more than ten sizes, review 6's S1) the surfaces' rounding, about 1e-16 of their coordinates, is
                // moved into their curvature by the high degrees an end asking curvature takes, and differs from point to
                // point and between ways of evaluating it: an independent measure there read up to 1.4 times this one, so
                // the loft is held to half the tolerance, and the refusal says why, with the remedy (decision 3271)
                var at = report.CurvatureFromRequestedAt!.Value;
                var reach = at - new Point3D(0, 0, 0);
                var endSize = sections[s == 0 ? 0 : k - 1].Size;
                var far = reach.Magnitude > 10 * endSize;
                var holds = far ? NearLimit * CurvatureTolerance : CurvatureTolerance;
                // Judged on what the search found: the figure stated adds its rounding allowance (decision 98701), which this
                // judgment already carries in holding a far loft to half the tolerance (decision 3271)
                var found = bent - Figure.RoundingAllowance(0, EndCurvatureScale(sections[s == 0 ? 0 : k - 1], allColumns, at));
                if (found <= holds)
                    continue;
                var why = far
                    ? string.Create(CultureInfo.InvariantCulture, $" The loft lies {reach.Magnitude:G3} mm from the origin, {reach.Magnitude / endSize:G3} times the section's size, where the rounding of its coordinates moves its curvature this much and the measure is held to {holds:G1}: build it nearer the origin and move the part after.")
                    : "";
                throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The loft bends across section {s + 1} unlike its faces near ({at.X:G6}, {at.Y:G6}, {at.Z:G6}): its curvature there differs from theirs by {found:G3} of theirs, beyond {holds:G1}.{why}"),
                    [("section", s), ("largest", found), ("tolerance", holds), ("x", at.X), ("y", at.Y), ("z", at.Z)], given[s]);
            }
        // Where an end's search was spared, the proof deciding it, the figure reported is the larger of the search's and the
        // proof's bound (decision 3217): the spared search may read far under the true difference (17 times on a face
        // whose parameter runs unevenly), the bound never does. Judged above on the search's figure, as before: the bound
        // is within the tolerance wherever the loft is built, and far from the origin the gate's half tolerance is for the
        // search's rounding, which the proof (about the section's centre) doesn't take
        startReport = SparedReport(startReport, faces.SearchSpared[0]);
        endReport = SparedReport(endReport, faces.SearchSpared[1]);

        // How far the loft strays past its sections between them, proved or measured, and warned of past its rule's share
        // A pair with a tip doesn't twist
        var twists = Twists(sections, c, pairing);
        if (closed)
            WarnRingTwist(loops, twists, options, pairing);
        if (tipped)
            twists = [.. Enumerable.Repeat(Kerf.Geometry.Angle.FromDegrees(0), first), .. twists, .. Enumerable.Repeat(Kerf.Geometry.Angle.FromDegrees(0), endTip is null ? 0 : 1)];
        // A hole's columns measured as the outer's, about the outer sections' centers and bends; a tip's row its point
        var along = points;
        if (tipped)
        {
            along = new Point3D[count, columnCount];
            for (int s = 0; s < count; s++)
                for (int j = 0; j < columnCount; j++)
                    along[s, j] = IsTip(s) ? centers[s] : points[s - first, j];
        }
        LoftReport.OvershootReport overshoot;
        if (centerline is null)
        {
            overshoot = Overshoot(stations, allColumns, v, closed, frame, along, size);
            // A curvature end whose default length carries the loft far past its sections is shortened (decision 3206)
            Shorten(overshoot, stations.Count, given, options, surface, objects, refine.Budget, sections);
            // The weights a curvature end's warning offers (decision 3267): the loft built again with its curvature ends'
            // weights scaled, whose own warnings aren't this step's (a trial whose result only picks the hint): whether the
            // pole proof holds, and how far it strays (null where it isn't built). Any failure of a trial only leaves the
            // hint out (review 5, N1), but running out of memory or a cancel (decision 1943): the loft itself is built, and
            // what a trial meets the caller meets asking that weight
            (bool Proved, double? Largest) ProvedAt(double factor)
            {
                SectionCondition Scaled(SectionCondition end) => end is SectionCondition.Curvature c ? c with { Weight = (c.Weight ?? 1) * factor } : end;
                using (WarningLog.Trying())
                    try
                    {
                        Hinting.Value = true;
                        var trial = Run(given, options with { Start = Scaled(options.Start), End = Scaled(options.End) }, surface, objects, refine.Budget).Report.Overshoot;
                        return (trial.Proved, trial.Largest.Value);
                    }
                    catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException)
                    {
                        return (false, null);
                    }
                    finally
                    {
                        Hinting.Value = false;
                    }
            }
            // A trial offers no hint of its own: it would build again in turn
            WarnOvershoot(overshoot, rule, twists, allColumns, v, frame, options, conditioned, stations, Hinting.Value || Shortening.Value ? null : ProvedAt);
        }
        else
        {
            // Along a centerline, measured on the local loft lifted onto a straight one (decision 3235); a curvature
            // end, whose weight hint this would offer, is refused there (decision 3238)
            overshoot = CenterlineOvershoot(centerline, allColumns, localGrids!, localBasis!, stations, along, v, size, rule, twists, options);
            centerline.SurfaceTilt = SurfaceTilt(centerline, [.. allColumns.Select(x => (x.Grid, x.Basis))], allColumns[0].VBasis);
        }

        // Along a centerline, measured in its frames, and against the rails as drawn on the loft as made (decision 3239)
        var railReports = centerline is null || rails.Count == 0 ? rails.Select(rail => RailReportOf(rail, rails, loops, first, count, v, frame, size, rule)).ToList()
            : [.. localReports!.Select((report, i) =>
            {
                // Within the loft's own tolerance along the centerline, max(5e-8 mm, 1e-9 of its size), as the rail's fit
                // (half) and the bend's (the rest) are held (review 1, S1: an absolute 1e-7 refused fitted rails past
                // 100 mm that met their fits' own tolerances)
                // Measured on every span, every peak refined (decision 98702), raised by its rounding (decision 98701) and judged so
                var figure = Figure.Measured(RailDeviation(centerline, railsAlong[i], loops, first, count, v, size), RailScale(railsAlong[i].Rail, loops));
                var deviation = figure.Value;
                if (!(deviation <= centerline.Tolerance))
                    throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                        $"The loft strays {deviation:G3} mm from rail {i + 1} along its centerline, beyond {centerline.Tolerance:G3} mm."),
                        [("rail", i), ("largest", deviation), ("tolerance", centerline.Tolerance)]);
                return report with { Crossings = [.. rails[i].Crossings], Deviation = figure };
            })];
        var (shape1, record, sides) = Assemble(loops, v, closed, shape != LoftInterpolation.Smooth, given, startTip, endTip, surface, straight: shape == LoftInterpolation.Straight);
        // What later operations carry: the lateral faces' poles and degrees, from the columns' surfaces as the faces cut them
        var (poleCount, largestDegree) = LateralPoles(loops, v, count, closed, shape != LoftInterpolation.Smooth, sides);
        if (rails.Count > 1)
            WarnParametersDiffer(rails, railReports, loops, poleCount, size);
        ModelShape result = surface ? new Sketch(shape1).MadeBy(record, CreditRule.ConsumeAll, "Loft")
            : new Part([shape1.As<Solid>()]).MadeBy(record, CreditRule.ConsumeAll, "Loft");
        return (result, new LoftReport
        {
            Pairing = options.Pairing,
            Interpolation = rule,
            Seams = [.. Enumerable.Range(0, count).Select(s => IsTip(s) ? centers[s] : loops[0].Placed(s - first, sections[s - first].AtFraction(0, pairing)))],
            Connectors = [.. c.Connectors.Select(loops[0].Placed).Select(x => first == 0 ? x : x with { Section = x.Section + first })],
            Twists = [.. twists],
            // Measured (decision 98702): on every span of the sections' curves across each face and at 64 even places,
            // every peak refined; raised by its rounding (decision 98701)
            PairingDeviation = Figure.Measured(departure.Largest, departure.Scale),
            Start = startReport,
            End = endReport,
            LateralFaceCount = sides[0] == LoftLateralFaces.Split ? columnCount : 1,
            LateralFaces = sides[0],
            Overshoot = overshoot,
            Holes = HoleReport(loops, pairing, sides),
            Rails = [.. railReports],
            PoleCount = poleCount,
            LargestDegree = largestDegree,
            Centerline = centerline is null ? null : CenterlineReportOf(centerline),
        });
    }

    /// <summary>
    /// The poles of the lateral faces, summed, and their largest degrees: each column's surface cut into the faces Assemble
    /// makes (along the loft at its rows, and at the column's own cuts), each piece's poles across times those of its span
    /// along (the knots strictly within it, and its degree plus one).
    /// </summary>
    private static (int Poles, (int U, int V) Degree) LateralPoles(List<Loop> loops, double[] v, int count, bool closed, bool banded, LoftLateralFaces[] sides)
    {
        double[] rows = banded ? [.. Enumerable.Range(0, closed ? count + 1 : count).Select(s => s == count ? 1.0 : v[s])]
            : closed ? [0.0, v[count / 2], 1.0] : [0.0, 1.0];
        var (poles, du, dv) = (0, 0, 0);
        foreach (var (loop, l) in loops.Select((x, i) => (x, i)))
        {
            // A joined loop's columns share their breakpoints' poles (decision 94601), and each shared breakpoint's knot is
            // taken out once: two rows of poles fewer for each breakpoint but the seam, at the one degree across; a revolved loop's surfaces are its meridians' (decision
            // 94602), counted here as the joined surface's, an upper bound
            if (sides[l] != LoftLateralFaces.Split)
            {
                var degree = loop.Columns.Max(x => x.Basis.Degree);
                var across = 1 + loop.Columns.Sum(x => x.Grid.GetLength(0) - 1 + (degree - x.Basis.Degree) * (LoftBasis.DistinctKnots(x.Basis.Knots).Values.Length - 1)) - (loop.Columns.Length - 1);
                var basis = loop.Columns[0].VBasis;
                for (int i = 0; i + 1 < rows.Length; i++)
                {
                    var inside = basis.Knots.Count(x => x > rows[i] + 1e-15 && x < rows[i + 1] - 1e-15);
                    poles += across * (inside + basis.Degree + 1);
                }
                (du, dv) = (Math.Max(du, degree), Math.Max(dv, basis.Degree));
                continue;
            }
            foreach (var column in loop.Columns)
            {
                var basis = column.VBasis;
                IReadOnlyList<double> ends = column.Cuts.Count == 0 ? rows : [.. rows.Concat(column.Cuts).Distinct().Order()];
                var across = column.Grid.GetLength(0);
                var knots = basis.Knots;
                for (int i = 0; i + 1 < ends.Count; i++)
                {
                    var inside = 0;
                    foreach (var x in knots)
                        if (x > ends[i] + 1e-15 && x < ends[i + 1] - 1e-15)
                            inside++;
                    poles += across * (inside + basis.Degree + 1);
                }
                (du, dv) = (Math.Max(du, column.Basis.Degree), Math.Max(dv, basis.Degree));
            }
        }
        return (poles, (du, dv));
    }

    private static (Point3D Min, Point3D Max) Corners(Section section)
    {
        double x0 = double.MaxValue, y0 = double.MaxValue, z0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
        foreach (var piece in section.Pieces)
            for (int i = 0; i <= 32; i++)
            {
                var p = piece.At(piece.T0 + (piece.T1 - piece.T0) * i / 32);
                (x0, y0, z0, x1, y1, z1) = (Math.Min(x0, p.X), Math.Min(y0, p.Y), Math.Min(z0, p.Z), Math.Max(x1, p.X), Math.Max(y1, p.Y), Math.Max(z1, p.Z));
            }
        // Room for the chords' sag between the samples
        var room = 0.05 * Math.Max(x1 - x0, Math.Max(y1 - y0, z1 - z0));
        return (new Point3D(x0 - room, y0 - room, z0 - room), new Point3D(x1 + room, y1 + room, z1 + room));
    }

    /// <summary>A failure with a code, values and shapes: the loft's own refusals.</summary>
    // Set while a loft is built again only to pick the weight its overshoot warning offers (decision 3267)
    private static readonly AsyncLocal<bool> Hinting = new();

    /// <summary>A rail fitted to the loft's spacing refused at a Curvature end (decision 3266): its fit has no bending of its own.</summary>
    private static ModelingException CurvedFit(RailPath rail, int s, bool byHeight) =>
        Refusal(ModelingDiagnostics.LoftRailAgainstEnd, string.Create(CultureInfo.InvariantCulture,
            $"Rail {rail.Index + 1} {(byHeight ? "is followed by height (RailsByHeight)" : "crosses the sections too unevenly against their spacing for an exact map")}, so it is fitted to the loft's spacing, and section {s + 1}'s end asks curvature: there the loft bends as its rails do, and a fit has no bending of its own to take. {(byHeight ? "Leave RailsByHeight unset" : "Draw the rail so its parameter runs between its crossings as the sections are spaced (a Bézier, or a B-spline whose knots step evenly between them)")}, or make the end Tangent."),
            [("rail", rail.Index), ("section", s)]);

    private static ModelingException Refusal(DiagnosticCode code, string message, (string Name, double Value)[] values, params ReadOnlySpan<Shape> shapes)
    {
        var error = Diagnostic.Error(code, message);
        foreach (var (name, value) in values)
            if (double.IsFinite(value))
                error = error.WithValue(name, value);
        if (!shapes.IsEmpty)
            error = error.WithShapes(shapes);
        return Failures.Failed([error]);
    }

    // ---- The sections' curves ----

    /// <summary>
    /// Section s's part between parameters ta and tb of its piece, as a curve on [0, 1] the way the loft runs, exactly:
    /// a line as a line, a conic's arc in the quasi-angular form, a B-spline as its own segment; any other curve (an offset
    /// curve) approximated within the edges' tolerance and checked. Its end weights are made 1, so neighboring faces' shared
    /// edges are the same curve whatever the sections' weights.
    /// </summary>
    private static HCurve Exact(Section section, int index, double ta, double tb, out bool approximated)
    {
        approximated = false;
        var piece = section.Pieces[index];
        var (lo, hi) = (Math.Min(ta, tb), Math.Max(ta, tb));
        var backwards = ta > tb;
        var basis = piece.Basis is TrimmedCurve3D trimmed ? trimmed.BasisCurve : piece.Basis;
        HCurve curve;
        switch (piece.Kind)
        {
            case PieceKind.Line:
                curve = new HCurve(1, [0, 0, 1, 1], [H4.Of(piece.At(ta), 1), H4.Of(piece.At(tb), 1)]);
                break;
            case PieceKind.Conic:
            {
                var made = new TrimmedCurve3D(basis, lo, hi).ToBSpline(new ConversionOptions { Parametrization = ConicParametrization.QuasiAngular });
                curve = HCurve.Of(Failures.Get(made, () => "a section's arc as a B-spline"), backwards);
                break;
            }
            case PieceKind.Spline when basis is BSplineCurve3D or BezierCurve3D:
            {
                var spline = basis as BSplineCurve3D ?? Failures.Get(basis.ToBSpline(), () => "a section's Bézier as a B-spline");
                if (spline.IsPeriodic)
                    spline = spline.WithNonPeriodic();
                curve = HCurve.Of(spline.Segmented(lo, hi), backwards);
                break;
            }
            default:
            {
                var options = new ConversionOptions { Tolerance = EdgeTolerance / 2, Continuity = Continuity.C2, MaxSegments = 100, MaxDegree = 9, ForceApproximation = true };
                curve = HCurve.Of(Failures.Get(new TrimmedCurve3D(basis, lo, hi).ToBSpline(options), () => "a section's curve approximated"), backwards);
                approximated = true;
                break;
            }
        }
        // A rational span whose end weights differ is reparametrized (a Möbius map) to make them 1: its parameter is then
        // no longer the section's, linearly
        var ratio = curve.Poles[^1].W / curve.Poles[0].W;
        approximated |= piece.Kind != PieceKind.Conic && Math.Abs(ratio - 1) > 1e-13;
        if (!curve.TryUnitEndWeights())
        {
            // A rational curve of several spans with unequal end weights: approximated without weights, and checked
            var options = new ConversionOptions { Tolerance = EdgeTolerance / 2, Continuity = Continuity.C2, MaxSegments = 100, MaxDegree = 9, ForceApproximation = true };
            var spline = curve.ToBSpline();
            curve = HCurve.Of(Failures.Get(spline.ToBSpline(options), () => "a section's rational curve approximated"), false);
            curve.TryUnitEndWeights();
            approximated = true;
        }
        return curve;
    }

    /// <summary>The curves raised to one degree and given one set of knots, by exact steps: degree elevation and knot insertion.</summary>
    private static void Compatible(HCurve[] curves, int least)
    {
        var degree = Math.Max(least, curves.Max(x => x.Degree));
        for (int s = 0; s < curves.Length; s++)
            if (curves[s].Degree < degree)
            {
                var raised = curves[s].ToBSpline().WithDegree(degree);
                var unit = HCurve.Of(raised, false);
                // Raising keeps the end weights; the exact ends are kept as they were
                curves[s] = unit;
            }
        // The union of the inner knots, each as many times as the most any curve has it; knots within 1e-10 are one
        var union = new List<(double U, int Times)>();
        foreach (var curve in curves)
            foreach (var (u, times) in curve.InnerKnots())
            {
                var at = union.FindIndex(x => Math.Abs(x.U - u) <= 1e-10);
                if (at < 0)
                    union.Add((u, times));
                else if (union[at].Times < times)
                    union[at] = (union[at].U, times);
            }
        foreach (var curve in curves)
        {
            // A knot within 1e-10 of the union's is moved onto it: the curve moves by less than 1e-10 of its speed, and is
            // checked against its section after
            for (int i = 0; i < curve.Knots.Length; i++)
                foreach (var (u, _) in union)
                    if (curve.Knots[i] != u && Math.Abs(curve.Knots[i] - u) <= 1e-10)
                        curve.Knots[i] = u;
            var inserted = new List<double>();
            foreach (var (u, times) in union)
                for (int n = curve.Multiplicity(u); n < times; n++)
                    inserted.Add(u);
            curve.InsertKnots(inserted);
        }
    }

    /// <summary>
    /// How far section s's curve in a column strays from the section, at five points in each span, each measured by
    /// Newton's method on the section's own curve from the matching parameter.
    /// </summary>
    private static double Checked(Section section, Column column, int s)
    {
        var curve = column.Curves[s];
        var piece = section.Pieces[column.Piece[s]];
        var (values, _) = LoftBasis.DistinctKnots(curve.Knots);
        double fit = 0;
        for (int a = 0; a + 1 < values.Length; a++)
            for (int m = 0; m <= 4; m++)
            {
                var u = values[a] + (values[a + 1] - values[a]) * m / 4;
                var p = curve.PointAt(u);
                fit = Math.Max(fit, piece.At(Matching(piece, column.TA[s], column.TB[s], Start(column, s, u), p)).DistanceTo(p));
            }
        return fit;
    }

    // Where Newton's method starts for section s's parameter at u across a column: the straight guess, or a reparametrized
    // curve's own
    private static double Start(Column column, int s, double u) =>
        column.Guess.Length > s && column.Guess[s] is { } guess
            ? Math.Clamp(guess(u), Math.Min(column.TA[s], column.TB[s]), Math.Max(column.TA[s], column.TB[s]))
            : column.TA[s] + (column.TB[s] - column.TA[s]) * u;

    /// <summary>
    /// The pairing between the joined points: by arc length throughout is by arc length there (decision 3050).
    /// </summary>
    internal static LoftPairing Between(LoftPairing pairing) => pairing == LoftPairing.ArcLengthThroughout ? LoftPairing.ArcLength : pairing;

    // The section's parameter at the point p of its curve in a column: from a start, by Newton's method on the squared
    // distance, kept within the column's part of the piece
    private static double Matching(Piece piece, double ta, double tb, double start, Point3D p)
    {
        var (lo, hi) = (Math.Min(ta, tb), Math.Max(ta, tb));
        var t = start;
        for (int iteration = 0; iteration < 30; iteration++)
        {
            var d = piece.Curve.Derivatives(t, 2);
            var r = d.Point - p;
            var g = d.FirstDerivative.Dot(d.FirstDerivative) + r.Dot(d.SecondDerivative);
            if (!(g > 0))
                break;
            var step = r.Dot(d.FirstDerivative) / g;
            t = Math.Clamp(t - step, lo, hi);
            if (Math.Abs(step) <= 1e-15 * Math.Max(1, Math.Abs(t)))
                break;
        }
        return t;
    }

    // Samples across a face for the pairing's departure, the largest then refined by golden section between its neighbors:
    // the review found five a span understated the blob's 5.08% as 4.89%
    private const int PairingSamples = 64;

    /// <summary>
    /// How far the pairing within each face strays from the rule (decision 2712, as amended): at each ruling across the
    /// face (the same u on every section), the fraction of the face's width each section's point lies along its part, by
    /// arc length or parameter as asked; the departure is the largest difference between consecutive sections' fractions
    /// (the last and the first for a ring), at 65 rulings and refined about the largest. Lines are exact, and a pair of
    /// circular arcs within 1e-5. Returns the largest, the face and the pair's first section.
    /// </summary>
    private static (double Largest, int Face, int Section, double Scale) PairingDeparture(List<Section> sections, Column[] columns, LoftPairing pairing, bool closed)
    {
        (double Largest, int Face, int Section, double Scale) worst = (0, 0, 0, 0);
        for (int j = 0; j < columns.Length; j++)
        {
            var (most, s) = ColumnDeparture(sections, columns[j], pairing, closed);
            if (most > worst.Largest)
                worst = (most, j, s, PairingScale(columns[j], s));
        }
        return worst;
    }

    /// <summary>
    /// Section s's fraction of its part of a column at u across it, by arc length or parameter as asked: the section's
    /// parameter at its curve's point there, found by Newton's method from <see cref="Start"/>.
    /// </summary>
    private static double Fraction(List<Section> sections, Column column, int s, double u, LoftPairing pairing)
    {
        var piece = sections[s].Pieces[column.Piece[s]];
        var (ta, tb) = (column.TA[s], column.TB[s]);
        var (c0, c1) = (piece.CoordinateOf(ta, pairing), piece.CoordinateOf(tb, pairing));
        // A line's curve runs evenly in its length and parameter alike
        if (piece.Kind == PieceKind.Line || u <= 0 || u >= 1 || c1 == c0)
            return u;
        var t = Matching(piece, ta, tb, Start(column, s, u), column.Curves[s].PointAt(u));
        return (piece.CoordinateOf(t, pairing) - c0) / (c1 - c0);
    }

    /// <summary>
    /// What a pairing departure, a fraction of a face's width, rounds with (decision 98701): its sections' points' magnitude
    /// (their poles' along the column) over the face's width there, as a point found to rounding on a curve is off by that
    /// share of the width.
    /// </summary>
    private static double PairingScale(Column column, int s)
    {
        static double Of(Point3D p) => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)));
        var curve = column.Curves[s];
        double most = curve.Poles.Max(h => h.W != 0 ? Of(h.Point) : 0);
        foreach (var other in column.Curves)
            most = Math.Max(most, other.Poles.Max(h => h.W != 0 ? Of(h.Point) : 0));
        double width = curve.PointAt(1).DistanceTo(curve.PointAt(0));
        return width > 0 ? most / width : most;
    }

    /// <summary>One column's departure (see <see cref="PairingDeparture"/>): the largest, and the pair's first section.</summary>
    private static (double Largest, int Section) ColumnDeparture(List<Section> sections, Column column, LoftPairing pairing, bool closed)
    {
        var k = sections.Count;
        (double Largest, int Section) worst = (0, 0);
        var even = Enumerable.Range(0, k).Select(s => sections[s].Pieces[column.Piece[s]].Kind == PieceKind.Line).ToArray();
        for (int s = 0; s < (closed ? k : k - 1); s++)
        {
            var next = (s + 1) % k;
            if (even[s] && even[next])
                continue;
            double Apart(double u) => Math.Abs(Fraction(sections, column, s, u, pairing) - Fraction(sections, column, next, u, pairing));
            // Measured (decision 98702): at 64 even places, and on every span of the two sections' curves across the face
            // (their knots in u), each part at eight places or the degree plus two; every local largest above rounding's
            // level refined by Brent's method between its neighbors (the review found five a span understated the blob's
            // 5.08% as 4.89%)
            var (a, b) = (column.Curves[s], column.Curves[next]);
            double[] sites = [.. DenseMeasure.Sites(0, 1, a.Knots.Concat(b.Knots), Math.Max(8, Math.Max(a.Degree, b.Degree) + 2))
                .Concat(Enumerable.Range(1, PairingSamples - 1).Select(i => (double)i / PairingSamples)).Distinct().Order()];
            var (most, _) = DenseMeasure.LargestAt(Apart, sites, Figure.RoundingAllowance(0, PairingScale(column, s)));
            if (most > worst.Largest)
                worst = (most, s);
        }
        return worst;
    }

    // ---- The end conditions ----

    /// <summary>
    /// The derivative along the loft that an end asks of its section, in homogeneous form across each column: square to
    /// the section or along a direction, exactly (the derivative is the weights times a constant), or tangent to faces or
    /// leaning planes (a taper), fitted to their directions and refined until it follows them within the angular
    /// tolerance; for curvature to faces, the second derivative too, fitted and refined until it bends as they do.
    /// </summary>
    private static void Conditions(Section section, int s, int row, SectionCondition end, Column[] columns, Point3D[,] points, double length, FaceCache cache,
                                   Func<Point3D, Vector3D, double>? speed = null)
    {
        foreach (var column in columns)
        {
            if (column.Derivatives.Length == 0)
                column.Derivatives = new H4[]?[column.Curves.Length];
            if (end is SectionCondition.Curvature && column.SecondDerivatives.Length == 0)
                column.SecondDerivatives = new H4[]?[column.Curves.Length];
        }
        switch (end)
        {
            case SectionCondition.Perpendicular or SectionCondition.Along when !Tapered(end):
            {
                var d = end is SectionCondition.Along along ? along.Weight * length * along.Direction.Normalized()
                    : ((SectionCondition.Perpendicular)end).Weight * length * section.Normal;
                foreach (var column in columns)
                    column.Derivatives[s] = [.. column.Curves[s].Poles.Select(p => new H4(p.W * d.X, p.W * d.Y, p.W * d.Z, 0))];
                break;
            }
            case SectionCondition.Tangent or SectionCondition.Curvature or SectionCondition.Perpendicular:
            {
                // Tangent and Curvature leave along the faces given, a taper along the planes leaning off the section
                // (decision 3255), each a field across the columns built alike
                var weight = WeightOf(end)!.Value;
                var faces = end switch
                {
                    SectionCondition.Tangent t => t.Faces,
                    SectionCondition.Curvature c => c.Faces,
                    _ => default,
                };
                Leaving leaving = faces.IsDefault
                    ? Leaning(section, s == 0, ((SectionCondition.Perpendicular)end).Taper)
                    : Faced(section, faces, cache);
                var count = columns.Length;
                // An open section's first and last breakpoints have one face beside them (decision 3251)
                var open = section.Open;
                // At each breakpoint, made once: along the line both faces' tangent planes share where the section turns
                // a corner there, else square to the section in the face
                var atBreak = new Vector3D[open ? count + 1 : count];
                for (int j = 0; j < atBreak.Length; j++)
                {
                    var before = columns[open ? Math.Max(j - 1, 0) : (j + count - 1) % count];
                    var after = columns[open ? Math.Min(j, count - 1) : j];
                    var p = points[row, j];
                    var ((acrossAfter, normalAfter), _) = open && j == count
                        ? leaving(p, section.Pieces[before.Piece[s]].Tangent(before.TB[s]), null)
                        : leaving(p, section.Pieces[after.Piece[s]].Tangent(after.TA[s]), null);
                    var (acrossBefore, normalBefore) = open && j == 0
                        ? (acrossAfter, normalAfter)
                        : leaving(p, section.Pieces[before.Piece[s]].Tangent(before.TB[s]), null).Pick;
                    var shared = normalBefore.Cross(normalAfter);
                    Vector3D direction;
                    if (shared.Magnitude > 1e-6)
                    {
                        direction = shared.Normalized();
                        if (direction.Dot(section.Normal) < 0)
                            direction = -direction;
                    }
                    else
                        direction = (acrossAfter + acrossBefore).Normalized();
                    // Along a centerline, scaled to leave at the centerline's own pace there (decision 3236)
                    atBreak[j] = speed is null ? weight * length * direction : speed(p, direction) * direction;
                }
                // A curvature end's field is refined further, until the loft's normal turns along the section as the
                // faces' do (its twist, review 1 of L5)
                var twist = end is SectionCondition.Curvature ? Twisted(section, cache) : null;
                // A curvature end's columns split where the faces they carry on meet within them, so each span follows
                // one face (decision 3263)
                if (end is SectionCondition.Curvature)
                    foreach (var column in columns)
                        if (Joints(section, faces, column.Curves[s], cache) is { Count: > 0 } joints)
                            Inserted(column, joints, s, keepFirst: false);
                for (int j = 0; j < count; j++)
                    TangentField(section, s, weight, leaving, faces.IsDefault ? "tapered" : end is SectionCondition.Curvature ? "curvature" : "tangent", columns, j, atBreak[j], atBreak[open ? j + 1 : (j + 1) % count], length, twist, speed, InnerCorners(section, faces, columns[j].Curves[s], cache));
                // Its second derivative after, each column's first made afresh where the two together don't hold (decision
                // 3264)
                if (end is SectionCondition.Curvature curvature)
                    CurvatureFields(section, s, row, curvature, columns, points, cache,
                        j => TangentField(section, s, weight, leaving, "curvature", columns, j, atBreak[j], atBreak[open ? j + 1 : (j + 1) % count], length, twist, speed, InnerCorners(section, faces, columns[j].Curves[s], cache)));
                break;
            }
        }
    }

    /// <summary>
    /// The faces carried on across the section at p: the unit direction in a face's tangent plane square to the section's
    /// tangent, pointing the loft's way, and that face's normal there. The face is its run's (decision 3279,
    /// <see cref="RunsOf"/>): decided once for each stretch of the section, by the faces' edges along it.
    /// </summary>
    private static (Vector3D Across, Vector3D Normal) Across(Section section, ImmutableArray<Face> faces, Point3D p, Vector3D tangent, FaceCache cache) =>
        Across(section, faces, p, tangent, null, cache).Pick;

    /// <summary>
    /// As <see cref="Across(Section, ImmutableArray{Face}, Point3D, Vector3D, FaceCache)"/>: the face of the run p lies on
    /// (decision 3279), or, within the hold distance of its joint with the next run, <paramref name="hint"/> (the face
    /// found for the column's middle) where that is the next run's and holds p inside its own boundary, so a column's
    /// points at a joint are its own face's up to the joint itself.
    /// Where the run's face doesn't hold p (past its joint), the next run's. On a run where other faces lying the same way
    /// agreed with the one taken, each is compared with it again at p, and the loft refused where one disagrees.
    /// </summary>
    private static ((Vector3D Across, Vector3D Normal) Pick, Face Face) Across(Section section, ImmutableArray<Face> faces, Point3D p, Vector3D tangent, Face? hint, FaceCache cache)
    {
        var holds = 1e-6 * Math.Max(1, section.Size);
        cache.Given(faces);
        var runs = cache.Runs(section, faces);
        Face face;
        Stretch? run = null, beside = null;
        (Vector3D Normal, double Gap, (double U, double V)? Uv, double Beside)? hinted = null;
        bool Carries(Vector3D normal, double off, Vector3D across) =>
            off <= holds && across.Magnitude >= 1e-9 && Math.Abs(across.Normalized().Dot(section.Normal)) >= 1e-3;
        if (runs.Single is { } only)
            face = only;
        else
        {
            (run, beside) = runs.At(p, holds, tangent);
            face = run.Face;
            // The hint where it holds p inside its own boundary: points past it, within the hold distance of the joint,
            // are the next face's (so the G2 search splits a span at the joint itself, as before)
            if (hint is { } preferred && !SameFace(preferred, face) && beside is not null && SameFace(beside.Face, preferred)
                && FaceHeld(preferred, p, cache, holds) is { Beside: 0 } held && Carries(held.Normal, held.Gap, held.Normal.Cross(tangent)))
                (face, run, beside, hinted) = (preferred, beside, run, held);
        }
        var (n, gap, at, _) = hinted ?? FaceHeld(face, p, cache, holds);
        var a = n.Cross(tangent);
        if (!Carries(n, gap, a) && beside is not null && !SameFace(beside.Face, face))
        {
            var other = FaceHeld(beside.Face, p, cache, holds);
            var b = other.Normal.Cross(tangent);
            if (Carries(other.Normal, other.Gap, b))
                (face, run, beside, n, gap, at, a) = (beside.Face, beside, null, other.Normal, other.Gap, other.Uv, b);
        }
        if (!(gap <= holds))
            throw Refusal(ModelingDiagnostics.LoftFaceOffSection, string.Create(CultureInfo.InvariantCulture,
                $"Section {section.Index + 1} isn't on the faces it should be tangent to: at ({p.X:G6}, {p.Y:G6}, {p.Z:G6}) it is {gap:G3} mm from face {IndexOf(faces, face) + 1}, the one it carries on there{(gap <= 2 * holds ? string.Create(CultureInfo.InvariantCulture, $", within twice its tolerance ({holds:G3} mm) of it: the section lies at the tolerance's own edge from that face, where whether it is on the face is decided by rounding{(run is { Passed.Count: > 0 } ? $" (beside face{(run.Passed.Count > 1 ? "s" : "")} {string.Join(", ", run.Passed.Distinct().Select(k => k + 1))}, passed over there)" : "")}. Move the section onto the face's edge or clear of it, or give only the faces the loft carries on there") : "")}."),
                [("section", section.Index), ("distance", gap)], [section.Given, .. faces.Select(f => (Shape)f)]);
        if (!(a.Magnitude >= 1e-9 && Math.Abs(a.Normalized().Dot(section.Normal)) >= 1e-3))
            throw Refusal(ModelingDiagnostics.LoftFaceInSection,
                $"The faces section {section.Index + 1} should be tangent to carry on across it within its own plane, so the loft would leave it sideways.",
                [("section", section.Index)], [section.Given, .. faces.Select(f => (Shape)f)]);
        // Faces lying the same way along the run that agreed at its points, compared again here, away from its joints
        if (run is { Agreeing.Count: > 0 } && beside is null)
            foreach (var other in run.Agreeing)
            {
                var (angle, bending) = Differ(section, face, other, p, tangent, cache, holds);
                if (angle > AngularTolerance || section.Bending && bending > CurvatureTolerance)
                    throw Refusal(ModelingDiagnostics.LoftFacesDisagree, string.Create(CultureInfo.InvariantCulture,
                        $"At ({p.X:G6}, {p.Y:G6}, {p.Z:G6}) section {section.Index + 1} lies on faces given that disagree, past the end's tolerance (1e-7 rad{(section.Bending ? ", and 1e-6 in bending" : "")}): the loft carries on face {IndexOf(faces, face) + 1} there, and face {IndexOf(faces, other) + 1} is {angle:G3} rad off it{(section.Bending ? $" and bends {bending:G3} off it" : "")}, though they agreed elsewhere along the run. Give only the faces the loft carries on there, or pick one: Picks = [new FacePick(faces[{IndexOf(faces, face)}]) {{ At = new Point3D({p.X:R}, {p.Y:R}, {p.Z:R}) }}]."),
                        [("section", section.Index), ("x", p.X), ("y", p.Y), ("z", p.Z), ("face", IndexOf(faces, face)), ("angle", angle), ("bending", bending)],
                        [section.Given, (Shape)face, (Shape)other]);
            }
        a = a.Normalized();
        return ((a.Dot(section.Normal) < 0 ? -a : a, n), face);
    }

    /// <summary>The faces an end carries on at p of its section (decision 3279): its run's, the next run's where p lies
    /// within <paramref name="reach"/> of their joint, and those that agreed with it along the run.</summary>
    private static List<Face> Carried(Section section, ImmutableArray<Face> faces, Point3D p, double reach, FaceCache cache)
    {
        cache.Given(faces);
        var runs = cache.Runs(section, faces);
        if (runs.Single is { } only)
            return [only];
        var (run, beside) = runs.At(p, reach);
        var carried = new List<Face> { run.Face };
        if (beside is not null && !SameFace(beside.Face, run.Face))
            carried.Add(beside.Face);
        carried.AddRange(run.Agreeing);
        return carried;
    }

    /// <summary>Which way the loft leaves an end's section, said for a message.</summary>
    private static string Leaves(Section section)
    {
        // Plus nought, so no component reads -0
        var way = section.Side * section.Normal + new Vector3D(0, 0, 0);
        var next = section.Side > 0 ? $"section {section.Index + 2}" : section.Side < 0 ? $"section {section.Index}" : "the next section";
        return string.Create(CultureInfo.InvariantCulture, $"the loft leaves section {section.Index + 1} toward {next}, along ({way.X:G3}, {way.Y:G3}, {way.Z:G3}).");
    }

    private static int IndexOf(ImmutableArray<Face> faces, Face face)
    {
        for (int i = 0; i < faces.Length; i++)
            if (SameFace(faces[i], face))
                return i;
        return -1;
    }

    /// <summary>
    /// <see cref="FaceHeld"/>, leaving where the face was last asked about as it was: the questions asked only to compare
    /// faces don't move the next point's start (so a loft builds the same poles as without them).
    /// </summary>
    private static (Vector3D Normal, double Gap, (double U, double V)? Uv, double Beside) Quietly(Face face, Point3D p, FaceCache cache, double holds, bool resolve = true)
    {
        var had = cache.Last.TryGetValue(face, out var last);
        // From where these questions last found the face, where that was near p (their points bunch where faces meet)
        if (cache.Quiet.TryGetValue(face, out var quiet) && quiet.At.DistanceTo(p) <= 1e4 * holds)
            cache.Last[face] = quiet.Uv;
        var held = FaceHeld(face, p, cache, holds, resolve);
        if (cache.Last.TryGetValue(face, out var seed))
            cache.Seeds[face] = seed;
        if (held.Gap <= holds && cache.Last.TryGetValue(face, out var now))
            cache.Quiet[face] = (p, now);
        if (had)
            cache.Last[face] = last;
        else
            cache.Last.Remove(face);
        return held;
    }

    /// <summary>As <see cref="FormOf"/>, leaving where the face was last asked about as it was (<see cref="Quietly"/>).</summary>
    private static Form QuietForm(Face face, Point3D p, Section section, FaceCache cache)
    {
        var had = cache.Last.TryGetValue(face, out var last);
        var form = FormOf(face, p, section, cache);
        if (had)
            cache.Last[face] = last;
        else
            cache.Last.Remove(face);
        return form;
    }

    /// <summary>The face's second fundamental form at p from the parameters it was found at there (a plane's none), or
    /// found afresh (<see cref="QuietForm"/>) where they aren't known.</summary>
    private static Form FormAt(Face face, Point3D p, Vector3D normal, (double U, double V)? at, Section section, FaceCache cache)
    {
        var surface = cache.Surface(face);
        if (surface.TryGetPlane(out _))
            return new(normal, default, default, 0, 0, 0);
        if (at is not { } uv)
            return QuietForm(face, p, section, cache);
        var d = surface.Derivatives(uv.U, uv.V, 2);
        return new(normal, d.DerivativeU, d.DerivativeV, d.DerivativeUU.Dot(normal), d.DerivativeUV.Dot(normal), d.DerivativeVV.Dot(normal));
    }

    /// <summary>The nearest point of a boundary edge to p: its distance and the edge's parameter there (golden section on
    /// the curve over the nearest chord of its 65 points and their neighbors).</summary>
    private static (double Distance, double T) Nearest(Bounded.Side edge, Point3D p)
    {
        var (nearest, i) = (double.PositiveInfinity, 0);
        for (int k = 0; k + 1 < edge.Points.Length; k++)
            if (ToSegment(p, edge.Points[k], edge.Points[k + 1]) is var chord && chord < nearest)
                (nearest, i) = (chord, k);
        const double g = 0.6180339887498949;
        var (a, b) = (edge.Ts[Math.Max(0, i - 1)], edge.Ts[Math.Min(edge.Ts.Length - 1, i + 2)]);
        var (c, d) = (b - g * (b - a), a + g * (b - a));
        var (fc, fd) = (edge.Curve.Evaluate(c).DistanceTo(p), edge.Curve.Evaluate(d).DistanceTo(p));
        for (int step = 0; step < 60 && b - a > 1e-15 * Math.Max(1, Math.Abs(a)); step++)
            if (fc <= fd)
                (b, d, fd, c, fc) = (d, c, fc, d - g * (d - a), edge.Curve.Evaluate(d - g * (d - a)).DistanceTo(p));
            else
                (a, c, fc, d, fd) = (c, d, fd, c + g * (b - c), edge.Curve.Evaluate(c + g * (b - c)).DistanceTo(p));
        var t = (a + b) / 2;
        return (edge.Curve.Evaluate(t).DistanceTo(p), t);
    }

    /// <summary>
    /// Where each tangent face was last asked about, so the next point along the section is found from there by Newton's
    /// method rather than projected afresh (most of a tangent end's cost): one build's, never shared.
    /// </summary>
    private sealed class FaceCache
    {
        // Where earlier builds' Curvature proofs left pieces unresolved, to refine there, and whether this is the last try
        // (decision 3211)
        public ProofRefinement? Refine { get; init; }

        // Whether the proof reads each face's surface (ProofDecides)
        public Dictionary<Shape, bool> ProofRead { get; } = new(ShapeComparer.Same);

        // Whether the start's and the end's curvature searches were spared, the proof deciding them (decision 3217)
        public bool[] SearchSpared { get; } = new bool[2];

        public Dictionary<Shape, (double U, double V)> Last { get; } = new(ShapeComparer.Same);

        // Each Curvature end's largest move of its section onto its faces, by the end's section, and the point given that
        // moved most (decision 3221); none where nothing moved
        public Dictionary<int, (double Largest, Point3D At, double Scale)> Moved { get; } = [];

        // Where the questions asked only to compare faces (Quietly) last found each face holding a point, and the point
        public Dictionary<Shape, (Point3D At, (double U, double V) Uv)> Quiet { get; } = new(ShapeComparer.Same);

        // Where the questions asked quietly last found each face's foot, inside its boundary or not: the start for
        // PastBox's Newton steps
        public Dictionary<Shape, (double U, double V)> Seeds { get; } = new(ShapeComparer.Same);

        public Dictionary<Shape, BoundingBox> Boxes { get; } = new(ShapeComparer.Same);

        // Each face's surface, made once: making one builds its evaluator afresh
        private readonly Dictionary<Shape, FaceSurface> _surfaces = new(ShapeComparer.Same);

        /// <summary>What each face is, made by another cache (its surface, box, parameter bounds and knot structure: the same
        /// whoever made them), taken on; never where it last found a point (review 3's S1).</summary>
        public void Share(FaceCache other)
        {
            foreach (var (face, surface) in other._surfaces)
                _surfaces.TryAdd(face, surface);
            foreach (var (face, box) in other.Boxes)
                Boxes.TryAdd(face, box);
            foreach (var (face, bounds) in other._uvBounds)
                _uvBounds.TryAdd(face, bounds);
            foreach (var (face, patches) in other._patches)
                _patches.TryAdd(face, patches);
        }

        public FaceSurface Surface(Face face)
        {
            if (!_surfaces.TryGetValue(face, out var surface))
                _surfaces[face] = surface = face.ToSurface().ValueOrFailure();
            return surface;
        }

        // Each face's knot structure (decision 3272), found once
        private readonly Dictionary<Shape, Patches?> _patches = new(ShapeComparer.Same);

        // Each face's own parameter bounds, found once
        private readonly Dictionary<Shape, (Interval U, Interval V)> _uvBounds = new(ShapeComparer.Same);

        public (Interval U, Interval V) UvBounds(Face face)
        {
            if (!_uvBounds.TryGetValue(face, out var bounds))
                _uvBounds[face] = bounds = face.UVBounds().ValueOrFailure();
            return bounds;
        }

        public Patches? PatchesOf(Face face)
        {
            if (!_patches.TryGetValue(face, out var patches))
                _patches[face] = patches = face.TryGetSurface(out var surface) ? Patches.Of(surface) : null;
            return patches;
        }

        // The faces the ends were given, each list once: a face's boundary is asked about only where another could hold
        // the point too (review 9 of L5)
        // Every face of every list of two or more (review 10's M1: a list whose first and last faces another end had given
        // already was skipped, so its other faces never crowded a point), each list looked at once
        private readonly List<Face> _given = [];
        private readonly HashSet<Shape> _known = new(ShapeComparer.Same);
        private readonly HashSet<ImmutableArray<Face>> _lists = [];

        public void Given(ImmutableArray<Face> faces)
        {
            if (faces.Length < 2 || !_lists.Add(faces))
                return;
            foreach (var face in faces)
                if (_known.Add(face))
                    _given.Add(face);
        }

        // The faces passed over at each end's section as lying under the loft, each warned of once (decision 3275), and
        // those followed there, under the loft, where no face beyond held a point (review 11's S2)
        private readonly HashSet<(Section, Shape)> _under = [];
        private readonly HashSet<(Section, Shape)> _followed = [];

        public void FollowedUnder(Section section, ImmutableArray<Face> faces, Face face)
        {
            if (!_followed.Add((section, (Shape)face)))
                return;
            var index = IndexOf(faces, face);
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftFaceUnderLoft,
                    $"Section {section.Index + 1}'s end lies, at some of its points, only on face {index + 1} of those given, which runs on under the loft, on its own side of the section: {Leaves(section)} The loft continues that face there, over it. If it should carry on the part beyond the section, give that part's faces, or add a section that sets the loft's way.")
                .WithValue("section", section.Index).WithValue("face", index).WithShapes(section.Given, (Shape)face));
        }

        // Every face's boundary edges (not a seam's, used twice), for the side of a narrow face (review 11's S1)
        private readonly Dictionary<Shape, Bounded.Side[]> _rims = new(ShapeComparer.Same);

        public Bounded.Side[] Rim(Face face)
        {
            if (!_rims.TryGetValue(face, out var rim))
                _rims[face] = rim = Bounded.Sides(face);
            return rim;
        }

        // The faces taken alone at each end's section whose side couldn't be told (review 12's N2), each warned of once
        private readonly HashSet<(Section, Shape)> _untold = [];

        public void TakenUntold(Section section, ImmutableArray<Face> faces, Face face, Point3D p)
        {
            if (!_untold.Add((section, (Shape)face)))
                return;
            var index = IndexOf(faces, face);
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftFaceUnderLoft, string.Create(CultureInfo.InvariantCulture,
                    $"At ({p.X:G6}, {p.Y:G6}, {p.Z:G6}) section {section.Index + 1}'s end lies only on face {index + 1} of those given, whose side of the section can't be told there (its surface is singular, or no edge of it near the point runs along the section): the loft carries it on there, whether it lies beyond the section or under the loft. {Leaves(section)}"))
                .WithValue("section", section.Index).WithValue("face", index).WithShapes(section.Given, (Shape)face));
        }

        public void PassedUnder(Section section, ImmutableArray<Face> faces, Face face)
        {
            if (!_under.Add((section, (Shape)face)))
                return;
            var index = IndexOf(faces, face);
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftFaceUnderLoft,
                    $"Face {index + 1} of those given to section {section.Index + 1}'s end runs on under the loft, on its own side of the section, rather than across it, so it is passed over there: the loft carries on the faces beyond the section.")
                .WithValue("section", section.Index).WithValue("face", index).WithShapes(section.Given, (Shape)face));
        }

        // The faces passed over at each end's section as slivers, lying within its tolerance of it across their whole
        // width, and those followed there,
        // each warned of once (decision 3279)
        private readonly HashSet<(Section, Shape)> _slivers = [];
        private readonly HashSet<(Section, Shape)> _sliversFollowed = [];

        public void PassedSliver(Section section, ImmutableArray<Face> faces, Face face)
        {
            if (!_slivers.Add((section, (Shape)face)))
                return;
            var index = IndexOf(faces, face);
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftFaceSliver, string.Create(CultureInfo.InvariantCulture,
                    $"Face {index + 1} of those given to section {section.Index + 1}'s end lies within the section's tolerance ({1e-6 * Math.Max(1, section.Size):G3} mm) of it across its whole width (its edges either side of the section both within the tolerance, so it is at most twice that wide) along some of it: it is taken as part of the section there and passed over, and the loft carries on the face beyond it."))
                .WithValue("section", section.Index).WithValue("face", index).WithShapes(section.Given, (Shape)face));
        }

        public void FollowedSliver(Section section, ImmutableArray<Face> faces, Face face)
        {
            if (!_sliversFollowed.Add((section, (Shape)face)))
                return;
            var index = IndexOf(faces, face);
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftFaceSliver, string.Create(CultureInfo.InvariantCulture,
                    $"Section {section.Index + 1}'s end lies, along some of it, only on face {index + 1} of those given, which lies within the section's tolerance ({1e-6 * Math.Max(1, section.Size):G3} mm) of it across its whole width (at most twice that wide), so which side of the section it lies can't be told: the loft continues it there. {Leaves(section)}"))
                .WithValue("section", section.Index).WithValue("face", index).WithShapes(section.Given, (Shape)face));
        }

        // Each end's runs, by its section (each loop's) and faces, decided once (decision 3279)
        private readonly Dictionary<(Section, ImmutableArray<Face>), EndRuns> _runs = [];

        public EndRuns Runs(Section section, ImmutableArray<Face> faces)
        {
            if (!_runs.TryGetValue((section, faces), out var runs))
                _runs[(section, faces)] = runs = RunsOf(section, faces, this);
            return runs;
        }

        // Each end's picks, by the end's section (review 13's M1: by its faces they were shared between two ends given one
        // list, so one end's picks overwrote the other's), each with its face's place among the faces, its own place
        // among the picks, and whether it was placed on a run
        private readonly Dictionary<int, List<Picking>> _picks = [];

        /// <summary>An end's pick as it is placed: its face's place among the end's faces, its own place among the end's
        /// picks, whether a run took it, and the pick that settled each run its face holds where it took none.</summary>
        public sealed class Picking(FacePick pick, int index, int place)
        {
            public FacePick Pick { get; } = pick;
            public int Index { get; } = index;
            public int Place { get; } = place;
            public bool Used { get; set; }
            public Picking? Overruled { get; set; }
        }

        /// <summary>An end's picks, each checked to name one of its faces (decision 3279).</summary>
        public void Picked(int s, SectionCondition end, Shape given)
        {
            var (faces, picks) = end switch
            {
                SectionCondition.Tangent t => (t.Faces, t.Picks),
                SectionCondition.Curvature c => (c.Faces, c.Picks),
                _ => (default, default),
            };
            if (faces.IsDefault || picks.IsDefaultOrEmpty)
                return;
            var list = new List<Picking>();
            foreach (var pick in picks)
            {
                var index = IndexOf(faces, pick.Face);
                if (index < 0)
                    throw Refusal(ModelingDiagnostics.LoftOptionsConflict,
                        $"Section {s + 1}'s end picks a face that isn't among the faces it is given: a pick chooses between those faces.",
                        [("section", s)], [given, (Shape)pick.Face]);
                list.Add(new(pick, index, list.Count));
            }
            _picks[s] = list;
        }

        /// <summary>The picks of the end at section <paramref name="s"/>.</summary>
        public List<Picking> PicksOf(int s) => _picks.TryGetValue(s, out var picks) ? picks : [];

        /// <summary>Refused where a pick of the end was placed on no run of its section: its face holds none of it, its
        /// point lies off the section, or each run its face holds was settled by another pick.</summary>
        public void Unpicked(int s, SectionCondition end, Shape given)
        {
            foreach (var picking in PicksOf(s))
            {
                if (picking.Used)
                    continue;
                var (pick, index) = (picking.Pick, picking.Index);
                if (picking.Overruled is { } other)
                    throw Refusal(ModelingDiagnostics.LoftOptionsConflict, string.Create(CultureInfo.InvariantCulture,
                            $"Pick {picking.Place + 1} of section {s + 1}'s end, of face {index + 1} of those given, applies wherever that face holds the section, but each run of the section it holds is settled by another pick (pick {other.Place + 1}, of face {other.Index + 1}{(other.Pick.At is { } o ? $" at ({o.X:G6}, {o.Y:G6}, {o.Z:G6})" : "")}), so it would be ignored: give each face's pick a point on its own run, or only one of them."),
                        [("section", s), ("face", index), ("pick", picking.Place), ("other", other.Place)], [given, (Shape)pick.Face, (Shape)other.Pick.Face]);
                throw Refusal(ModelingDiagnostics.LoftFaceOffSection, pick.At is { } at
                        ? string.Create(CultureInfo.InvariantCulture, $"Face {index + 1} of those given to section {s + 1}'s end is picked at ({at.X:G6}, {at.Y:G6}, {at.Z:G6}), which isn't on the section (within a thousandth of its size).")
                        : $"Face {index + 1} of those given to section {s + 1}'s end is picked, but holds none of the section.",
                    [("section", s), ("face", index), ("pick", picking.Place)], [given, (Shape)pick.Face]);
            }
        }

        /// <summary>How far p lies outside the face's box (nought inside it).</summary>
        public double Outside(Face face, Point3D p)
        {
            if (!Boxes.TryGetValue(face, out var box))
                Boxes[face] = box = Kerf.Measurement.MeasureOperations.Bounds(((Shape)face), optimal: false).ValueOrFailure();
            var (lo, hi) = (box.Minimum, box.Maximum);
            return new Vector3D(Math.Max(0, Math.Max(lo.X - p.X, p.X - hi.X)), Math.Max(0, Math.Max(lo.Y - p.Y, p.Y - hi.Y)), Math.Max(0, Math.Max(lo.Z - p.Z, p.Z - hi.Z))).Magnitude;
        }

        // Each face's boundary edges with their boxes (their points', widened by their sagitta), for matching the section
        private readonly Dictionary<Shape, (Bounded.Side Side, Point3D Lo, Point3D Hi)[]> _boxedRims = new(ShapeComparer.Same);

        /// <summary>
        /// The face's boundary edges running along the section (their tangent within 26° of t) within
        /// <paramref name="reach"/> of p: each, how far, and its parameter at the point nearest p.
        /// </summary>
        public List<(Bounded.Side Side, double Distance, double T)> Along(Face face, Point3D p, Vector3D t, double reach)
        {
            if (!_boxedRims.TryGetValue(face, out var rims))
                _boxedRims[face] = rims = [.. Rim(face).Select(side =>
                {
                    var (lo, hi) = (side.Points[0], side.Points[0]);
                    foreach (var q in side.Points)
                        (lo, hi) = (new Point3D(Math.Min(lo.X, q.X), Math.Min(lo.Y, q.Y), Math.Min(lo.Z, q.Z)), new Point3D(Math.Max(hi.X, q.X), Math.Max(hi.Y, q.Y), Math.Max(hi.Z, q.Z)));
                    var w = side.Sagitta;
                    return (side, new Point3D(lo.X - w, lo.Y - w, lo.Z - w), new Point3D(hi.X + w, hi.Y + w, hi.Z + w));
                })];
            var found = new List<(Bounded.Side, double, double)>();
            var along = t.Normalized();
            foreach (var (side, lo, hi) in rims)
            {
                if (p.X < lo.X - reach || p.X > hi.X + reach || p.Y < lo.Y - reach || p.Y > hi.Y + reach || p.Z < lo.Z - reach || p.Z > hi.Z + reach)
                    continue;
                var (distance, at) = Nearest(side, p);
                if (!(distance <= reach))
                    continue;
                var walked = side.Curve.Tangent(at);
                if (!(walked.Magnitude > 0) || Math.Abs(walked.Normalized().Dot(along)) < 0.9)
                    continue;
                // Beside the edge, not past its end: p's nearest point on it is its foot, square to it (within a
                // thousandth of the reach), not its end
                if (Math.Abs((p - side.Curve.Evaluate(at)).Dot(walked.Normalized())) > 1e-3 * reach)
                    continue;
                found.Add((side, distance, at));
            }
            return found;
        }

        // Each face's boundary edges' curves on its surface, found once (null where an edge has none)
        private readonly Dictionary<(Shape, Bounded.Side), (Curve2D Curve, double A, double B, double Ta, double Tb)?> _onFace = [];

        /// <summary>The face's parameters at its boundary edge's parameter t: on the edge's curve on the face (its
        /// parameter taken across in proportion), else p's foot, found quietly; a plane's anywhere.</summary>
        public (double U, double V)? OnEdge(Face face, Bounded.Side side, double t)
        {
            if (Surface(face).TryGetPlane(out _))
                return (0, 0);
            if (!_onFace.TryGetValue(((Shape)face, side), out var on))
            {
                on = null;
                if (side.Curve.Edge.CurveOnFace(face).TryGetValue(out var pc) && pc is { } curve && curve.Range.Length > 0 && side.Curve.Range.Length > 0)
                    on = (curve.Curve, curve.Range.Minimum, curve.Range.Maximum, side.Curve.Range.Minimum, side.Curve.Range.Maximum);
                _onFace[((Shape)face, side)] = on;
            }
            if (on is { } c)
            {
                var uv = c.Curve.Evaluate(c.A + (t - c.Ta) / (c.Tb - c.Ta) * (c.B - c.A));
                return (uv.X, uv.Y);
            }
            return Quietly(face, side.Curve.Evaluate(t), this, 1e-9 * Math.Max(1, side.Points[0].DistanceTo(side.Points[^1]))).Uv;
        }

        /// <summary>Whether another face given than <paramref name="face"/> has p in its box, within <paramref name="holds"/>.</summary>
        public bool Crowded(Face face, Point3D p, double holds)
        {
            foreach (var other in _given)
            {
                if (ShapeComparer.Same.Equals((Shape)other, (Shape)face))
                    continue;
                if (!Boxes.TryGetValue(other, out var box))
                    Boxes[other] = box = Kerf.Measurement.MeasureOperations.Bounds(((Shape)other), optimal: false).ValueOrFailure();
                var (lo, hi) = (box.Minimum, box.Maximum);
                var reach = Math.Max(holds, 1e-6 * Math.Max(1, hi.DistanceTo(lo)));
                if (p.X >= lo.X - reach && p.X <= hi.X + reach && p.Y >= lo.Y - reach && p.Y <= hi.Y + reach && p.Z >= lo.Z - reach && p.Z <= hi.Z + reach)
                    return true;
            }
            return false;
        }

        // Each face's boundary where its parameter box doesn't decide it: null where its one wire runs round the box
        private readonly Dictionary<Shape, Bounded?> _bounded = new(ShapeComparer.Same);

        public Bounded? Boundary(Face face)
        {
            if (!_bounded.TryGetValue(face, out var bounded))
                _bounded[face] = bounded = Bounded.Of(face, UvBounds(face), Surface(face));
            return bounded;
        }

        // Each face's surface's periods (0 where it has none), found once
        private readonly Dictionary<Shape, (double U, double V)> _periods = new(ShapeComparer.Same);

        /// <summary>The parameters brought into the face's box by whole periods of its surface, where they can be.</summary>
        public (double U, double V) Wrapped(Face face, (double U, double V) uv)
        {
            if (!_periods.TryGetValue(face, out var period))
                _periods[face] = period = face.TryGetSurface(out var surface) && surface is not null
                    ? (surface.IsUPeriodic ? surface.UPeriod : 0, surface.IsVPeriodic ? surface.VPeriod : 0) : (0, 0);
            if (period is (0, 0))
                return uv;
            var (ub, vb) = UvBounds(face);
            static double Into(double x, Interval range, double period)
            {
                if (!(period > 0) || x >= range.Minimum && x <= range.Maximum)
                    return x;
                var shifted = x + period * Math.Round(((range.Minimum + range.Maximum) / 2 - x) / period);
                return shifted >= range.Minimum - 1e-9 * period && shifted <= range.Maximum + 1e-9 * period ? shifted : x;
            }
            return (Into(uv.U, ub, period.U), Into(uv.V, vb, period.V));
        }
    }

    /// <summary>
    /// A face bounded otherwise than by its parameter box (a notch, a hole, a trimmed edge): its classifier by parameters,
    /// within the hold distance carried into them, and its edges as polylines of 65 points, for how far a point past them
    /// is (review 9 of L5).
    /// </summary>
    private sealed record Bounded(FaceParameterClassifier Classifier, Bounded.Side[] Edges)
    {
        /// <summary>A boundary edge's curve, its parameters at 65 even points and the points there, how far its chords
        /// may stray from it, and whether the face walks it backwards.</summary>
        public sealed record Side(EdgeCurve Curve, double[] Ts, Point3D[] Points, double Sagitta, bool Reversed);

        public static Bounded? Of(Face face, (Interval U, Interval V) box, FaceSurface surface)
        {
            var wires = face.SubShapes<Wire>().Count();
            var edges = face.SubShapes<Edge>();
            var natural = wires == 1;
            foreach (var edge in edges)
            {
                if (!natural)
                    break;
                if (!edge.CurveOnFace(face).TryGetValue(out var on) || on is not { } pcurve)
                {
                    natural = false;
                    break;
                }
                // Every point of it on one side of the box
                var sides = 0b1111;
                for (int k = 0; k <= 4; k++)
                {
                    var uv = pcurve.Curve.Evaluate(pcurve.Range.Minimum + pcurve.Range.Length * k / 4);
                    var (eu, ev) = (1e-9 * Math.Max(1, box.U.Length), 1e-9 * Math.Max(1, box.V.Length));
                    sides &= (Math.Abs(uv.X - box.U.Minimum) <= eu ? 1 : 0) | (Math.Abs(uv.X - box.U.Maximum) <= eu ? 2 : 0)
                             | (Math.Abs(uv.Y - box.V.Minimum) <= ev ? 4 : 0) | (Math.Abs(uv.Y - box.V.Maximum) <= ev ? 8 : 0);
                }
                natural = sides != 0;
            }
            if (natural)
                return null;
            // The hold distance in the parameters: over the surface's fastest speed at the box's middle and corners
            var fastest = 0.0;
            foreach (var (fu, fv) in new[] { (0.5, 0.5), (0, 0), (1, 0), (0, 1), (1, 1) })
            {
                var d = surface.Derivatives(box.U.Minimum + fu * box.U.Length, box.V.Minimum + fv * box.V.Length, 1);
                fastest = Math.Max(fastest, Math.Max(d.DerivativeU.Magnitude, d.DerivativeV.Magnitude));
            }
            var size = Kerf.Measurement.MeasureOperations.Bounds(((Shape)face), optimal: false).ValueOrFailure() is var b ? b.Maximum.DistanceTo(b.Minimum) : 1;
            var tolerance = 1e-6 * Math.Max(1, size) / Math.Max(fastest, double.Epsilon);
            return new(face.ParameterClassifier(tolerance), Sides(face));
        }

        /// <summary>The face's boundary edges, each as a <see cref="Side"/>: every edge but a degenerate one and a seam.</summary>
        public static Side[] Sides(Face face)
        {
            const int points = 64;
            var edges = face.SubShapes<Edge>();
            var bounds = new List<Side>();
            // A seam is an edge the face uses twice. One used once that has two curves on the surface (a boundary lying on
            // the seam's line: a half torus's outer equator, as a Boolean or a fillet leaves it) bounds the face like any
            // other (review 10's S2)
            var times = new Dictionary<Shape, int>(ShapeComparer.Same);
            foreach (var e in edges)
                times[e] = times.GetValueOrDefault(e) + 1;
            foreach (var e in edges)
            {
                // A seam isn't a boundary; a degenerate edge has no curve
                if (e.IsDegenerate || times[e] >= 2 && e.IsSeam(face))
                    continue;
                var curve = e.ToCurve();
                var range = curve.Range;
                var ts = Enumerable.Range(0, points + 1).Select(k => range.Minimum + range.Length * k / points).ToArray();
                var at = ts.Select(curve.Evaluate).ToArray();
                var sagitta = 0.0;
                for (int k = 0; k < points; k++)
                    sagitta = Math.Max(sagitta, ToSegment(curve.Evaluate((ts[k] + ts[k + 1]) / 2), at[k], at[k + 1]));
                bounds.Add(new(curve, ts, at, 1.5 * sagitta, e.Orientation == Orientation.Reversed));
            }
            return [.. bounds];
        }
    }

    /// <summary>
    /// A face's normal at p, how far p is from it, and the face's parameters there: a plane's at once (its distance from
    /// the plane; no parameters), any other's by Newton's method from where the face was last asked, kept within the
    /// face's parameters, else by projecting onto the face. A point outside the face's box by more than
    /// <paramref name="holds"/> (the distance within which the caller takes the face to hold it) and the box's own
    /// tolerance is that far at least, answered with no normal and no parameters; so is one beside the face, its foot
    /// past the face's boundary (<see cref="FaceHeld"/>).
    /// </summary>
    private static (Vector3D Normal, double Gap, (double U, double V)? Uv) FaceNormal(Face face, Point3D p, FaceCache cache, double holds)
    {
        var (normal, gap, uv, _) = FaceHeld(face, p, cache, holds);
        return (normal, gap, uv);
    }

    /// <summary>
    /// As <see cref="FaceNormal"/>, and how far p's foot lies past the face's boundary (nought where the face holds it
    /// inside, or on its boundary): the gap is at least that. A plane, a cylinder, a cone and any other surface reach past
    /// the face on them, so a point of a neighboring face along the section is held by the face only within its boundary
    /// (review 9 of L5: a plane held every point of its plane, so took over the bending face between it and the next).
    /// </summary>
    /// <remarks>With <paramref name="resolve"/> false, a face whose boundary would have to be classified to say (one bounded
    /// otherwise than by its parameter box, another face near) answers its gap from its surface and NaN beside, for the
    /// caller to ask again only where the face could be the one taken: classifying is most of the cost here.</remarks>
    private static (Vector3D Normal, double Gap, (double U, double V)? Uv, double Beside) FaceHeld(Face face, Point3D p, FaceCache cache, double holds, bool resolve = true)
    {
        var surface = cache.Surface(face);
        // A point outside the face's box is that far from it at least: no projection asked. Never for a point the caller
        // would take the face to hold, whose normal is wanted (review 1 of L5); a plane's too (review 9)
        if (!cache.Boxes.TryGetValue(face, out var box))
            cache.Boxes[face] = box = Kerf.Measurement.MeasureOperations.Bounds(((Shape)face), optimal: false).ValueOrFailure();
        var (lo, hi) = (box.Minimum, box.Maximum);
        var outside = new Vector3D(Math.Max(0, Math.Max(lo.X - p.X, p.X - hi.X)), Math.Max(0, Math.Max(lo.Y - p.Y, p.Y - hi.Y)), Math.Max(0, Math.Max(lo.Z - p.Z, p.Z - hi.Z))).Magnitude;
        if (outside > Math.Max(holds, 1e-6 * Math.Max(1, hi.DistanceTo(lo))))
            return (new Vector3D(0, 0, 1), outside, null, outside);
        if (surface.TryGetPlane(out var plane))
        {
            var d = plane.Axis.Direction;
            var n = new Vector3D(d.X, d.Y, d.Z);
            var o = p - plane.Origin;
            var (x, y) = (plane.XAxis.Direction, plane.YAxis.Direction);
            var beside = Beside(face, surface, (o.Dot(new Vector3D(x.X, x.Y, x.Z)), o.Dot(new Vector3D(y.X, y.Y, y.Z))), p, cache, holds, resolve);
            return (n, double.IsNaN(beside) ? Math.Abs(o.Dot(n)) : Math.Max(Math.Abs(o.Dot(n)), beside), null, beside);
        }
            if (cache.Last.TryGetValue(face, out var start))
        {
            var (u, v) = start;
            var (ub, vb) = cache.UvBounds(face);
            var settled = false;
            for (int iteration = 0; iteration < 12; iteration++)
            {
                var d = surface.Derivatives(u, v, 1);
                var r = p - d.Point;
                var (a, b, c) = (d.DerivativeU.Dot(d.DerivativeU), d.DerivativeU.Dot(d.DerivativeV), d.DerivativeV.Dot(d.DerivativeV));
                var det = a * c - b * b;
                if (!(Math.Abs(det) > 0))
                    break;
                var (ru, rv) = (d.DerivativeU.Dot(r), d.DerivativeV.Dot(r));
                var (du, dv) = ((c * ru - b * rv) / det, (a * rv - b * ru) / det);
                (u, v) = (u + du, v + dv);
                if (Math.Abs(du) <= 1e-14 * Math.Max(1, ub.Length) && Math.Abs(dv) <= 1e-14 * Math.Max(1, vb.Length))
                {
                    settled = true;
                    break;
                }
            }
            var slack = 1e-9;
            var at = surface.Derivatives(u, v, 1);
            var gap = at.Point.DistanceTo(p);
            // Steps that didn't settle and leave p past the hold are polished on (decision 3217): far from the origin the
            // gap allowed, 1e-9 of p's distance from it, passes the hold (1e-5 at 1e4 out), and on a face whose parameter
            // runs very unevenly 12 steps from the last foot stopped 3.2e-6 off a point 4e-7 from the face (a degree-9
            // bunched Bézier at 1e-3, 1e4 out), refusing the section as off its face. The polished foot is taken only
            // where it holds p and the face is regular there; else the steps' foot stands, as before
            if (u >= ub.Minimum - slack * ub.Length && u <= ub.Maximum + slack * ub.Length && v >= vb.Minimum - slack * vb.Length && v <= vb.Maximum + slack * vb.Length
                && gap <= 1e-9 * Math.Max(1, p.DistanceTo(new Point3D(0, 0, 0))))
            {
                if (!settled && !(gap <= holds) && Polished(surface, p, (u, v), (ub, vb)) is { } better && better.Gap <= holds)
                    (u, v, gap) = (better.U, better.V, better.Gap);
                cache.Last[face] = (u, v);
                var normal = surface.Normal(u, v);
                var beside = Beside(face, surface, (u, v), p, cache, holds, resolve);
                return (new Vector3D(normal.X, normal.Y, normal.Z), double.IsNaN(beside) ? gap : Math.Max(gap, beside), beside > holds ? null : (u, v), beside);
            }
        }
        var (uv, projected) = face.ParametersOf(p);
        var (pu, pv) = cache.Wrapped(face, (uv.X, uv.Y));
        // Where the projection leaves p further than the hold, its foot polished by Newton's method kept within the face's
        // parameters (decision 3217): on a face whose parameter runs very unevenly (a degree-9 bunched Bézier at 1e-3, a
        // section 4e-7 off it) the projection stopped 3.2e-6 off a point 4e-7 from the face, and the 12 free steps above,
        // from a foot far along, overshoot the box. The gap taken is a distance to a point of the face's surface either
        // way, so never less than the true one. Taken only where it brings p within the hold and the surface is regular
        // there (a rational face far out was polished onto its singular edge, whose normal is undefined: the projection's
        // refusal stands then, as before)
        if (!(projected <= holds) && Polished(surface, p, (pu, pv), cache.UvBounds(face)) is { } polished && polished.Gap <= holds)
            (pu, pv, projected) = (polished.U, polished.V, polished.Gap);
        cache.Last[face] = (pu, pv);
        var found = surface.Normal(pu, pv);
        var off = Beside(face, surface, (pu, pv), p, cache, holds, resolve);
        return (new Vector3D(found.X, found.Y, found.Z), double.IsNaN(off) ? projected : Math.Max(projected, off), off > holds ? null : (pu, pv), off);
    }

    /// <summary>
    /// p's foot on <paramref name="surface"/> from <paramref name="start"/> by Newton's method, each step kept within the
    /// face's parameters (<paramref name="bounds"/>), at most 60 steps (decision 3217): where a free step overshoots the
    /// box on a face whose parameter runs very unevenly, the clamped one comes back from its edge. The foot's parameters
    /// and p's distance from the surface's point there; null where a step can't be taken at the start, or the surface
    /// isn't regular where it ends.
    /// </summary>
    private static (double U, double V, double Gap)? Polished(FaceSurface surface, Point3D p, (double U, double V) start, (Interval U, Interval V) bounds)
    {
        var (ub, vb) = bounds;
        var (u, v) = (Math.Clamp(start.U, ub.Minimum, ub.Maximum), Math.Clamp(start.V, vb.Minimum, vb.Maximum));
        for (int iteration = 0; iteration < 60; iteration++)
        {
            var d = surface.Derivatives(u, v, 1);
            var r = p - d.Point;
            var (a, b, c) = (d.DerivativeU.Dot(d.DerivativeU), d.DerivativeU.Dot(d.DerivativeV), d.DerivativeV.Dot(d.DerivativeV));
            var det = a * c - b * b;
            if (!(Math.Abs(det) > 0))
            {
                if (iteration == 0)
                    return null;
                break;
            }
            var (ru, rv) = (d.DerivativeU.Dot(r), d.DerivativeV.Dot(r));
            var (nu, nv) = (Math.Clamp(u + (c * ru - b * rv) / det, ub.Minimum, ub.Maximum), Math.Clamp(v + (a * rv - b * ru) / det, vb.Minimum, vb.Maximum));
            var (du, dv) = (nu - u, nv - v);
            (u, v) = (nu, nv);
            if (Math.Abs(du) <= 1e-14 * Math.Max(1, ub.Length) && Math.Abs(dv) <= 1e-14 * Math.Max(1, vb.Length))
                break;
        }
        var gap = surface.Evaluate(u, v).DistanceTo(p);
        return double.IsFinite(gap) && Regular(surface, u, v) ? (u, v, gap) : null;
    }

    // Whether the surface is regular at (u, v): its tangents' cross product clear of their rounding (decision 3217)
    private static bool Regular(FaceSurface surface, double u, double v)
    {
        var d = surface.Derivatives(u, v, 1);
        var (su, sv) = (d.DerivativeU, d.DerivativeV);
        return su.Cross(sv).Magnitude > 1e-9 * su.Magnitude * sv.Magnitude;
    }

    /// <summary>
    /// How far the point of <paramref name="face"/>'s surface at <paramref name="uv"/>, the foot of p, lies past the face's
    /// boundary, as the distance from p to the face there: nought inside the face or on its boundary. Past the face's
    /// parameter box, the distance from p to the surface's point at the nearest parameters in the box (the face's own
    /// nearest, where its one wire runs round that box); inside the box of a face bounded otherwise (a notch, a hole, a
    /// trimmed edge), classified against the face's wires, the distance from p to its boundary where it lies outside.
    /// Only asked where another face of the end could hold p too: alone, a face is the one taken anyway.
    /// </summary>
    private static double Beside(Face face, FaceSurface surface, (double U, double V) uv, Point3D p, FaceCache cache, double holds, bool resolve = true)
    {
        var (ub, vb) = cache.UvBounds(face);
        var (u, v) = uv;
        const double slack = 1e-9;
        var (cu, cv) = (Math.Clamp(u, ub.Minimum, ub.Maximum), Math.Clamp(v, vb.Minimum, vb.Maximum));
        if (Math.Abs(u - cu) > slack * Math.Max(1, ub.Length) || Math.Abs(v - cv) > slack * Math.Max(1, vb.Length))
            return p.DistanceTo(surface.Evaluate(cu, cv));
        if (cache.Boundary(face) is not { } boundary || !cache.Crowded(face, p, holds))
            return 0;
        if (!resolve)
            return double.NaN;
        if (!boundary.Classifier.Classify(new Point2D(u, v)).TryGetValue(out var where) || where == Containment.In)
            return 0;
        // On its boundary or outside it by the classifier, whose polygons cut the boundary's curves short and whose
        // tolerance in the parameters is only near the hold distance: the boundary's nearest point found on its curves,
        // and which side of it p lies, by the direction into the face there (its normal across the edge's tangent as the
        // face walks it); a point on the boundary is beside it by that distance, so a face holding it inside is preferred
        var nearest = double.PositiveInfinity;
        foreach (var e in boundary.Edges)
            for (int i = 0; i + 1 < e.Points.Length; i++)
                nearest = Math.Min(nearest, ToSegment(p, e.Points[i], e.Points[i + 1]));
        var (best, inward, foot) = (double.PositiveInfinity, new Vector3D(0, 0, 0), p);
        foreach (var e in boundary.Edges)
            for (int i = 0; i + 1 < e.Points.Length; i++)
            {
                if (ToSegment(p, e.Points[i], e.Points[i + 1]) > nearest + 2 * e.Sagitta)
                    continue;
                // Golden section on the curve over the segment and its neighbors
                const double g = 0.6180339887498949;
                var (a, b) = (e.Ts[Math.Max(0, i - 1)], e.Ts[Math.Min(e.Ts.Length - 1, i + 2)]);
                var (c, d) = (b - g * (b - a), a + g * (b - a));
                var (fc, fd) = (e.Curve.Evaluate(c).DistanceTo(p), e.Curve.Evaluate(d).DistanceTo(p));
                for (int step = 0; step < 60 && b - a > 1e-15 * Math.Max(1, Math.Abs(a)); step++)
                    if (fc <= fd)
                        (b, d, fd, c, fc) = (d, c, fc, d - g * (d - a), e.Curve.Evaluate(d - g * (d - a)).DistanceTo(p));
                    else
                        (a, c, fc, d, fd) = (c, d, fd, c + g * (b - c), e.Curve.Evaluate(c + g * (b - c)).DistanceTo(p));
                var t = (a + b) / 2;
                var q = e.Curve.Evaluate(t);
                if (q.DistanceTo(p) < best)
                {
                    var tangent = e.Curve.Tangent(t);
                    var n = surface.Normal(u, v);
                    (best, inward, foot) = (q.DistanceTo(p), new Vector3D(n.X, n.Y, n.Z).Cross(e.Reversed ? -tangent : tangent), q);
                }
            }
        if (!double.IsFinite(best))
            return Math.Max(nearest, 2 * holds);
        // On the boundary, within a thousandth of the hold distance (where faces meet, each holds the point as its own); or
        // inside after all (between a polygon's chord and its curve, so from the curve's nearest point straight into the
        // face, not along it as past an edge's end): held
        return best <= 1e-3 * holds || inward.Magnitude > 0 && (p - foot).Dot(inward.Normalized()) >= 0.5 * best ? 0 : best;
    }

    private static double ToSegment(Point3D p, Point3D a, Point3D b)
    {
        var ab = b - a;
        var length2 = ab.Dot(ab);
        var t = length2 > 0 ? Math.Clamp((p - a).Dot(ab) / length2, 0, 1) : 0;
        return p.DistanceTo(a + ab * t);
    }

    /// <summary>
    /// A tangent end's derivative across column j: interpolated at the column's Greville points, the direction in each
    /// point's face square to the section blended smoothly to the breakpoints' own at the ends, times the section's
    /// weight function (S_v = A_v / w where w_v = 0). Knots are inserted in every section's curve of the column (exact)
    /// until the derivative lies within the angular tolerance of the faces' tangent planes at four points of each span;
    /// with <paramref name="twist"/> (a curvature end), until the loft's twist against the faces' is within the curvature
    /// tolerance there too, refused once refining it stalls (<see cref="Stalls"/>).
    /// </summary>
    private static void TangentField(Section section, int s, double weight, Leaving leaving, string what, Column[] columns, int j, Vector3D start, Vector3D finish, double length, Twisting? twist = null,
                                     Func<Point3D, Vector3D, double>? speed = null, List<double>? corners = null)
    {
        var column = columns[j];
        var (twisted, stalled) = (double.PositiveInfinity, 0);
        for (int round = 0; ; round++)
        {
            var curve = column.Curves[s];
            var basis = curve.Basis;
            // The directions square to the section in its faces at the column's ends, which the blend below replaces
            // by the breakpoints' own
            var scale = weight * length;
            // Along a centerline the breakpoints' directions are at its pace, so their directions only are blended
            var (a0, a1) = speed is null ? (start / scale, finish / scale) : (start.Normalized(), finish.Normalized());
            var hint = leaving(curve.PointAt(0.5), curve.TangentAt(0.5), null).Face;
            var q0 = leaving(curve.PointAt(0), curve.TangentAt(0), hint).Pick.Across;
            var q1 = leaving(curve.PointAt(1), curve.TangentAt(1), hint).Pick.Across;
            // The asked direction at u, and the face's normal there: square to the section in the face, blended to the
            // breakpoints' directions at the ends (Hermite's h00 and h01), then kept in the face's tangent plane
            (Vector3D Direction, Vector3D Normal, Face? Face) Asked(double u)
            {
                var ((across, normal), face) = leaving(curve.PointAt(u), curve.TangentAt(u), hint);
                var (h0, h1) = (2 * u * u * u - 3 * u * u + 1, -2 * u * u * u + 3 * u * u);
                var blended = across + h0 * (a0 - q0) + h1 * (a1 - q1);
                blended -= normal * (blended.Dot(normal) / normal.Dot(normal));
                // Not made unit: on a plane the blend is then a cubic, which the face takes exactly; it is within a few
                // per cent of unit, so the weight still means the loft's speed there
                return (blended, normal, face);
            }
            var greville = basis.Greville();
            var n = greville.Length;
            var system = greville.Select(u => basis.Row(u, 0)).ToArray();
            var lu = LoftLu.Of(system) ?? throw Refusal(ModelingDiagnostics.LoftInexact, $"A {what} end's direction couldn't be interpolated.", [], section.Given);
            var rhs = new H4[n];
            for (int i = 0; i < n; i++)
            {
                var w = curve.Evaluate(greville[i]).W;
                var (direction, _, _) = Asked(greville[i]);
                // Along a centerline, at its pace: w times that is a polynomial across the column, so met exactly
                var d = speed is null ? w * weight * length * direction : w * speed(curve.PointAt(greville[i]), direction) * direction;
                rhs[i] = new H4(d.X, d.Y, d.Z, 0);
            }
            var poles = lu.Solve(rhs);
            // The ends are the breakpoints' derivatives exactly, shared with the neighboring columns
            poles[0] = H4.OfVector(start);
            poles[^1] = H4.OfVector(finish);
            // Checked between the Greville points: the derivative within the face's tangent plane; and, for a curvature
            // end, the loft's twist against the face's. Where every span passes, one whose sampled value comes within half
            // its tolerance is checked at sixteen more points (decision 3263); where one fails, every span within half
            // the tolerance is refined with it, so the spans left need no such check (decision 3264)
            var (values, _) = LoftBasis.DistinctKnots(basis.Knots);
            var spans = values.Length - 1;
            var (angles, twists, wheres) = (new double[spans], new double[spans], new Point3D[spans]);
            double spanAngle = 0, spanTwist = 0;
            var spanWhere = curve.PointAt(0);
            void Visit(double u)
            {
                var g = basis.Evaluate(poles, u);
                var derivative = new Vector3D(g.X, g.Y, g.Z);
                var (_, normal, face) = Asked(u);
                var off = Math.Asin(Math.Min(1, Math.Abs(derivative.Dot(normal)) / (derivative.Magnitude * normal.Magnitude)));
                spanAngle = Math.Max(spanAngle, double.IsFinite(off) ? off : double.PositiveInfinity);
                if (twist is not null && face is { } held)
                {
                    var (p, su, sv, suu, suv) = AtRow(curve, poles, basis, u);
                    var bent = twist(p, su, sv, suu, suv, held);
                    if (!(bent <= spanTwist))
                        (spanTwist, spanWhere) = (double.IsFinite(bent) ? bent : double.PositiveInfinity, p);
                }
            }
            bool Fails(int a) => !(angles[a] <= AngularTolerance) || !(twists[a] <= CurvatureRefined);
            bool Near(int a) => angles[a] > NearLimit * AngularTolerance || twists[a] > NearLimit * CurvatureTolerance;
            for (int a = 0; a < spans; a++)
            {
                (spanAngle, spanTwist, spanWhere) = (0, 0, curve.PointAt(values[a]));
                var (lo, hi) = (values[a], values[a + 1]);
                // A curvature end's twist at the knots too, where the loft's own measure looks (decision 3264)
                for (int m = twist is null ? 1 : 0; m <= 4; m++)
                    Visit(lo + (hi - lo) * m / 5);
                if (twist is not null && a + 1 == spans)
                    Visit(hi);
                // Either side of each corner of the faces on the section inside it: a face narrower than the points'
                // spacing has its corners there (review 9 of L5)
                if (corners is not null)
                    for (int c = 0; c < corners.Count; c++)
                        if (corners[c] > lo && corners[c] < hi)
                        {
                            var (before, after) = CornerSides(curve, corners, c, 1e-6 * Math.Max(1, section.Size));
                            Visit(Math.Max(lo, before));
                            Visit(Math.Min(hi, after));
                        }
                (angles[a], twists[a], wheres[a]) = (spanAngle, spanTwist, spanWhere);
            }
            var refining = Enumerable.Range(0, spans).Any(Fails);
            if (!refining)
                for (int a = 0; a < spans; a++)
                    if (Near(a))
                    {
                        (spanAngle, spanTwist, spanWhere) = (angles[a], twists[a], wheres[a]);
                        var (lo, hi) = (values[a], values[a + 1]);
                        for (int m = 1; m <= DensePoints; m++)
                            Visit(lo + (hi - lo) * m / (DensePoints + 1));
                        (angles[a], twists[a], wheres[a]) = (spanAngle, spanTwist, spanWhere);
                    }
            double worst = 0, worstTwist = 0;
            var where = curve.PointAt(0);
            for (int a = 0; a < spans; a++)
            {
                worst = Math.Max(worst, angles[a]);
                if (!(twists[a] <= worstTwist))
                    (worstTwist, where) = (twists[a], wheres[a]);
            }
            var failing = Enumerable.Range(0, spans).Select(a => Fails(a) || Near(a)).ToList();
            if (worst <= AngularTolerance && worstTwist <= CurvatureRefined)
            {
                column.Derivatives[s] = poles;
                return;
            }
            if (round >= MostRefinements)
                throw worst > AngularTolerance
                    ? Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                        $"Section {s + 1}'s {what} end couldn't follow its {(what == "tapered" ? "taper" : "faces")} within {AngularTolerance:G1} rad: it strays {worst:G3} rad."),
                        [("largest", worst), ("tolerance", AngularTolerance)], section.Given)
                    : Untwisted(section, s, worstTwist, where);
            // A twist that refining doesn't bring down (a face whose curvature jumps inside it): refused then, judged once
            // the angle holds
            stalled = worst <= AngularTolerance ? Stalled(worstTwist, twisted, stalled) : 0;
            if (stalled >= Stalls)
                throw Untwisted(section, s, worstTwist, where);
            twisted = worst <= AngularTolerance ? worstTwist : double.PositiveInfinity;
            // Every span that fails or comes within half the tolerance halved, and its neighbors, in every section's curve
            // of the column alike, and any derivative already made with it (each curve given all the halves in turn, as
            // one insertion after another, alike to the bit); the spans well within it are left as they are (decision 3264)
            Inserted(column, Failing(values, failing), s, keepFirst: false);
        }
    }

    /// <summary>
    /// The halves of the spans to refine (decision 3264): those marked (past the tolerance, or within half of it) and the
    /// spans either side of each, so neighboring spans stay within twice each other's length and the interpolation through
    /// them stays as good as halving every span made it.
    /// </summary>
    private static List<double> Failing(double[] values, List<bool> failing)
    {
        var halves = new List<double>();
        for (int a = 0; a < failing.Count; a++)
            if (failing[a] || (a > 0 && failing[a - 1]) || (a + 1 < failing.Count && failing[a + 1]))
                halves.Add((values[a] + values[a + 1]) / 2);
        return halves;
    }

    /// <summary>
    /// Knots inserted in every section's curve of a column alike, and in every derivative already made with them (each
    /// curve given all the knots in turn, as one insertion after another, alike to the bit), but section
    /// <paramref name="s"/>'s first derivative where it is being made afresh (<paramref name="keepFirst"/> false) and its
    /// second derivative, which always is.
    /// </summary>
    private static void Inserted(Column column, List<double> halves, int s, bool keepFirst)
    {
        for (int t = 0; t < column.Curves.Length; t++)
        {
            var before = column.Curves[t].Knots;
            column.Curves[t].InsertKnots(halves);
            if (column.Derivatives[t] is { } made && (t != s || keepFirst))
            {
                var carried = new HCurve(column.Curves[t].Degree, before, made);
                carried.InsertKnots(halves);
                column.Derivatives[t] = carried.Poles;
            }
            if (column.SecondDerivatives.Length > 0 && column.SecondDerivatives[t] is { } second && t != s)
            {
                var carried = new HCurve(column.Curves[t].Degree, before, second);
                carried.InsertKnots(halves);
                column.SecondDerivatives[t] = carried.Poles;
            }
        }
    }

    // ---- Along the loft ----

    /// <summary>
    /// The interpolation along the loft: a value row at every section, a derivative row where an end asks one, a second
    /// derivative row where an end asks curvature (decision 3257), and for a ring the first section again at v = 1 with the
    /// first and second derivatives matched (C2 round). Degree at most 3, so two sections with no conditions give a ruled
    /// loft, and two with curvature at both ends cubics with knots at a third and two thirds (the averaged knots).
    /// </summary>
    private static (List<(double V, int Order, int Section, int Closure)> Rows, LoftBasis Basis, LoftLu? Lu) AlongLoft(int k, double[] v, bool closed, HashSet<int> conditioned, HashSet<int> curved)
    {
        var rows = new List<(double V, int Order, int Section, int Closure)>();
        for (int s = 0; s < k; s++)
        {
            rows.Add((v[s], 0, s, 0));
            if (conditioned.Contains(s))
                rows.Add((v[s], 1, s, 0));
            if (curved.Contains(s))
                rows.Add((v[s], 2, s, 0));
        }
        if (closed)
        {
            rows.Add((1, 0, 0, 0));
            rows.Add((0, 1, -1, 1));
            rows.Add((1, 2, -1, 2));
        }
        rows = [.. rows.OrderBy(r => r.V).ThenBy(r => r.Order)];
        var basis = LoftBasis.Interpolating([.. rows.Select(r => r.V)]);
        var matrix = rows.Select(r => r.Closure switch
        {
            1 => Subtract(basis.Row(0, 1), basis.Row(1, 1)),
            2 => Subtract(basis.Row(0, 2), basis.Row(1, 2)),
            _ => basis.Row(r.V, r.Order),
        }).ToArray();
        var lu = LoftLu.Of(matrix) ?? throw Refusal(ModelingDiagnostics.LoftFailed, "The loft's interpolation along its sections is singular.", []);
        return (rows, basis, lu);
    }

    private static double[] Subtract(double[] a, double[] b) => [.. a.Zip(b, (x, y) => x - y)];

    /// <summary>
    /// A column's poles: each pole row across interpolated along the loft, each end's derivative scaled by its own share,
    /// and its second derivative by the share's square (the curvature it matches goes as the speed's square).
    /// </summary>
    private static H4[,] Interpolated(Column column, List<(double V, int Order, int Section, int Closure)> rows, LoftLu lu, int vCount, double startScale, double endScale, int last)
    {
        var uCount = column.Curves[0].Poles.Length;
        var grid = new H4[uCount, vCount];
        var rhs = new H4[rows.Count];
        for (int i = 0; i < uCount; i++)
        {
            for (int r = 0; r < rows.Count; r++)
            {
                var row = rows[r];
                var scale = row.Section == last ? endScale : startScale;
                rhs[r] = row.Closure != 0 ? H4.Zero
                    : row.Order == 0 ? column.Curves[row.Section].Poles[i]
                    : row.Order == 1 ? scale * column.Derivatives[row.Section]![i]
                    : (scale * scale) * column.SecondDerivatives[row.Section]![i];
            }
            var solved = lu.Solve(rhs);
            for (int m = 0; m < vCount; m++)
                grid[i, m] = solved[m];
        }
        return grid;
    }

    private static bool WeightsPositive(H4[,] grid)
    {
        foreach (var h in grid)
            if (!(h.W > 0))
                return false;
        return true;
    }

    /// <summary>
    /// The largest share of the end weights asked that builds: halved until one does (a weight near nothing pinches the
    /// loft at its end, so the search goes down only so far), then bisected; null if none in eight halvings does.
    /// </summary>
    // The weight search's work limit, in Bézier poles built for the fold proof all told (review 5's finding: lofts on
    // fitted rails, 97,100 poles and 0.7 s a build, searched 9 to 20 builds, 11 to 25 s, before refusing): a loft of a few
    // thousand poles searches in full, as before
    private const long MostSearchWork = 200_000;

    /// <summary>Thrown inside the weight search when its work limit is spent; the search then gives no weights.</summary>
    private sealed class SearchSpent : Exception;

    private static double? LargestScale(Func<double, FoldFinding?> built)
    {
        double bad = 1, good = 0.5;
        while (built(good) is not null)
        {
            bad = good;
            good /= 2;
            if (good < 1.0 / 256)
                return null;
        }
        for (int i = 0; i < 12; i++)
        {
            var middle = (good + bad) / 2;
            if (built(middle) is null)
                good = middle;
            else
                bad = middle;
        }
        return good;
    }

    /// <summary>
    /// The largest end weights that build, as shares of those asked: each end's alone, the other kept as asked (so a
    /// caller can clamp either end's handle to its own limit); where neither end alone builds, both scaled alike.
    /// </summary>
    private sealed record WeightLimits(double? Start, double? End, bool Alike)
    {
        /// <summary>The search stopped at its work limit, so no weights are known.</summary>
        public bool Spent { get; init; }

        /// <summary>The search stopped as the loft's work budget was spent (decision 97503), so no weights are known.</summary>
        public bool BudgetSpent { get; init; }
    }

    private static WeightLimits? Limits(ModelLoftOptions options, Func<double, double, FoldFinding?> build, Func<bool> spent)
    {
        var (start, end) = (options.Start is not SectionCondition.Free, options.End is not SectionCondition.Free);
        if (!start && !end)
            return null;
        FoldFinding? Built(double a, double b) => spent() ? throw new SearchSpent() : build(a, b);
        try
        {
            return Searched();
        }
        catch (SearchSpent)
        {
            return new WeightLimits(null, null, false) { Spent = true };
        }
        // Out of the loft's work budget in a trial build (decision 97503): the search stops, and the loft is refused for
        // what was found before it, its place and kind kept, rather than for the budget
        catch (ModelingException e) when (BudgetSpent(e))
        {
            return new WeightLimits(null, null, false) { BudgetSpent = true };
        }
        WeightLimits? Searched()
        {
            var alone = (Start: start ? LargestScale(x => Built(x, 1)) : null, End: end ? LargestScale(x => Built(1, x)) : null);
            if (alone.Start is not null || alone.End is not null)
                return new WeightLimits(alone.Start, alone.End, false);
            if (start && end && LargestScale(x => Built(x, x)) is { } both)
                return new WeightLimits(both, both, true);
            return null;
        }
    }

    private static ModelingException Folded(FoldFinding finding, ModelLoftOptions options, WeightLimits? limits, List<Section> sections, bool inNose = false)
    {
        var where = string.Create(CultureInfo.InvariantCulture, $"({finding.At.X:G6}, {finding.At.Y:G6}, {finding.At.Z:G6})");
        var what = finding.Unproved
            ? finding.Crossing
                ? string.Create(CultureInfo.InvariantCulture, $"couldn't be shown not to run into itself near {where}: two parts of it come within {finding.Within:G2} mm of each other there, too near to tell apart")
                : $"couldn't be shown free of folds near {where}: its surface bends so sharply there that it may fold"
            : finding.Crossing ? $"runs into itself near {where}"
            : $"folds back on itself or pinches near {where}";
        var values = new List<(string, double)> { ("x", finding.At.X), ("y", finding.At.Y), ("z", finding.At.Z) };
        string advice;
        if (limits is { BudgetSpent: true })
            advice = " The search for end weights that build used the rest of the loft's work budget, so none are offered: raise ModelLoftOptions.WorkLimitScale to let it finish.";
        else if (limits is { Spent: true })
            advice = " Building it again to find end weights that build would take more work than that search is allowed, so none are offered. Its sections may be turned too far from one another, or its rails cross the sections too unevenly.";
        else if (limits is not null)
        {
            // Rounded down to three figures, so the weight said is one that builds
            static double? Weight(SectionCondition end, double? share) => share is { } f && WeightOf(end) is { } w ? Down(w * f) : null;
            var (start, end) = (Weight(options.Start, limits.Start), Weight(options.End, limits.End));
            if (start is { } a)
                values.Add(("largest-start-weight", a));
            if (end is { } b)
                values.Add(("largest-end-weight", b));
            if (limits.Alike)
            {
                values.Add(("scaled-alike", 1));
                advice = string.Create(CultureInfo.InvariantCulture,
                    $" Its end weights carry it too far, and neither end alone can be eased enough: the largest that build, scaled alike, are {start:G3} at the start and {end:G3} at the end.");
            }
            else
            {
                var said = new List<string>();
                if (start is { } x)
                    said.Add(options.End is SectionCondition.Free ? FormattableString.Invariant($"the start's builds up to {x:G3}") : FormattableString.Invariant($"with the end's weight as asked, the start's builds up to {x:G3}"));
                if (end is { } y)
                    said.Add(options.Start is SectionCondition.Free ? FormattableString.Invariant($"the end's builds up to {y:G3}") : FormattableString.Invariant($"with the start's weight as asked, the end's builds up to {y:G3}"));
                advice = $" Its end weights carry it too far: {string.Join("; ", said)}.";
            }
        }
        else if (inNose)
            advice = " It is in the rounded nose, which no smaller weight builds: a nose over a tip far off its section's center, low over it, folds however small its weight; tilt the nose's axis nearer the section's normal with Along, or free the end for a sharp tip.";
        else
            advice = " Its sections may be turned too far from one another, or too far apart for its ends' conditions: connectors, more sections or a smaller twist may build it.";
        var consequence = finding.Unproved ? "so it isn't built, as its solid may be wrong" : "so its solid would be wrong";
        // A budget spent says which and how to raise it (decision 97503)
        if (finding.Budget is { } spentBudget)
            advice = $" {char.ToUpperInvariant(spentBudget[0])}{spentBudget[1..]} before it could tell; raise ModelLoftOptions.WorkLimitScale to let it go on.{advice}";
        return Refusal(finding.Unproved ? ModelingDiagnostics.LoftNotProved : ConstructionDiagnostics.LoftFolds, $"The loft {what}, {consequence}.{advice}", [.. values],
                       [.. sections.Select(s => s.Given)]);
    }

    // ---- The report ----

    /// <summary>Each pair's mean twist about the loft's way, in degrees: partners' turn about their sections' centers.</summary>
    private static List<Kerf.Geometry.Angle> Twists(List<Section> sections, Correspondence c, LoftPairing pairing)
    {
        var k = sections.Count;
        var twists = new List<Kerf.Geometry.Angle>();
        for (int s = 0; s < (c.Closed ? k : k - 1); s++)
        {
            var (a, b) = (sections[s], sections[(s + 1) % k]);
            // Off a centerline only: along one, neighbors may face opposite ways (a U-bend), with no mean normal
            var framed = a.CenterlineFrame is not null && b.CenterlineFrame is not null;
            var axis = framed ? default : (a.Normal + b.Normal).Normalized();
            var turns = new double[64];
            for (int i = 0; i < 64; i++)
            {
                var f = c.ToSection(s, (i + 0.5) / 64);
                var x = a.AtFraction(f, pairing) - a.Centroid;
                var y = b.AtFraction(c.Map(s, f), pairing) - b.Centroid;
                // Along a centerline, about its tangent, each point in its own section's frame there (decision 3233)
                if (a.CenterlineFrame is { } fa && b.CenterlineFrame is { } fb)
                {
                    var (xa, ya) = (x.Dot(fa.E1), x.Dot(fa.E2));
                    var (xb, yb) = (y.Dot(fb.E1), y.Dot(fb.E2));
                    turns[i] = Math.Atan2(xa * yb - ya * xb, xa * xb + ya * yb);
                    continue;
                }
                x -= axis * x.Dot(axis);
                y -= axis * y.Dot(axis);
                turns[i] = Math.Atan2(x.Cross(y).Dot(axis), x.Dot(y));
            }
            // Partners turned about half a turn have angles either side of ±180°, whose plain mean is near 0: each is
            // taken the way round nearest their direction's mean (decision 83303). Elsewhere the same sum
            var about = Math.Atan2(turns.Sum(Math.Sin), turns.Sum(Math.Cos));
            double sum = 0;
            foreach (var turn in turns)
                sum += turn - about > Math.PI ? turn - 2 * Math.PI : turn - about < -Math.PI ? turn + 2 * Math.PI : turn;
            var mean = sum / 64;
            mean = mean > Math.PI ? mean - 2 * Math.PI : mean < -Math.PI ? mean + 2 * Math.PI : mean;
            twists.Add(Kerf.Geometry.Angle.FromDegrees(mean * 180 / Math.PI));
        }
        return twists;
    }

    /// <summary>
    /// Each column's own loop's section <paramref name="row"/> (among the sections with edges): a hole's, or the outer's;
    /// null for a loft without holes, whose every column is the outer's.
    /// </summary>
    private static Func<Column, Section>? LoopSection(List<Loop> loops, int row)
    {
        if (loops.Count == 1)
            return null;
        var of = new Dictionary<Column, Section>();
        foreach (var loop in loops)
            foreach (var column in loop.Columns)
                of[column] = loop.Sections[row];
        return column => of.TryGetValue(column, out var section) ? section : loops[0].Sections[row];
    }

    /// <summary>
    /// How the loft meets an end section, measured on its surfaces across each column: where the end is a field fitted
    /// and refined (Tangent, Curvature, a taper), at every knot across and the four points between each two that the field
    /// was checked at, as finely as it was made (review 1 of L5); else at nine even points.
    /// </summary>
    private static (LoftReport.EndReport? Report, double? Asked) EndReport(Section section, SectionCondition asked, Column[] columns, double v, double band, FaceCache cache, Func<Column, Section>? loopSection)
    {
        Section Own(Column column) => loopSection is null ? section : loopSection(column);
        var field = asked is SectionCondition.Tangent or SectionCondition.Curvature || Tapered(asked);
        var holds = 1e-6 * Math.Max(1, section.Size);
        double offNormal = 0, offAsked = 0;
        var direction = asked is SectionCondition.Along along ? along.Direction.Normalized() : default;
        // Against the faces carried on, or a taper's leaning planes (decision 3255)
        var faces = asked switch
        {
            SectionCondition.Tangent t => t.Faces,
            SectionCondition.Curvature c => c.Faces,
            _ => default,
        };
        // A taper's planes lean by each loop's own section: a hole's away from the hole (decision 3255)
        Dictionary<Section, Leaving>? leanings = Tapered(asked) ? [] : null;
        foreach (var column in columns)
        {
            // A column closed to a point here has no plane along its row (decision 3286)
            if (column.Collapsed.Length > 0 && column.Collapsed[v == 0 ? 0 : ^1])
                continue;
            Leaving? leaning = null;
            if (leanings is not null && !leanings.TryGetValue(Own(column), out leaning))
                leanings[Own(column)] = leaning = Leaning(Own(column), v == 0, ((SectionCondition.Perpendicular)asked).Taper);
            if (!field)
            {
                for (int m = 0; m <= 8; m++)
                    offAsked = Math.Max(offAsked, Visit(column, leaning, m / 8.0));
                continue;
            }
            // A field end at each knot and the four points between each two the field was checked at, and at sixteen
            // more across a span whose samples come within half the tolerance (decision 3263)
            var (knots, _) = LoftBasis.DistinctKnots(column.Basis.Knots);
            for (int a = 0; a + 1 < knots.Length; a++)
            {
                var (lo, hi) = (knots[a], knots[a + 1]);
                double span = 0;
                for (int m = 0; m <= 4; m++)
                    span = Math.Max(span, Visit(column, leaning, lo + (hi - lo) * m / 5));
                if (!(span <= NearLimit * AngularTolerance))
                    for (int m = 1; m <= DensePoints; m++)
                        span = Math.Max(span, Visit(column, leaning, lo + (hi - lo) * m / (DensePoints + 1)));
                offAsked = Math.Max(offAsked, span);
            }
            offAsked = Math.Max(offAsked, Visit(column, leaning, knots[^1]));
            // Either side of each corner of the faces on the section, as the field was checked (review 9 of L5)
            var row = column.Curves[v == 0 ? 0 : column.Curves.Length - 1];
            if (InnerCorners(Own(column), faces, row, cache) is { } corners)
                for (int c = 0; c < corners.Count; c++)
                {
                    var (before, after) = CornerSides(row, corners, c, holds);
                    offAsked = Math.Max(offAsked, Math.Max(Visit(column, leaning, before), Visit(column, leaning, after)));
                }
        }
        // The angle from what was asked at u across a column (none for an end with nothing to measure against beyond
        // square), its angle from the section's normal taken into the largest
        double Visit(Column column, Leaving? leaning, double u)
        {
            double here = 0;
            var (p, su, sv) = Evaluate(column.Grid, column.Basis, column.VBasis, u, v);
            var normal = su.Cross(sv).Normalized();
            var angle = Math.Asin(Math.Min(1, Math.Abs(normal.Dot(section.Normal))));
            offNormal = Math.Max(offNormal, angle);
            // Along a direction: the surface's tangent plane holds it
            if (asked is SectionCondition.Along)
                here = Math.Max(here, Math.Asin(Math.Min(1, Math.Abs(normal.Dot(direction)))));
            if (leaning is not null)
            {
                var plane = leaning(p, su, null).Pick.Normal;
                here = Math.Max(here, Math.Atan2(normal.Cross(plane).Magnitude, Math.Abs(normal.Dot(plane))));
            }
            if (!faces.IsDefault)
            {
                // Against the faces it carries on there (decision 3279): its run's, and the next run's at a joint (two at a
                // corner), the nearest in angle of those that hold the point; else the nearest
                double best = double.PositiveInfinity, nearest = double.PositiveInfinity, nearestAngle = 0;
                foreach (var face in Carried(Own(column), faces, p, holds, cache))
                {
                    var (faceNormal, gap, _, _) = FaceHeld(face, p, cache, holds);
                    var turned = Math.Atan2(normal.Cross(faceNormal).Magnitude, Math.Abs(normal.Dot(faceNormal)));
                    if (gap <= holds)
                        best = Math.Min(best, turned);
                    if (gap < nearest)
                        (nearest, nearestAngle) = (gap, turned);
                }
                here = Math.Max(here, double.IsFinite(best) ? best : nearestAngle);
            }
            return here;
        }
        var degrees = 180 / Math.PI;
        var off = section.Planar ? offNormal * degrees : double.NaN;
        double? fromAsked = asked switch
        {
            SectionCondition.Perpendicular when !Tapered(asked) => off,
            SectionCondition.Perpendicular or SectionCondition.Along or SectionCondition.Tangent or SectionCondition.Curvature => offAsked * degrees,
            _ => null,
        };
        // An angle that isn't a number (a section that isn't planar, or a measure that failed) is null in the report; the
        // caller judges the number itself
        var report = new LoftReport.EndReport(asked, double.IsFinite(off) ? Kerf.Geometry.Angle.FromDegrees(off) : null,
            fromAsked is { } d && double.IsFinite(d) ? Kerf.Geometry.Angle.FromDegrees(d) : null) { Weight = WeightOf(asked) };
        // The face carried on along each run of each loop's section (decision 3279)
        if (!faces.IsDefault)
        {
            var runs = ImmutableArray.CreateBuilder<LoftReport.EndRun>();
            foreach (var loop in columns.Select(Own).Distinct())
            {
                var decided = cache.Runs(loop, faces);
                for (int i = 0; i < decided.Pieces.Length; i++)
                {
                    var piece = loop.Pieces[i];
                    foreach (var run in decided.Pieces[i])
                        runs.Add(new LoftReport.EndRun(loop.Hole + 1, i, piece.At(Fraction(piece, run.From)), piece.At(Fraction(piece, run.To)), IndexOf(faces, run.Face), run.How, [.. run.Passed.Distinct()]));
                }
            }
            report = report with { Runs = runs.ToImmutable() };
        }
        // A curvature end's bending, measured (decision 3260)
        if (asked is SectionCondition.Curvature)
        {
            var (largest, at, alongEdge, alongAt, proved, bound) = CurvatureFromRequested(section, faces, columns, v, band, cache, loopSection);
            // Measured (decision 97601): searched on every span of every face, every local largest refined (decision 3271).
            // The proved bound is Proved: the Taylor models' rounding is audited (decisions 3207 and 98203). Proof: ColumnsProved
            report = report with
            {
                // Raised by their rounding (decision 98701): a relative curvature's (EndCurvatureScale)
                CurvatureFromRequested = Figure.Measured(largest, EndCurvatureScale(section, columns, at)), CurvatureFromRequestedAt = at,
                CurvatureAlongSection = Figure.Measured(alongEdge, EndCurvatureScale(section, columns, alongAt)), CurvatureAlongSectionAt = alongAt, Proved = proved,
                CurvatureFromRequestedBound = proved ? new Figure(bound, FigureBasis.Proved) : null,
            };
            // How far the section was brought onto its faces (decision 3221): measured on every span of the fit and of the
            // piece given, every peak refined (decision 98702), raised by its rounding (decision 98701); nothing moved is an
            // exact 0
            report = cache.Moved.TryGetValue(section.Index, out var moved)
                ? report with { SectionMoved = Figure.Measured(moved.Largest, moved.Scale), SectionMovedAt = moved.At }
                : report with { SectionMoved = new Figure(0, FigureBasis.Exact) };
        }
        return (report, fromAsked);
    }

    /// <summary>
    /// What a curvature end's relative figure found at <paramref name="at"/> rounds with (decision 98701): the loft's poles'
    /// magnitude, the section's size, and the shortest span about that place (of the section's pieces and of the loft's
    /// curves across it, a span counting where the place lies within its chord of either end: rounding of a second
    /// derivative is a span's own), with the largest degree.
    /// </summary>
    private static double EndCurvatureScale(Section section, Column[] columns, Point3D at)
    {
        double span = 0;
        int degree = section.Pieces.Max(p => DenseMeasure.DegreeOf(p.Basis));
        // A span's length as its polyline through its middle (a whole closed piece's isn't its ends' chord, 0); spans under a
        // billionth of the size are knots within rounding of one another, inside which nothing is measured
        void Take(Point3D a, Point3D m, Point3D b)
        {
            double length = a.DistanceTo(m) + m.DistanceTo(b);
            if (length > 1e-9 * section.Size && Math.Min(at.DistanceTo(a), Math.Min(at.DistanceTo(m), at.DistanceTo(b))) <= length)
                span = span > 0 ? Math.Min(span, length) : length;
        }
        foreach (var piece in section.Pieces)
        {
            var range = new Interval(Math.Min(piece.T0, piece.T1), Math.Max(piece.T0, piece.T1));
            var (knots, _) = DenseMeasure.Stretches(piece.Basis, range);
            double[] ends = [range.Minimum, .. knots, range.Maximum];
            for (int a = 0; a + 1 < ends.Length; a++)
                Take(piece.At(ends[a]), piece.At(0.5 * (ends[a] + ends[a + 1])), piece.At(ends[a + 1]));
        }
        foreach (var column in columns)
        {
            degree = Math.Max(degree, column.VBasis.Degree);
            foreach (var curve in column.Curves)
            {
                var (knots, _) = curve.Basis.Distinct();
                for (int a = 0; a + 1 < knots.Length; a++)
                    Take(curve.PointAt(knots[a]), curve.PointAt(0.5 * (knots[a] + knots[a + 1])), curve.PointAt(knots[a + 1]));
            }
        }
        return PatchBuilder.CurvatureScale(ColumnsScale(columns), section.Size, span, degree);
    }

    /// <summary>
    /// A Curvature end's report where its search was spared (decision 3217): <see cref="LoftReport.EndReport.CurvatureFromRequested"/>
    /// raised to the proved bound where that is larger (its place stays the search's largest); unchanged otherwise.
    /// </summary>
    private static LoftReport.EndReport? SparedReport(LoftReport.EndReport? report, bool spared) =>
        spared && report is { Proved: true, CurvatureFromRequested: { } read, CurvatureFromRequestedBound: { } bound } && bound.Value > read.Value
            ? report with { CurvatureFromRequested = bound }
            : report;

    /// <summary>
    /// The refusal for rails whose loft, as made, leaves a section with a condition off it. Where the rails leave at
    /// different speeds (review 3: each along the condition's direction, but by different lengths for one step along the
    /// loft), that is the cause, and it is said, with the remedy; otherwise the rails' directions are.
    /// </summary>
    private static ModelingException RailsAgainstEnd(List<RailPath> rails, int s, double x, double offAsked, Shape given)
    {
        var h = x == 0 ? 1e-6 : -1e-6;
        var speeds = rails.Select(r => (Rail: r.Index, Speed: (r.AtV(x + h).Point - r.AtV(x).Point).Magnitude / Math.Abs(h))).ToList();
        var (slow, fast) = (speeds.MinBy(r => r.Speed), speeds.MaxBy(r => r.Speed));
        if (rails.Count > 1 && fast.Speed - slow.Speed > 1e-6 * fast.Speed)
            return Refusal(ModelingDiagnostics.LoftRailAgainstEnd, string.Create(CultureInfo.InvariantCulture,
                $"The loft's rails leave section {s + 1}, which has a condition, at different speeds (rail {fast.Rail + 1} {fast.Speed / slow.Speed - 1:P2} faster than rail {slow.Rail + 1}), so between them the loft turns away from the condition, by {offAsked:G3}°: with rails, the loft leaves a section with a condition at the rails' velocities, and in this release they must leave it alike. Set RailsByHeight, so the loft follows each rail by its height rather than by its parameter; or draw the rails to leave at the same speed (translates of one another, or Béziers whose first legs are the same); or leave the end free."),
                [("section", s), ("angle", offAsked * Math.PI / 180), ("rail", fast.Rail), ("speeds", fast.Speed / slow.Speed)], given);
        return Refusal(ModelingDiagnostics.LoftRailAgainstEnd, string.Create(CultureInfo.InvariantCulture,
            $"Measured on its surface as made, the loft leaves section {s + 1} {offAsked:G3}° from the condition asked there, beyond {AngularTolerance * 180 / Math.PI:G2}°. With rails the loft leaves a section with a condition at the rails' velocity, so each rail must leave along the condition's direction (a spline's tangent condition at that point; each was checked to within 1e-5 rad before the loft was built), and for Tangent the faces' directions must be one direction all round (a cylinder's) in this release. Where the rails do, it is the surface made between them that strays by this much: leave the end free, or make it Tangent."),
            [("section", s), ("angle", offAsked * Math.PI / 180), ("tolerance", AngularTolerance)], given);
    }

    /// <summary>A column's surface and its first derivatives at (u, v), from its homogeneous poles.</summary>
    private static (Point3D S, Vector3D Su, Vector3D Sv) Evaluate(H4[,] grid, LoftBasis uBasis, LoftBasis vBasis, double u, double v)
    {
        var (us, vs) = (uBasis.Span(u), vBasis.Span(v));
        var (p, q) = (uBasis.Degree, vBasis.Degree);
        H4 h = default, hu = default, hv = default;
        // The basis's derivatives on the stack where the degrees allow (the same values: the proof evaluates columns at
        // many points), else allocated
        Span<double> nu = p <= 32 ? stackalloc double[2 * (p + 1)] : default;
        Span<double> nv = q <= 32 ? stackalloc double[2 * (q + 1)] : default;
        if (p <= 32 && q <= 32 && uBasis.DerivativesInto(us, u, 1, nu) && vBasis.DerivativesInto(vs, v, 1, nv))
        {
            for (int a = 0; a <= p; a++)
                for (int b = 0; b <= q; b++)
                {
                    var pole = grid[us - p + a, vs - q + b];
                    h += (nu[a] * nv[b]) * pole;
                    hu += (nu[p + 1 + a] * nv[b]) * pole;
                    hv += (nu[a] * nv[q + 1 + b]) * pole;
                }
        }
        else
        {
            var du = uBasis.Derivatives(us, u, 1);
            var dv = vBasis.Derivatives(vs, v, 1);
            for (int a = 0; a <= p; a++)
                for (int b = 0; b <= q; b++)
                {
                    var pole = grid[us - p + a, vs - q + b];
                    h += (du[0, a] * dv[0, b]) * pole;
                    hu += (du[1, a] * dv[0, b]) * pole;
                    hv += (du[0, a] * dv[1, b]) * pole;
                }
        }
        var point = h.Point;
        Vector3D Of(H4 d) => new((d.X - point.X * d.W) / h.W, (d.Y - point.Y * d.W) / h.W, (d.Z - point.Z * d.W) / h.W);
        return (point, Of(hu), Of(hv));
    }
}
