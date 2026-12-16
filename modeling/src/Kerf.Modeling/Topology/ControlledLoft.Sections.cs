using System.Globalization;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    private enum PieceKind { Line, Conic, Spline, Other }

    /// <summary>One edge of a section, in the direction the loft runs round it, its arc length tabulated.</summary>
    private sealed class Piece
    {
        private const int Cells = 32;
        // The most cells a centerline's table cut at its knots takes (decision 90241): past it, this many even cells
        private const int MostCells = 4096;
        private static readonly double[] GaussX = [-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498, 0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
        private static readonly double[] GaussW = [0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620, 0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];

        public required Edge Edge { get; init; }
        public required EdgeCurve Curve { get; init; }
        public required Curve3D Basis { get; init; }
        public required PieceKind Kind { get; init; }
        // The parameter where the loft enters the edge, and where it leaves (smaller than T0 for an edge run backwards)
        public required double T0 { get; init; }
        public required double T1 { get; init; }
        public double ArcLength { get; private set; }
        public double ParameterLength => Math.Abs(T1 - T0);
        // A line's and a circle's speed is constant, so its arc length is its parameter's, scaled
        private bool EvenSpeed => Kind == PieceKind.Line || Curve.Kind == CurveKind.Circle;
        /// <summary>
        /// Whether its arc length is tabulated on cells cut at its B-spline's knots and halved to rounding (decision 90241): a
        /// centerline's, whose length is the loft's λ. Else (a section's, a rail's) on 32 even cells, as before.
        /// </summary>
        public bool ByKnots { get; init; }
        private double[]? _arc;
        // The cells' ends, the way the loft runs, where the table is cut at knots and halved; null for 32 even cells
        private double[]? _cuts;
        // Whether each cell of _cuts lies within one span (cut at the knots; decision 90247): only there do the inversion's
        // relative stop and its loud check apply. Not on the MostCells even cells past MostCells knots, which run across
        // knots as a rail's 32 do (on a degree-1 centerline of more than 4096 spans, across corners), so stay as before 90245
        private bool _bySpans;

        public Piece Measured()
        {
            if (EvenSpeed)
            {
                ArcLength = Math.Abs(T1 - T0) * Speed(T0);
                return this;
            }
            if (ByKnots && KnotCuts() is { } knotCuts)
            {
                (_cuts, _arc) = Tabulated(knotCuts.Cuts);
                _bySpans = knotCuts.BySpans;
                ArcLength = _arc[^1];
                return this;
            }
            _arc = new double[Cells + 1];
            for (int c = 0; c < Cells; c++)
                _arc[c + 1] = _arc[c] + Integrate(T(c / (double)Cells), T((c + 1) / (double)Cells));
            ArcLength = _arc[Cells];
            return this;
        }

        // A B-spline's cells for its table (decision 90241), before they are halved: the 32 even cells cut again at every
        // knot between its ends, so that no rule runs across a knot, where the curve may be only C1 or C2. Past MostCells,
        // MostCells even cells (BySpans false: those run across knots). Null for any other curve.
        // Two cuts are one only within a few units in the last place of the larger (an even cut computed with rounding on a
        // knot), not within 1e-12 of the stretch as before (review 1 of decision 90241, S1): knots crowded at an end (k⁸ on
        // 97 spans: the first three within 1e-12 of 0, the first span 1.3e-16 wide yet holding a quarter of a mm) were
        // dropped, so one cell ran across several spans, where one rule over part of it isn't monotone and the inversion
        // couldn't be right. A cell a few ulps wide, the only kind this adds on ordinary knots, is harmless.
        private (double[] Cuts, bool BySpans)? KnotCuts()
        {
            var basis = Basis is TrimmedCurve3D trimmed ? trimmed.BasisCurve : Basis;
            if (basis is not BSplineCurve3D spline)
                return null;
            var (lo, hi) = (Math.Min(T0, T1), Math.Max(T0, T1));
            static bool Near(double a, double b)
            {
                var larger = Math.Max(Math.Abs(a), Math.Abs(b));
                return Math.Abs(a - b) <= 4 * (Math.BitIncrement(larger) - larger);
            }
            var inner = new List<double>();
            for (int k = 0; k < spline.KnotCount; k++)
                if (spline.Knots[k] > lo && spline.Knots[k] < hi && !Near(spline.Knots[k], lo) && !Near(spline.Knots[k], hi))
                    inner.Add(spline.Knots[k]);
            if (inner.Count + Cells > MostCells)
                return ([.. Enumerable.Range(0, MostCells + 1).Select(c => T(c / (double)MostCells))], false);
            // The even cuts and the knots in the loft's order, a knot within rounding of an even cut taken as it
            var cuts = new List<double>(inner.Count + Cells + 1);
            foreach (var t in Enumerable.Range(0, Cells + 1).Select(c => T(c / (double)Cells)).Concat(inner).OrderBy(t => (t - T0) * Math.Sign(T1 - T0)))
                if (cuts.Count == 0 || !Near(t, cuts[^1]))
                    cuts.Add(t);
                else if (t == T1)
                    cuts[^1] = T1;
            return ([.. cuts], true);
        }

        // The table on cells cut at the knots, each halved until Gauss's rule over it agrees with the rule over its halves to
        // 1e-14 of the piece's length (and the halves kept), at most 12 times, and once each past MostCells (decision 90241).
        // The table is then the arc length to rounding, and, more to the point, so is the coordinate between its cuts, one
        // rule over part of a cell: the loft's λ is smooth in t. On 32 even cells it wasn't, at a high degree: the rule's
        // error, different in each cell, put a kink in λ at every cut, so in the loft as defined along λ, and the fit, which
        // halves its spans to settle a smooth target, couldn't (a degree-25 centerline of 400 poles: its bound 1.9e-3 mm with
        // 261 poles of the fit and 517 alike; 1e-7 mm on the cells halved). The halving is depth-first, the cells in the loft's
        // order sharing one budget of MostCells cuts, so where the early cells take it all the later ones stay as cut at the
        // knots, not halved (each one span, so its rule still runs on a smooth speed): "to rounding" holds within the budget.
        private (double[] Cuts, double[] Arc) Tabulated(double[] cuts)
        {
            var (atCuts, arc) = (new List<double>(cuts.Length) { cuts[0] }, new List<double>(cuts.Length) { 0 });
            var rules = new double[cuts.Length - 1];
            for (int c = 0; c < rules.Length; c++)
                rules[c] = Integrate(cuts[c], cuts[c + 1]);
            // (MostCells even cells, past as many knots, are taken as they are)
            if (rules.Length >= MostCells)
            {
                var sums = new double[cuts.Length];
                for (int c = 0; c < rules.Length; c++)
                    sums[c + 1] = sums[c] + rules[c];
                return (cuts, sums);
            }
            var near = 1e-14 * rules.Sum();
            void Cell(double a, double b, double rule, int depth)
            {
                var middle = (a + b) / 2;
                // A cell a unit in the last place wide can't be halved (its middle rounds to an end): it is kept whole, so the
                // cuts stay strictly in order (review 2 of decision 90246, N1: halving on made duplicate cuts, zero-width
                // cells, on knots a few ulps apart; harmless, but not what 90241 says). Its arc is the rule over it, as before
                if (middle == a || middle == b)
                {
                    atCuts.Add(b);
                    arc.Add(arc[^1] + rule);
                    return;
                }
                var (first, second) = (Integrate(a, middle), Integrate(middle, b));
                if (depth < 12 && atCuts.Count < MostCells && Math.Abs(first + second - rule) > near)
                {
                    Cell(a, middle, first, depth + 1);
                    Cell(middle, b, second, depth + 1);
                    return;
                }
                atCuts.Add(middle);
                arc.Add(arc[^1] + first);
                atCuts.Add(b);
                arc.Add(arc[^1] + second);
            }
            for (int c = 0; c < rules.Length; c++)
                Cell(cuts[c], cuts[c + 1], rules[c], 0);
            return ([.. atCuts], [.. arc]);
        }

        public Piece Reversed() => new Piece { Edge = Edge, Curve = Curve, Basis = Basis, Kind = Kind, T0 = T1, T1 = T0, ByKnots = ByKnots }.Measured();

        private double T(double fraction) => T0 + (T1 - T0) * fraction;

        // The curve's derivatives evaluated so far: its speed, for its arc length, and two for each MinimalTwist frame. The
        // centerline's fit counts them for its work limit (MostFitWork), as their number at a site isn't known beforehand
        public long Evaluations { get; private set; }

        private double Speed(double t)
        {
            Evaluations++;
            return Curve.Derivative(t, 1).Magnitude;
        }

        private double Integrate(double a, double b)
        {
            double sum = 0, half = (b - a) / 2, middle = (a + b) / 2;
            for (int i = 0; i < GaussX.Length; i++)
                sum += GaussW[i] * Speed(middle + half * GaussX[i]);
            return Math.Abs(sum * half);
        }

        public Point3D At(double t)
        {
            OnPiece(t, T0, T1, "a point");
            return Curve.Evaluate(t);
        }

        // The kernel's MinimalTwist law on the piece's curve, carried along it once (review 1 of decision 89802: a centerline
        // asks for its frames many times)
        private CurveFrameLaw? _frames;

        public System.Collections.Immutable.ImmutableArray<CurveFrame> MinimalTwistFrames(ReadOnlySpan<double> ts)
        {
            Evaluations += 2L * ts.Length;
            return (_frames ??= Curve.FrameLaw(CurveFrameMode.MinimalTwist)).Frames(ts);
        }

        /// <summary>
        /// The unit tangent the way the loft runs round the section. Where the curve stops (its speed vanishes: coincident
        /// poles, decision 90501), the tangent as the curve leaves the place, on the side the piece lies at its ends and the
        /// way the loft runs elsewhere (<see cref="Leaving"/>).
        /// </summary>
        public Vector3D Tangent(double t) => Leaving(t, t == T1 ? -Math.Sign(T1 - T0) : Math.Sign(T1 - T0));

        /// <summary>
        /// The unit tangent the way the loft runs, as the limit from one side of <paramref name="t"/> (<paramref name="side"/>
        /// +1: greater parameters; −1: smaller) (decision 90501). Where the speed is more than 1e-12 of the piece's mean speed,
        /// the first derivative, as before. Where it is less (the curve stops), the first derivative of the curve that doesn't
        /// vanish there (its reach over the piece more than 1e-6 of the largest's), from that side (evaluated a few ulps in: where a B-spline's top derivative jumps at a knot), turned
        /// the way the curve moves there: C(t + h) − C(t) ≈ Dⁿ hⁿ / n!, so moving forward in the parameter the curve runs
        /// along Dⁿ·sideⁿ⁻¹. A B-spline span that doesn't move at all (all its poles at one place) is passed over to the next
        /// knot on that side. A piece that doesn't move anywhere is refused.
        /// </summary>
        public Vector3D Leaving(double t, int side)
        {
            var way = Math.Sign(T1 - T0);
            var first = Curve.Derivative(t, 1);
            var mean = ParameterLength > 0 ? ArcLength / ParameterLength : 0;
            if (first.Magnitude > 1e-12 * mean)
                return first.Normalized() * way;
            var basis = Basis is TrimmedCurve3D trimmed ? trimmed.BasisCurve : Basis;
            var spline = basis as BSplineCurve3D;
            int most = spline?.Degree ?? 8;
            var (lo, hi) = (Math.Min(T0, T1), Math.Max(T0, T1));
            var at = t;
            for (int pass = 0; pass <= (spline?.KnotCount ?? 0); pass++)
            {
                // a few ulps in from the side, inside the span when it is that wide (the top derivative jumps at a knot)
                var inside = at;
                for (int q = 0; q < 4; q++)
                {
                    var next = side > 0 ? Math.BitIncrement(inside) : Math.BitDecrement(inside);
                    if (next < lo || next > hi)
                        break;
                    inside = next;
                }
                // Each derivative's reach over the piece's parameter, |Dⁿ|·Δⁿ: the first that is more than 1e-6 of the
                // largest (and not negligible against the piece's length). A few ulps in, a derivative that vanishes at
                // the place is the next one's times those ulps, far below that, never taken for the direction
                var ds = new Vector3D[most + 1];
                var reach = new double[most + 1];
                for (int n = 2; n <= most; n++)
                {
                    ds[n] = Curve.Derivative(inside, n);
                    reach[n] = ds[n].Magnitude * Math.Pow(ParameterLength, n);
                }
                var largest = reach.Max();
                for (int n = 2; n <= most; n++)
                    if (reach[n] > 1e-6 * largest && reach[n] > 1e-12 * ArcLength)
                        return ds[n].Normalized() * ((n - 1) % 2 == 0 || side > 0 ? 1 : -1) * way;
                // The span on that side doesn't move: from the next knot on that side
                if (spline is null)
                    break;
                double? further = null;
                for (int k = 0; k < spline.KnotCount; k++)
                {
                    var knot = spline.Knots[k];
                    if (side > 0 ? knot > inside && knot <= hi && (further is null || knot < further) : knot < inside && knot >= lo && (further is null || knot > further))
                        further = knot;
                }
                if (further is not { } then || then == at)
                    break;
                at = then;
            }
            var p = At(t);
            throw Refusal(ModelingDiagnostics.LoftCenterlineAmbiguous, string.Create(CultureInfo.InvariantCulture,
                $"A curve of the loft doesn't move from parameter {t:G17}, at ({p.X:G6}, {p.Y:G6}, {p.Z:G6}): it has no direction there."),
                [("t", t), ("x", p.X), ("y", p.Y), ("z", p.Z)]);
        }

        /// <summary>
        /// The parameter at a coordinate (arc length or parameter) from where the loft enters the edge: within the cell of
        /// the table that holds the coordinate, always (decision 90240).
        /// </summary>
        public double TAt(double coordinate, LoftPairing pairing)
        {
            var length = pairing == LoftPairing.ArcLength ? ArcLength : ParameterLength;
            if (coordinate <= 0)
                return T0;
            if (coordinate >= length)
                return T1;
            if (pairing == LoftPairing.Parameter || EvenSpeed)
                return T0 + (T1 - T0) * coordinate / length;
            int lo = 0, hi = _arc!.Length - 1;
            while (hi - lo > 1)
            {
                var middle = (lo + hi) / 2;
                if (_arc![middle] <= coordinate)
                    lo = middle;
                else
                    hi = middle;
            }
            // Newton's method within the cell from a straight guess, safeguarded (decision 90240): the cell brackets the
            // parameter (its start falls short of the coordinate, its end reaches it), each step narrows the bracket by the
            // sign of its miss, and a step that would leave it bisects it instead. Unguarded, a step from a cell where the
            // speed varies much (a long high-degree B-spline's clamped end, over 32 even cells) left the curve, and Newton
            // then walked away on the curve extrapolated, the miss growing 2.7 times a step
            var (ta, tb) = _cuts is { } cuts ? (cuts[lo], cuts[hi]) : (T(lo / (double)Cells), T(hi / (double)Cells));
            var t = ta + (tb - ta) * (coordinate - _arc![lo]) / (_arc[hi] - _arc[lo]);
            var (shortOf, past) = (ta, tb);
            var settled = false;
            for (int i = 0; i < 60; i++)
            {
                var miss = _arc[lo] + Integrate(ta, t) - coordinate;
                if (miss == 0)
                {
                    settled = true;
                    break;
                }
                if (miss < 0)
                    shortOf = t;
                else
                    past = t;
                // (Newton's step, and its test of convergence, as before: where no step leaves the cell, t is as it was.) The
                // test is also relative to the cell on a centerline's knot-cut table (review 1 of 90240, S1): absolute alone,
                // it took a first step under 1e-15 as converged in a cell narrower than that (knots crowded at an end, a cell
                // 8e-15 wide holding 0.17 mm), so gave the cell's start for every coordinate in it. The relative part is 1e-6
                // of the cell, so on a cell wider than 1e-9 of the parameter's scale it follows from the absolute one and
                // nothing changes (decision 90246: at 1e-12 it moved deep degree-25 cells' t by rounding, and a marginal loft
                // that built at 7.47e-8 against 7.48e-8 was refused at 3.03e-7); a step that rounding can't take ends it too.
                // Sections and rails (even cells, no knot cuts), and a centerline past MostCells knots (even cells too), keep the
                // absolute test alone, as before 90245 (decision 90247). Where the loop ends only because rounding can't take the
                // step, t didn't converge but ran out of digits: one ulp of t may hold more than 1e-9 of the length (knots
                // 1e6 + 1e-5·k: 0.37 mm), so the miss is measured as where the loop ran out of steps (review 2 of 90246, S2)
                var step = miss / Speed(t) * Math.Sign(T1 - T0);
                var next = t - step;
                var resolved = Math.Abs(step) <= 1e-6 * Math.Abs(tb - ta);
                if (Math.Abs(step) < 1e-15 * Math.Max(1, Math.Abs(next)) && (!_bySpans || resolved || next == t))
                {
                    t = next;
                    settled = !_bySpans || resolved;
                    break;
                }
                t = next > Math.Min(shortOf, past) && next < Math.Max(shortOf, past) ? next : (shortOf + past) / 2;
            }
            t = Math.Clamp(t, Math.Min(ta, tb), Math.Max(ta, tb));
            if (!settled && _bySpans)
                Missed(coordinate, length, _arc[lo] + Integrate(ta, t) - coordinate);
            return t;
        }

        // Fails, as `modeling.loft-failed`, where the inversion didn't settle (60 steps, or a step rounding can't take in a cell it
        // can't resolve; decision 90247) and what it gives misses the coordinate
        // by more than 1e-9 of the length (review 1 of decision 90240, S1): a parameter so far off would make the loft
        // something else than what was asked, and its bounds measured on it a figure not about the user's loft. Where it
        // settled, the miss is the last step's, under rounding, so it isn't measured again (no cost on any ordinary loft).
        // Only on a centerline's knot-cut table, where each cell is one span (decisions 90246, 90247), not on the MostCells
        // even cells past MostCells knots: on those, as on the 32 even cells of a section or a rail, a cell may run across a
        // degree-1 rail's corner, where the table itself is off (a single rule over a kink: LoftEndsTests' rail tabulates
        // 30.55 for its 30 mm) and the inversion gives a t without settling (0.052 mm off), so a miss there isn't a sign of
        // a wrong t on the table's own terms; making it right is cutting those tables at knots (lane FA's report, 90504)
        private void Missed(double coordinate, double length, double miss)
        {
            if (Math.Abs(miss) <= 1e-9 * length)
                return;
            throw Refusal(ModelingDiagnostics.LoftFailed, string.Create(CultureInfo.InvariantCulture,
                $"The loft couldn't find where a curve it runs along reaches {coordinate:G6} of its length {length:G6}: the nearest it found misses by {Math.Abs(miss):G3}, more than 1e-9 of the length: the curve's parameter can't resolve its arc length there that finely. This is the loft's own limit."),
                [("coordinate", coordinate), ("length", length), ("miss", Math.Abs(miss))]);
        }

        /// <summary>The coordinate (arc length or parameter) of the parameter t from where the loft enters the edge.</summary>
        public double CoordinateOf(double t, LoftPairing pairing)
        {
            if (pairing == LoftPairing.Parameter)
                return Math.Abs(t - T0);
            if (EvenSpeed)
                return ArcLength * (t - T0) / (T1 - T0);
            if (_cuts is { } cuts)
            {
                // The last cell starting at or before t, the way the loft runs
                int lo = 0, hi = cuts.Length - 1;
                while (hi - lo > 1)
                {
                    var middle = (lo + hi) / 2;
                    if ((t - cuts[middle]) * (T1 - T0) >= 0)
                        lo = middle;
                    else
                        hi = middle;
                }
                return _arc![lo] + Integrate(cuts[lo], t);
            }
            var fraction = (t - T0) / (T1 - T0);
            var cell = Math.Clamp((int)Math.Floor(fraction * Cells), 0, Cells - 1);
            return _arc![cell] + Integrate(T(cell / (double)Cells), t);
        }
    }

    /// <summary>
    /// Fails, as an internal error, where a parameter the loft asks of a curve lies off its stretch [t0, t1] by more than
    /// rounding (decision 90242): a curve evaluated there is the curve extrapolated, and what the loft builds or measures on
    /// it isn't the loft's. This is how a wrong inversion of the arc length reached the frame law and hung it.
    /// </summary>
    private static void OnPiece(double t, double t0, double t1, string what)
    {
        var (lo, hi) = (Math.Min(t0, t1), Math.Max(t0, t1));
        var slack = 1e-9 * (hi - lo) + 1e-15 * Math.Max(Math.Abs(lo), Math.Abs(hi));
        if (t >= lo - slack && t <= hi + slack)
            return;
        throw Refusal(ModelingDiagnostics.LoftFailed, string.Create(CultureInfo.InvariantCulture,
            $"The loft asked for {what} at parameter {t:G17} of a curve it runs along between {lo:G17} and {hi:G17}: off the curve, so the loft would be built on it extrapolated. This is the loft's own error; please report it."),
            [("parameter", t), ("from", lo), ("to", hi)]);
    }

    /// <summary>
    /// A closed section: its edges in order, run so the loft goes round it anticlockwise about the loft's way there, with a
    /// coordinate along it (arc length or parameter) and the fraction of that coordinate round from its seam.
    /// </summary>
    private sealed class Section
    {
        public required int Index { get; init; }
        public required Shape Given { get; init; }
        public required List<Piece> Pieces { get; set; }
        /// <summary>The vertices in the wire's own order, as a caller names them.</summary>
        public required List<Vertex> Vertices { get; init; }
        public required Point3D Centroid { get; init; }
        public required Vector3D Normal { get; set; }
        /// <summary>
        /// Which way along <see cref="Normal"/> the loft lies from an end's section: +1 at the first (the loft runs on from
        /// it), −1 at the last (it arrives), 0 elsewhere. The faces a Tangent or Curvature end carries on lie the other way
        /// (decision 89729).
        /// </summary>
        public int Side { get; set; }
        /// <summary>Whether this is a Curvature end's section: the faces holding a point of it must agree in their bending
        /// across it as well as in their normals (decision 89732).</summary>
        public bool Bending { get; set; }
        public required double Flatness { get; init; }
        public required double Size { get; init; }
        /// <summary>Which of its face's holes this is (its inner wire, from 0); -1 for a section's outer wire.</summary>
        public int Hole { get; init; } = -1;
        /// <summary>
        /// An open section (decision 88003): its fractions run from its start, which is its seam, to its end, and nothing
        /// wraps round it.
        /// </summary>
        public bool Open { get; init; }
        /// <summary>An open section that is straight: it has no plane, and its normal is the loft's way square to it.</summary>
        public bool Straight { get; init; }
        public bool Reversed { get; private set; }
        /// <summary>Where the seam is, as a coordinate from the first piece's start.</summary>
        public double Seam { get; set; }
        /// <summary>
        /// The centerline's frame where it crosses the section (decision 89802): its origin on the centerline, its third axis
        /// the centerline's tangent the loft's way; null without a centerline. Sections are compared, and their seams
        /// chosen, in these frames rather than turned plane to plane.
        /// </summary>
        public Frame? CenterlineFrame { get; set; }

        /// <summary>
        /// The corner joins chosen with the section before it in the seams' carrying (review 4): the partner, and each join's
        /// point on the partner and on this section, so the pair's connectors are the match that placed the seam.
        /// </summary>
        public CornerMatch? CornerJoins { get; set; }

        // A section is planar where it is within the edges' tolerance of its plane: its cap and its normal need that
        public bool Planar => Flatness <= EdgeTolerance && !Straight;

        // The lengths round it, each way of measuring, made once (running the other way round keeps them)
        private double _arcLength = -1, _parameterLength = -1;

        /// <summary>The section's pieces replaced by the same pieces brought onto an end's faces (decision 90215): each at
        /// its own parameters, within the hold of the one it replaces, so the centre, normal, flatness and size are kept.
        /// <see cref="Vertices"/>, <see cref="Centroid"/> and <see cref="Straight"/> are left as given (review 3's N2): each is
        /// within the hold of what the moved pieces would give (a vertex connector projects the given vertex onto the moved
        /// section, landing within the vertex snap), so they are not refreshed.</summary>
        public void Moved(List<Piece> pieces)
        {
            Pieces = pieces;
            (_arcLength, _parameterLength) = (-1, -1);
        }

        public double Length(LoftPairing pairing)
        {
            if (_arcLength < 0)
                (_arcLength, _parameterLength) = (Pieces.Sum(p => p.ArcLength), Pieces.Sum(p => p.ParameterLength));
            return pairing == LoftPairing.ArcLength ? _arcLength : _parameterLength;
        }

        /// <summary>
        /// The section sampled densely, 128 points to each edge evenly in its parameter (both ends of each), with the arc
        /// length round it from the first edge's start, the unit tangent, and each point's piece and parameter: for choosing
        /// a seam, where the pairing need only be near, by cubic Hermite interpolation within each edge.
        /// </summary>
        public (double[] Along, Point3D[] Points, Vector3D[] Tangents, int[] Piece, double[] T) Samples()
        {
            const int each = 128;
            var count = Pieces.Count * (each + 1);
            var (along, points, tangents, piece, t) = (new double[count], new Point3D[count], new Vector3D[count], new int[count], new double[count]);
            int n = 0;
            double start = 0;
            for (int i = 0; i < Pieces.Count; start += Pieces[i].ArcLength, i++)
                for (int k = 0; k <= each; k++)
                {
                    var at = Pieces[i].T0 + (Pieces[i].T1 - Pieces[i].T0) * k / each;
                    (points[n], tangents[n], piece[n], t[n]) = (Pieces[i].At(at), Pieces[i].Tangent(at), i, at);
                    along[n] = start + (k == each ? Pieces[i].ArcLength : Pieces[i].CoordinateOf(at, LoftPairing.ArcLength));
                    n++;
                }
            return (along, points, tangents, piece, t);
        }

        /// <summary>Run the other way round, so the loft turns anticlockwise about its way here.</summary>
        public void Orient(Vector3D way)
        {
            if (Normal.Dot(way) >= 0)
                return;
            Pieces = [.. Enumerable.Reverse(Pieces).Select(p => p.Reversed())];
            Normal = -Normal;
            Reversed = true;
        }

        /// <summary>An open section run from its other end (decision 88003); its normal is set from the loft's way after.</summary>
        public void Reverse()
        {
            Pieces = [.. Enumerable.Reverse(Pieces).Select(p => p.Reversed())];
            Reversed = !Reversed;
        }

        /// <summary>The piece and its parameter at a coordinate from the first piece's start.</summary>
        public (int Piece, double T) Locate(double coordinate, LoftPairing pairing)
        {
            var total = Length(pairing);
            coordinate = Open ? Math.Clamp(coordinate, 0, total) : ((coordinate % total) + total) % total;
            for (int i = 0; i < Pieces.Count; i++)
            {
                var piece = Pieces[i];
                var length = pairing == LoftPairing.ArcLength ? piece.ArcLength : piece.ParameterLength;
                if (coordinate <= length || i == Pieces.Count - 1)
                    return (i, piece.TAt(Math.Min(coordinate, length), pairing));
                coordinate -= length;
            }
            throw new InvalidOperationException("A section has no pieces.");
        }

        /// <summary>The coordinate of the start of each piece: its vertices, in the loft's order round it.</summary>
        public double[] VertexCoordinates(LoftPairing pairing)
        {
            var list = new double[Pieces.Count];
            double c = 0;
            for (int i = 0; i < Pieces.Count; i++)
            {
                list[i] = c;
                c += pairing == LoftPairing.ArcLength ? Pieces[i].ArcLength : Pieces[i].ParameterLength;
            }
            return list;
        }

        /// <summary>Whether the section turns sharply at the start of each piece (a corner, not a smooth join).</summary>
        /// <summary>How many of <see cref="Corners"/> are corners, made without them.</summary>
        public int CornerCount()
        {
            var count = 0;
            for (int i = 0; i < Pieces.Count; i++)
            {
                var before = Pieces[(i + Pieces.Count - 1) % Pieces.Count];
                var here = Pieces[i];
                if ((Open && i == 0) || Angle(before.Tangent(before.T1), here.Tangent(here.T0)) > 1e-6)
                    count++;
            }
            return count;
        }

        public bool[] Corners()
        {
            var corners = new bool[Pieces.Count];
            for (int i = 0; i < Pieces.Count; i++)
            {
                var before = Pieces[(i + Pieces.Count - 1) % Pieces.Count];
                var here = Pieces[i];
                // An open section's start is an end, as hard a point as a corner
                corners[i] = (Open && i == 0) || Angle(before.Tangent(before.T1), here.Tangent(here.T0)) > 1e-6;
            }
            return corners;
        }

        /// <summary>
        /// Its smooth joins (decision 91001): the vertices of a closed section of two pieces or more where the pieces meet
        /// tangent, not at a corner, and the shape changes there: its curvature jumps (a rounded rectangle's eight, line to
        /// arc). A vertex within one curve marks nothing of the shape, only where it was cut, so isn't one: between two arcs
        /// of one circle, two lines in line, or two pieces of a spline chain continuous in curvature (review 1 of SW1, B1: a
        /// circle drawn as four arcs and one drawn as three were twisted to join their cuts). Nor is a one-piece loop's vertex.
        /// </summary>
        public bool[] SmoothJoins()
        {
            var corners = Corners();
            var joins = new bool[corners.Length];
            if (Open || Pieces.Count < 2)
                return joins;
            // The curvature is compared as a vector (its size and the way it bends), three ways: against the curvature
            // itself, where the jump must be a tenth of the larger side's or more (line to arc is the whole of it; review 2
            // of SW1, S4: a circle drawn as cubic Béziers of unequal spans jumps by about 1 % to 6 %, a near-circle oval by
            // its radii's ratio less one); against the section's size, 1e-4 of a turn's bending over the section's
            // length, a floor where both sides are near straight; and against the feature's size (review 3 of SW1, S6):
            // the jump times the shorter feature's length either side must be a degree or more, so a tangent sliver (an
            // import's gap closed by a 1 µm line between arcs, a 100 % jump) isn't a join, where a slot's or a rounded
            // rectangle's sides turn tens of degrees. A feature runs from the vertex to the next where the curvature
            // jumps by the first two tests (or a corner), whatever pieces it is drawn in, so a side cut into two lines
            // near its end is still the whole side (review 4 of SW1, S7). All three are ratios, so none moves with the
            // section's scale. A NaN (a piece with a degenerate end handle, whose curvature there is unbounded) fails
            // every `<=` and so counts, deliberately (review 3 of SW1, N4)
            var n = Pieces.Count;
            var length = Pieces.Sum(x => x.ArcLength);
            var jumps = new double[n];
            var breaks = new bool[n];
            for (int i = 0; i < n; i++)
            {
                var (before, here) = (Pieces[(i - 1 + n) % n], Pieces[i]);
                var (bendBefore, bendHere) = (Bend(before, before.T1), Bend(here, here.T0));
                jumps[i] = (bendBefore - bendHere).Magnitude;
                breaks[i] = corners[i] || (!(jumps[i] * length <= SmoothJoinJump)
                    && !(jumps[i] <= SmoothJoinShare * Math.Max(bendBefore.Magnitude, bendHere.Magnitude)));
            }
            // The feature's length after vertex i (from it to the next break) and before it (back to the one before)
            double After(int i)
            {
                var sum = 0.0;
                for (int k = 0; k < n; k++)
                {
                    sum += Pieces[(i + k) % n].ArcLength;
                    if (breaks[(i + k + 1) % n])
                        break;
                }
                return sum;
            }
            double Before(int i)
            {
                var sum = 0.0;
                for (int k = 1; k <= n; k++)
                {
                    sum += Pieces[(i - k + n) % n].ArcLength;
                    if (breaks[(i - k + n) % n])
                        break;
                }
                return sum;
            }
            for (int i = 0; i < n; i++)
                joins[i] = !corners[i] && breaks[i] && !(jumps[i] * Math.Min(Before(i), After(i)) < SmoothJoinTurn);
            return joins;
        }

        // The least jump in curvature, times the section's length, that makes a smooth join (decision 91001)
        private const double SmoothJoinJump = 2 * Math.PI * 1e-4;

        // The least jump in curvature, as a share of the larger curvature either side, that makes a smooth join (decision
        // 91001; review 2 of SW1, S4)
        private const double SmoothJoinShare = 0.1;

        // The least turn (radians) the shorter feature at a smooth join makes away from the other's curvature: a degree
        // (decision 91001; review 3 of SW1, S6; review 4, S7)
        private const double SmoothJoinTurn = Math.PI / 180;

        // A piece's curvature vector at t: towards the center of its osculating circle, one over its radius long, the same
        // whichever way its parameter runs
        private static Vector3D Bend(Piece piece, double t)
        {
            var d = piece.Curve.Derivatives(t, 2);
            var speed2 = d.FirstDerivative.Dot(d.FirstDerivative);
            return (d.SecondDerivative - d.FirstDerivative * (d.SecondDerivative.Dot(d.FirstDerivative) / speed2)) / speed2;
        }

        public double CoordinateOf(double fraction, LoftPairing pairing) => Seam + fraction * Length(pairing);

        public double FractionOf(double coordinate, LoftPairing pairing)
        {
            var f = (coordinate - Seam) / Length(pairing);
            return Open ? Math.Clamp(f, 0, 1) : f - Math.Floor(f);
        }

        public Point3D AtFraction(double fraction, LoftPairing pairing)
        {
            var (i, t) = Locate(CoordinateOf(fraction, pairing), pairing);
            return Pieces[i].At(t);
        }

        /// <summary>The coordinate of the point of the section nearest p, and how far p is from it.</summary>
        public (double Coordinate, double Distance) Project(Point3D p, LoftPairing pairing)
        {
            double bestDistance = double.PositiveInfinity, bestT = 0;
            int bestPiece = 0;
            for (int i = 0; i < Pieces.Count; i++)
            {
                var piece = Pieces[i];
                const int steps = 64;
                for (int k = 0; k <= steps; k++)
                {
                    var t = piece.T0 + (piece.T1 - piece.T0) * k / steps;
                    var d = piece.At(t).DistanceTo(p);
                    if (d < bestDistance)
                        (bestDistance, bestT, bestPiece) = (d, t, i);
                }
            }
            // Refined by Newton's method on the squared distance's derivative, kept within the edge
            var found = Pieces[bestPiece];
            var (lo, hi) = (Math.Min(found.T0, found.T1), Math.Max(found.T0, found.T1));
            var tt = bestT;
            for (int iteration = 0; iteration < 40; iteration++)
            {
                var c = found.Curve.Derivatives(tt, 2);
                var d = c.Point - p;
                var f = d.Dot(c.FirstDerivative);
                var g = c.FirstDerivative.Dot(c.FirstDerivative) + d.Dot(c.SecondDerivative);
                if (!(g > 0))
                    break;
                var next = Math.Clamp(tt - f / g, lo, hi);
                var settled = Math.Abs(next - tt) < 1e-15 * Math.Max(1, Math.Abs(tt));
                tt = next;
                if (settled)
                    break;
            }
            double before = 0;
            for (int i = 0; i < bestPiece; i++)
                before += pairing == LoftPairing.ArcLength ? Pieces[i].ArcLength : Pieces[i].ParameterLength;
            return (before + found.CoordinateOf(tt, pairing), found.At(tt).DistanceTo(p));
        }
    }

    private static double Angle(Vector3D a, Vector3D b) => Math.Atan2(a.Cross(b).Magnitude, a.Dot(b));

    /// <summary>
    /// A section as the loft reads it: its outer wire, and a face's holes (decision 88001), each its edges chained in order,
    /// closed, with its centre and normal.
    /// </summary>
    private static (Section Outer, List<Section> Holes) ReadLoops(Shape given, int index) => ReadLoops(given, index, false);

    private static (Section Outer, List<Section> Holes) ReadLoops(Shape given, int index, bool surface)
    {
        if (given.TryAs<Face>(out var face))
        {
            var inner = face.InnerWires();
            var holes = new List<Section>(inner.Count);
            for (int h = 0; h < inner.Count; h++)
                holes.Add(ReadWire(inner[h], given, index, h));
            return (ReadWire(face.OuterWire().ValueOrFailure(), given, index, -1), holes);
        }
        if (!given.TryAs(out Wire wire))
            throw new LayerArgumentException($"Section {index} is a {given.Type}, where a loft takes wires and faces.", "sections");
        return (ReadWire(wire, given, index, -1, surface), []);
    }

    /// <summary>A wire of a section as the loft reads it: its edges chained in order, closed, with its centre and normal.</summary>
    private static Section ReadWire(Wire wire, Shape given, int index, int hole, bool open = false, bool byKnots = false)
    {
        var edges = wire.OrderedEdges().ValueOrFailure().Where(e => !e.IsDegenerate).ToList();
        if (edges.Count == 0)
            throw Failures.Expected(ModelingDiagnostics.LoopNotClosed, $"Section {index + 1} has no edges, so there is nothing to loft through.", shapes: [given]);
        var pieces = new List<Piece>();
        var vertices = new List<Vertex>();
        foreach (var edge in edges)
        {
            var curve = edge.ToCurve();
            if (!edge.TryGetCurve(out var basis, out _) || basis is null)
                throw Failures.Expected(ModelingDiagnostics.LoftFailed, $"An edge of section {index + 1} has no curve.", shapes: [given]);
            var (a, b) = (curve.Range.Minimum, curve.Range.Maximum);
            var forward = edge.Orientation != Orientation.Reversed;
            var kind = curve.Kind switch
            {
                CurveKind.Line => PieceKind.Line,
                CurveKind.Circle or CurveKind.Ellipse => PieceKind.Conic,
                CurveKind.BSplineCurve or CurveKind.BezierCurve => PieceKind.Spline,
                _ => PieceKind.Other,
            };
            pieces.Add(new Piece { Edge = edge, Curve = curve, Basis = basis, Kind = kind, T0 = forward ? a : b, T1 = forward ? b : a, ByKnots = byKnots }.Measured());
            vertices.Add(forward ? edge.FirstVertex : edge.LastVertex);
        }
        // Closed: each edge ends where the next begins. A surface loft takes an open section too (decision 88003): its last
        // edge's end apart from its first's start, every other edge meeting the next
        var size0 = pieces.Max(p => p.At(p.T0).DistanceTo(pieces[0].At(pieces[0].T0)));
        var isOpen = false;
        for (int i = 0; i < pieces.Count; i++)
        {
            var next = pieces[(i + 1) % pieces.Count];
            var gap = pieces[i].At(pieces[i].T1).DistanceTo(next.At(next.T0));
            if (gap > Math.Max(1e-6, 1e-7 * size0))
            {
                if (open && i == pieces.Count - 1)
                {
                    isOpen = true;
                    continue;
                }
                throw Refusal(ModelingDiagnostics.LoopNotClosed, string.Create(CultureInfo.InvariantCulture,
                    $"Section {index + 1} isn't closed: its edge {i + 1} ends {gap:G3} mm from where the next begins, and a loft goes through closed sections only{(i == pieces.Count - 1 && !open ? "; SurfaceLoft lofts open sections into a surface" : "")}."),
                    [("section", index), ("gap", gap)], given);
            }
        }
        // An open section's end is a vertex a caller may name too
        if (isOpen)
            vertices.Add(edges[^1].Orientation != Orientation.Reversed ? edges[^1].LastVertex : edges[^1].FirstVertex);

        // The centre of the curve (by arc length), and Newell's normal of a polygon round it, 32 points to each edge
        var samples = new List<Point3D>();
        foreach (var piece in pieces)
            for (int k = 0; k < 32; k++)
                samples.Add(piece.At(piece.TAt(piece.ArcLength * k / 32, LoftPairing.ArcLength)));
        // An open section's end too, so its centre is the same run either way
        if (isOpen)
            samples.Add(pieces[^1].At(pieces[^1].T1));
        var (sx, sy, sz) = (0.0, 0.0, 0.0);
        foreach (var p in samples)
            (sx, sy, sz) = (sx + p.X, sy + p.Y, sz + p.Z);
        var centroid = new Point3D(sx / samples.Count, sy / samples.Count, sz / samples.Count);
        var newell = new Vector3D(0, 0, 0);
        for (int i = 0; i < samples.Count; i++)
            newell += (samples[i] - centroid).Cross(samples[(i + 1) % samples.Count] - centroid);
        var size = samples.Max(p => p.DistanceTo(centroid));
        // An open section closed by its chord: a straight one encloses nothing, and has no plane
        if (isOpen && !(newell.Magnitude > 1e-9 * size * size))
        {
            var chord = pieces[^1].At(pieces[^1].T1) - pieces[0].At(pieces[0].T0);
            var any = Math.Abs(chord.X) <= Math.Abs(chord.Y) && Math.Abs(chord.X) <= Math.Abs(chord.Z) ? new Vector3D(1, 0, 0) : Math.Abs(chord.Y) <= Math.Abs(chord.Z) ? new Vector3D(0, 1, 0) : new Vector3D(0, 0, 1);
            return new Section
            {
                Index = index, Given = given, Pieces = pieces, Vertices = vertices, Centroid = centroid, Normal = chord.Cross(any).Normalized(),
                Flatness = 0, Size = size, Hole = hole, Open = true, Straight = true,
            };
        }
        if (!(newell.Magnitude > 0))
            throw Failures.Expected(ModelingDiagnostics.LoopNotClosed, $"Section {index + 1} encloses nothing.", shapes: [given]);
        var normal = newell.Normalized();
        // Flatness is measured at each edge's own points too, as a section's plane must hold its edges for a cap
        var flatness = 0.0;
        foreach (var piece in pieces)
            for (int k = 0; k <= 16; k++)
                flatness = Math.Max(flatness, Math.Abs((piece.At(piece.T0 + (piece.T1 - piece.T0) * k / 16) - centroid).Dot(normal)));
        return new Section
        {
            Index = index, Given = given, Pieces = pieces, Vertices = vertices, Centroid = centroid, Normal = normal,
            Flatness = flatness, Size = size, Hole = hole, Open = isOpen,
        };
    }
}
