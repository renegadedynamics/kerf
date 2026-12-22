using Kerf.Engine.Numerics;

using System.Globalization;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    /// <summary>
    /// Where a section stands along the loft, for the measures taken along it (the overshoot and its bends): a section's
    /// center, normal and size, or a point end's tip (decision 3252), whose normal is its nose's axis where a condition
    /// rounds it, else its neighbor's, and which, sharp, is measured straight only (<see cref="Bends"/> false).
    /// </summary>
    private sealed record Station(Point3D Centroid, Vector3D Normal, double Size, bool Bends = true);

    /// <summary>
    /// The loft's point ends (decision 3252): a vertex given first or last closes the loft to a tip. A ring has no ends, and
    /// a tangent end can't be met at a point (no face holds a point's way out), so either fails with
    /// <see cref="ModelingDiagnostics.LoftOptionsConflict"/>. A point elsewhere was refused by the caller.
    /// </summary>
    private static (Point3D? Start, Point3D? End) Tips(IReadOnlyList<Shape> given, ModelLoftOptions options)
    {
        Point3D? At(int i) => given[i].TryAs<Vertex>(out var vertex) ? vertex.Point : null;
        if (options.Closed)
        {
            if (Enumerable.Range(0, given.Count).Any(i => At(i) is not null))
                throw Refusal(ModelingDiagnostics.LoftOptionsConflict,
                    "A ring has no ends, so none of its sections can be a point: open it, or give every section edges.", []);
            return (null, null);
        }
        var (start, end) = (At(0), At(given.Count - 1));
        foreach (var (tip, condition, name) in new[] { (start, options.Start, "first"), (end, options.End, "last") })
            if (tip is not null && condition is SectionCondition.Tangent or SectionCondition.Curvature)
                throw Refusal(ModelingDiagnostics.LoftOptionsConflict,
                    $"The loft's {name} section is a point, and a point has no faces for the loft to carry on from: round its nose with Perpendicular or Along, or free it.", []);
            else if (tip is not null && condition is SectionCondition.Perpendicular { Taper.Radians: not 0 })
                throw Refusal(ModelingDiagnostics.LoftOptionsConflict,
                    $"The loft's {name} section is a point, which has no edge for the loft to lean off: round its nose with Perpendicular untapered or Along, or free it.", []);
        return (start, end);
    }

    /// <summary>
    /// The options as the sections with edges take them, where the loft has a tip (decision 3252): a point section's seam
    /// passed over, and each connector's section counted among them. A connector to a point joins nothing the loft
    /// doesn't join already, so it fails with <see cref="ModelingDiagnostics.LoftOptionsConflict"/>. A point's seam that
    /// isn't the point (its vertex, or a point within 1e-7 of it) warns with <see cref="ModelingDiagnostics.LoftSeamIgnored"/>.
    /// </summary>
    private static ModelLoftOptions TipOptions(ModelLoftOptions options, int first, int k, int count, Point3D? start, Point3D? end)
    {
        if (!options.Seams.IsEmpty)
            foreach (var (tip, s) in new[] { (start, 0), (end, count - 1) })
                if (tip is { } t && options.Seams[s] is not SectionPoint.Vertex { Index: 0 }
                    && !(options.Seams[s] is SectionPoint.Near near && near.Point.DistanceTo(t) <= 1e-7 * Math.Max(1, Math.Abs(t.X) + Math.Abs(t.Y) + Math.Abs(t.Z))))
                    WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftSeamIgnored, string.Create(CultureInfo.InvariantCulture,
                        $"Section {s + 1} is a point, so it has no seam to place: the seam given for it, which isn't the point, is passed over. Give the point itself (SectionPoint.Vertex(0)) to say nothing."))
                        .WithValue("section", s));
        foreach (var connector in options.Connectors)
            if ((connector.Section == 0 && first == 1) || (connector.Section == count - 2 && first + k < count))
                throw Refusal(ModelingDiagnostics.LoftOptionsConflict, string.Create(CultureInfo.InvariantCulture,
                    $"A connector from section {connector.Section + 1} joins a point section, where every point of the section beside it runs to the tip already: give connectors between sections with edges."),
                    [("section", connector.Section)]);
        return options with
        {
            Seams = options.Seams.IsEmpty ? [] : [.. options.Seams.Skip(first).Take(k)],
            Connectors = [.. options.Connectors.Select(x => x with { Section = x.Section - first })],
        };
    }

    /// <summary>
    /// A column with its point ends' curves (decision 3252): each the neighbor's compatible curve with every pole at the tip,
    /// keeping the neighbor's weights, so the loft's rulings to the tip are its iso-lines and a nose's row is exact.
    /// </summary>
    private static void WithTips(Column column, Point3D? start, Point3D? end)
    {
        static HCurve At(HCurve neighbor, Point3D tip) =>
            new(neighbor.Degree, [.. neighbor.Knots], [.. neighbor.Poles.Select(h => H4.Of(tip, h.W))]);
        var curves = new List<HCurve>(column.Curves.Length + 2);
        if (start is { } s)
            curves.Add(At(column.Curves[0], s));
        curves.AddRange(column.Curves);
        if (end is { } e)
            curves.Add(At(column.Curves[^1], e));
        column.Curves = [.. curves];
    }

    /// <summary>
    /// A rounded nose's axis at a point end (decision 3253), from its condition: <see cref="SectionCondition.Perpendicular"/>
    /// takes the loft's way at the tip (from the neighbor's center to the tip, the loft's way round), <see cref="SectionCondition.Along"/>
    /// its direction, which must run the loft's way (<see cref="ModelingDiagnostics.LoftDirectionNotAlong"/>). The neighbor
    /// seen along the axis must wind once round the tip, anticlockwise as the loft runs round it, else the nose would
    /// fold (<see cref="ModelingDiagnostics.LoftNoseOffAxis"/>). Returns the axis and the neighbor's mean distance from it.
    /// </summary>
    private static (Vector3D Axis, double Reach) NoseAxis(Point3D tip, Section neighbor, int s, bool atEnd, SectionCondition condition, Shape given)
    {
        var way = atEnd ? tip - neighbor.Centroid : neighbor.Centroid - tip;
        var axis = condition is SectionCondition.Along along ? along.Direction.Normalized() : way.Normalized();
        if (condition is SectionCondition.Along)
        {
            var cosine = axis.Dot(way.Normalized());
            if (!(cosine >= 1e-3))
                throw Refusal(ModelingDiagnostics.LoftDirectionNotAlong, string.Create(CultureInfo.InvariantCulture,
                    $"The nose's axis asked at the point {(atEnd ? "ending" : "starting")} the loft {(cosine < 0 ? "points back against the loft's way there" : "lies square to the loft's way there")} (its cosine with the way from the neighboring section to the tip is {cosine:G3}), so the loft can't round its nose about it."),
                    [("section", s), ("cosine", cosine)], given);
        }
        // The neighbor at even steps of arc length round each edge, seen along the axis from the tip
        var e1 = (Math.Abs(axis.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Cross(axis).Normalized();
        var e2 = axis.Cross(e1);
        var seen = new List<(double X, double Y)>();
        foreach (var piece in neighbor.Pieces)
            for (int i = 0; i < 32; i++)
            {
                var d = piece.At(piece.TAt(piece.ArcLength * i / 32, LoftPairing.ArcLength)) - tip;
                seen.Add((d.Dot(e1), d.Dot(e2)));
            }
        // An open section is closed by its chord, end to start, for the winding: the tip mustn't lie on it either (where it
        // did, which way it turned round would be left to rounding)
        if (neighbor.Open)
        {
            var last = neighbor.Pieces[^1];
            var d = last.At(last.TAt(last.ArcLength, LoftPairing.ArcLength)) - tip;
            seen.Add((d.Dot(e1), d.Dot(e2)));
        }
        double turned = 0, reach = 0, nearest = double.PositiveInfinity;
        for (int i = 0; i < seen.Count; i++)
        {
            var (a, b) = (seen[i], seen[(i + 1) % seen.Count]);
            turned += Math.Atan2(a.X * b.Y - a.Y * b.X, a.X * b.X + a.Y * b.Y);
            var r = Math.Sqrt(a.X * a.X + a.Y * a.Y);
            (reach, nearest) = (reach + r, Math.Min(nearest, r));
            if (neighbor.Open && i == seen.Count - 1)
            {
                // The chord's nearest point to the tip
                var (gx, gy) = (b.X - a.X, b.Y - a.Y);
                var t = Math.Clamp(-(a.X * gx + a.Y * gy) / Math.Max(gx * gx + gy * gy, double.Epsilon), 0, 1);
                var (cx, cy) = (a.X + t * gx, a.Y + t * gy);
                nearest = Math.Min(nearest, Math.Sqrt(cx * cx + cy * cy));
            }
        }
        reach /= seen.Count;
        var winding = turned / (2 * Math.PI);
        if (!(Math.Abs(winding - 1) < 0.5) || !(nearest > 1e-6 * Math.Max(1, neighbor.Size)))
            throw Refusal(ModelingDiagnostics.LoftNoseOffAxis, string.Create(CultureInfo.InvariantCulture,
                $"Seen along the nose's axis from the point {(atEnd ? "ending" : "starting")} the loft, the section beside it {(nearest > 1e-6 * Math.Max(1, neighbor.Size) ? $"winds {Math.Round(winding)} times round the tip, not once" : (neighbor.Open ? "passes through the tip, or its chord, which closes it, does" : "passes through the tip"))}, so a nose rounded about that axis would fold: move the tip over the section, or free it for a sharp tip."),
                [("section", s), ("winding", Math.Round(winding))], given);
        return (axis, reach);
    }

    /// <summary>
    /// A rounded nose's derivative row at a point end (decision 3253): D_i = c·Proj⊥d(w_i·T − A_i) at an end tip, its
    /// negative at a start tip, with A_i and w_i the neighbor's poles and weights and no weight component. Linear in the
    /// poles, so S_v there is exactly c·Proj⊥d(T − S_neighbor(u)): square to the axis everywhere round, the limit normal the
    /// axis. c = weight/Δv, Δv the tip's span along the loft's v: across that span alone S_v is then weight·(T − S) seen
    /// square to the axis, so weight 1 arrives at the tip at the speed of the section's own size round the axis, whatever
    /// the nose's height (decision 3254), where the loft's whole length would swell a tall nose far past its section.
    /// </summary>
    private static void TipConditions(Column[] columns, int s, int neighbor, Point3D tip, Vector3D axis, double weight, double span)
    {
        var c = weight / span * (s == 0 ? -1 : 1);
        foreach (var column in columns)
        {
            if (column.Derivatives.Length == 0)
                column.Derivatives = new H4[]?[column.Curves.Length];
            column.Derivatives[s] = [.. column.Curves[neighbor].Poles.Select(h =>
            {
                var d = h.W * (tip - new Point3D(0, 0, 0)) - h.Spatial;
                d -= axis * d.Dot(axis);
                return H4.OfVector(c * d);
            })];
        }
    }

    /// <summary>
    /// How the loft meets a point end (decision 3253): with a rounded nose, the largest angle between the surface's limit
    /// normal at the tip (from S_uv × S_v there, S_u vanishing) and the nose's axis, at nine points across each face; both
    /// of the report's angles are it. A sharp tip has no plane: both null.
    /// </summary>
    private static (LoftReport.EndReport Report, double? Asked) TipReport(SectionCondition asked, Column[] columns, double v, Point3D tip, Vector3D? axis)
    {
        if (axis is not { } d)
            return (new LoftReport.EndReport(asked, null, null) { Weight = WeightOf(asked) }, null);
        double off = 0;
        foreach (var column in columns)
            for (int m = 0; m <= 8; m++)
            {
                var n = TipNormal(column.Grid, column.Basis, column.VBasis, m / 8.0, v, tip);
                var angle = Math.Atan2(n.Cross(d).Magnitude, Math.Abs(n.Dot(d)));
                off = Math.Max(off, double.IsFinite(angle) ? angle : double.PositiveInfinity);
            }
        var degrees = off * 180 / Math.PI;
        var at = double.IsFinite(degrees) ? Kerf.Geometry.Angle.FromDegrees(degrees) : (Kerf.Geometry.Angle?)null;
        return (new LoftReport.EndReport(asked, at, at) { Weight = WeightOf(asked) }, degrees);
    }

    /// <summary>
    /// The surface's limit normal at a tip's row, along the ruling at u: with G = A − wT, zero along the row with G_u, the
    /// limit of S_u/(1 − v) is −(G_uv·w − G_v·w_u)/w², and S_v is G_v/w, so the normal is along (G_uv·w − G_v·w_u) × G_v.
    /// </summary>
    private static Vector3D TipNormal(H4[,] grid, LoftBasis uBasis, LoftBasis vBasis, double u, double v, Point3D tip)
    {
        var (us, vs) = (uBasis.Span(u), vBasis.Span(v));
        var du = uBasis.Derivatives(us, u, 1);
        var dv = vBasis.Derivatives(vs, v, 1);
        H4 h = default, hu = default, hv = default, huv = default;
        for (int a = 0; a <= uBasis.Degree; a++)
            for (int b = 0; b <= vBasis.Degree; b++)
            {
                var pole = grid[us - uBasis.Degree + a, vs - vBasis.Degree + b];
                h += (du[0, a] * dv[0, b]) * pole;
                hu += (du[1, a] * dv[0, b]) * pole;
                hv += (du[0, a] * dv[1, b]) * pole;
                huv += (du[1, a] * dv[1, b]) * pole;
            }
        var t = tip - new Point3D(0, 0, 0);
        var gv = hv.Spatial - hv.W * t;
        var guv = huv.Spatial - huv.W * t;
        return (h.W * guv - hu.W * gv).Cross(gv);
    }

    private sealed partial class Patch
    {
        /// <summary>The loft's start tip where this patch's row v = 0 is it (decision 3252), every pole there the tip.</summary>
        public Point3D? StartTip { get; init; }

        /// <summary>The loft's end tip where this patch's row v = 1 is it.</summary>
        public Point3D? EndTip { get; init; }

        /// <summary>
        /// A point of a neighboring column closed to it (decision 3286) on this patch's edge: the patches either side of
        /// that column meet there, and only there, so they are parted by their directions from it.
        /// </summary>
        public Point3D? Corner { get; init; }

        /// <summary>The middle point two points close to (decision 3286) that this patch reaches, as a tip or at a corner; none elsewhere.</summary>
        public Point3D? MiddlePoint() => Corner ?? (StartTip is { } s && V0 > 1e-12 ? s : EndTip is { } e && V1 < 1 - 1e-12 ? e : null);

        /// <summary>
        /// The proof at a point end (decision 3252). The tip's row is T with the neighbor's weights, so A − wT = (1 − v)·Hh
        /// exactly at an end tip (v·Hh at a start), Hh_ij = q/(q − j)·(A_ij − w_ij T) of degree (p, q − 1), and S − T = (1 − v)·Hh/w:
        /// S_u = (1 − v)·(Hh_u·w − Hh·w_u)/w². That numerator's control vectors (degree (2p − 1, 2q − 1), the product rule as
        /// in <see cref="Numerator"/>) bound S_u's direction off the tip and its limit on it; S_v's cone is as everywhere.
        /// Proved, the normal is non-zero off the tip and its limit non-zero along every ruling: a proper pinch, not a fold.
        /// A patch that reaches both tips (a lens of one span) is halved first.
        /// </summary>
        private bool ProvedAtTip()
        {
            if (StartTip is not null && EndTip is not null)
                return false;
            Span<Vector3D> hh = stackalloc Vector3D[(P + 1) * Q];
            Factored(hh);
            Span<Vector3D> cu = stackalloc Vector3D[2 * P * 2 * Q];
            TipNumerator(hh, cu);
            Span<Vector3D> av = stackalloc Vector3D[(P + 1) * Q];
            Span<double> wv = stackalloc double[(P + 1) * Q];
            Difference(false, av, wv);
            var rational = false;
            foreach (var h in Poles)
                rational |= h.W != Poles[0, 0].W;
            (Vector3D Axis, double Spread)? v;
            // Kerf (decision 98202): each control vector widened by its rigorous bound's angle, the test bounded
            var boundV = VectorBound(false, rational);
            if (rational)
            {
                Span<Vector3D> cv = stackalloc Vector3D[(2 * P + 1) * 2 * Q];
                Numerator(av, wv, P, Q - 1, cv);
                v = Cone(cv, 2 * P + 1, 2 * Q, boundV.Fixed, boundV.PerLength);
            }
            else
                v = Cone(av, P + 1, Q, boundV.Fixed, boundV.PerLength);
            var tipBound = TipBounds(hh).Numerator;
            if (Cone(cu, 2 * P, 2 * Q, tipBound, 2 * ProofRounding.U) is not { } u || v is not { } cv1)
                return false;
            return Transverse(u, cv1);
        }

        public void FactoredFor(Span<Vector3D> hh) => Factored(hh);

        /// <summary>
        /// Decision 99001: the patch's directions from a point T, X − W·T of each of its homogeneous poles, with a bound,
        /// each coordinate, on each one's distance from the exact pole's: the poles' own (E_X + E_W·|T|, decision 98205's
        /// ρ and S) and the vector's two roundings (γ_2 of |X| + W·|T|). Where the patch reaches T (<paramref name="reaches"/>)
        /// its row there is left out: those vanish, and the rest are Hh's control vectors (decision 3252) over their
        /// positive factors q/(q − j), so span the same cone. Null where the patch can't be read.
        /// </summary>
        internal (Vector3D[] Vectors, double[] Errors)? DirectionsFrom(Point3D tip, bool reaches)
        {
            if (!Sizes(out var heaviest, out _))
                return null;
            var (ew, ex) = Bounds(heaviest);
            if (!double.IsFinite(ex))
                return null;
            var t = tip - new Point3D(0, 0, 0);
            var tipSize = Math.Max(Math.Abs(t.X), Math.Max(Math.Abs(t.Y), Math.Abs(t.Z)));
            var data = ProofRounding.AddUp(ex, ProofRounding.MulUp(ew, tipSize));
            // The tip's row: v = 1 at an end tip, v = 0 at a start
            int skip = !reaches ? -1 : EndTip == tip ? Q : 0;
            var vectors = new Vector3D[(P + 1) * (skip < 0 ? Q + 1 : Q)];
            var errors = new double[vectors.Length];
            int k = 0;
            for (int i = 0; i <= P; i++)
                for (int j = 0; j <= Q; j++)
                {
                    if (j == skip)
                        continue;
                    var h = Poles[i, j];
                    vectors[k] = h.Spatial - h.W * t;
                    var size = Math.Max(Math.Abs(h.X), Math.Max(Math.Abs(h.Y), Math.Abs(h.Z)));
                    errors[k++] = ProofRounding.AddUp(data, ProofRounding.MulUp(ProofRounding.Gamma(2), ProofRounding.AddUp(size, ProofRounding.MulUp(h.W, tipSize))));
                }
            return (vectors, errors);
        }

        // Hh's control vectors, (P + 1) by Q, row by row: the tip's factor taken out
        private void Factored(Span<Vector3D> hh)
        {
            var atEnd = EndTip is not null;
            var t = (atEnd ? EndTip!.Value : StartTip!.Value) - new Point3D(0, 0, 0);
            for (int i = 0; i <= P; i++)
                for (int j = 0; j < Q; j++)
                {
                    var (jj, f) = atEnd ? (j, (double)Q / (Q - j)) : (j + 1, (double)Q / (j + 1));
                    var h = Poles[i, jj];
                    hh[i * Q + j] = f * (h.Spatial - h.W * t);
                }
        }

        // Hh_u·w − Hh·w_u as a Bézier patch of degree (2P − 1, 2Q − 1), 2P by 2Q control vectors
        private void TipNumerator(ReadOnlySpan<Vector3D> hh, Span<Vector3D> result)
        {
            var (du, dv) = (2 * P - 1, 2 * Q - 1);
            result.Clear();
            // Hh_u (P − 1, Q − 1) times w (P, Q)
            for (int i1 = 0; i1 < P; i1++)
                for (int j1 = 0; j1 < Q; j1++)
                {
                    var d = P * (hh[(i1 + 1) * Q + j1] - hh[i1 * Q + j1]);
                    for (int i2 = 0; i2 <= P; i2++)
                        for (int j2 = 0; j2 <= Q; j2++)
                        {
                            var scale = Binomials.Of(P - 1, i1) * Binomials.Of(P, i2) / Binomials.Of(du, i1 + i2)
                                        * Binomials.Of(Q - 1, j1) * Binomials.Of(Q, j2) / Binomials.Of(dv, j1 + j2);
                            result[(i1 + i2) * (dv + 1) + j1 + j2] += scale * Poles[i2, j2].W * d;
                        }
                }
            // less Hh (P, Q − 1) times w_u (P − 1, Q)
            for (int i1 = 0; i1 <= P; i1++)
                for (int j1 = 0; j1 < Q; j1++)
                    for (int i2 = 0; i2 < P; i2++)
                        for (int j2 = 0; j2 <= Q; j2++)
                        {
                            var scale = Binomials.Of(P, i1) * Binomials.Of(P - 1, i2) / Binomials.Of(du, i1 + i2)
                                        * Binomials.Of(Q - 1, j1) * Binomials.Of(Q, j2) / Binomials.Of(dv, j1 + j2);
                            var wu = P * (Poles[i2 + 1, j2].W - Poles[i2, j2].W);
                            result[(i1 + i2) * (dv + 1) + j1 + j2] -= scale * wu * hh[i1 * Q + j1];
                        }
        }

        /// <summary>
        /// The point and derivatives the sampled fold check compares (<see cref="Folds"/>): at a tip, S_u with the tip's
        /// factor taken out, (Hh_u·w − Hh·w_u)/w², which has S_u's direction off the tip and its limit on it.
        /// </summary>
        private (Point3D S, Vector3D Su, Vector3D Sv) Sampled(double s, double t)
        {
            var made = Derivatives(s, t);
            if (StartTip is null && EndTip is null || StartTip is not null && EndTip is not null)
                return made;
            Span<Vector3D> hh = stackalloc Vector3D[(P + 1) * Q];
            Factored(hh);
            Span<double> bu = stackalloc double[P + 1], du = stackalloc double[P + 1];
            Span<double> bv = stackalloc double[Q + 1], dv = stackalloc double[Q + 1];
            Span<double> bh = stackalloc double[Q], dh = stackalloc double[Q];
            Bernstein(P, s, bu, du);
            Bernstein(Q, t, bv, dv);
            Bernstein(Q - 1, t, bh, dh);
            double w = 0, wu = 0;
            for (int i = 0; i <= P; i++)
                for (int j = 0; j <= Q; j++)
                    (w, wu) = (w + bu[i] * bv[j] * Poles[i, j].W, wu + du[i] * bv[j] * Poles[i, j].W);
            var (g, gu) = (new Vector3D(0, 0, 0), new Vector3D(0, 0, 0));
            for (int i = 0; i <= P; i++)
                for (int j = 0; j < Q; j++)
                    (g, gu) = (g + (bu[i] * bh[j]) * hh[i * Q + j], gu + (du[i] * bh[j]) * hh[i * Q + j]);
            return (made.S, (w * gu - wu * g) / (w * w), made.Sv);
        }
    }

    /// <summary>
    /// Two patches near a point end that don't touch, parted by their directions from the tip (decision 3252): every point
    /// of a patch lies along a positive combination of its direction vectors from T (Hh's control vectors where it reaches
    /// the tip, else w·(P − T) of its poles), so where the two cones are disjoint (their axes further apart than their
    /// spreads, or a plane through T square to the axes' difference between them) no point but T is common, and T is the
    /// tip every patch there meets at. Otherwise, the patch whose directions spread more and the side that spreads them
    /// most, to be halved. Decision 99001: each test bounds its rounding, every vector taken within its bound of the
    /// exact (the cones' spreads widened by each vector's slack, the axes' angle bounded below, each plane's side bounded
    /// by <see cref="DotLow"/> and <see cref="DotHigh"/>); 0.12.1's tests are kept as floors.
    /// </summary>
    private static (bool Parted, Patch Halve, bool InU) ApartFromTip(Patch a, Patch b, Point3D tip)
    {
        var da = DirectionCone(a, tip);
        var db = DirectionCone(b, tip);
        if (da.Cone is { } x && db.Cone is { } y)
        {
            if (Angle(x.Axis, y.Axis) > x.Spread + y.Spread + 1e-9
                && ProofRounding.Down(ProofRounding.Down(AngleDown(x.Axis, y.Axis) - x.Spread) - y.Spread) > 1e-9)
                return (true, a, true);
            var normal = x.Axis - y.Axis;
            if (normal.Magnitude > 0)
            {
                normal = normal.Normalized();
                double lowA = double.MaxValue, highB = double.MinValue;
                foreach (var h in da.Vectors!)
                    lowA = Math.Min(lowA, h.Dot(normal) / h.Magnitude);
                foreach (var h in db.Vectors!)
                    highB = Math.Max(highB, h.Dot(normal) / h.Magnitude);
                if (lowA > 1e-12 && highB < -1e-12 && Parts(normal, da, db))
                    return (true, a, true);
            }
            // Beside a column closed to a point the two meet it from either side of that column's narrow fan, where
            // neither the axes nor their difference part them: a plane through T holding one direction of each (or two of
            // either) does, where any does, the cones being polyhedral (review 2)
            if ((a.Corner == tip || b.Corner == tip) && Separated(da, db))
                return (true, a, true);
        }
        var wider = (da.Cone?.Spread ?? Math.PI) >= (db.Cone?.Spread ?? Math.PI) ? a : b;
        var (u0, u1) = wider.Split(true);
        var (v0, v1) = wider.Split(false);
        double Spread(Patch p) => DirectionCone(p, tip).Cone?.Spread ?? Math.PI;
        return (false, wider, Math.Max(Spread(u0), Spread(u1)) <= Math.Max(Spread(v0), Spread(v1)));
    }

    // Decision 99001: whether n parts the two sets' exact vectors strictly, every one of a's on its positive side and every
    // one of b's on its negative, each within its bound of the computed: the exact cones then meet only at the origin
    private static bool Parts(Vector3D n, TipDirections a, TipDirections b)
    {
        for (int k = 0; k < a.Vectors!.Length; k++)
            if (!(DotLow(n, a.Vectors[k], a.Errors![k]) > 0))
                return false;
        for (int k = 0; k < b.Vectors!.Length; k++)
            if (!(DotHigh(n, b.Vectors[k], b.Errors![k]) < 0))
                return false;
        return true;
    }

    // Whether the cones the two sets span meet only at the origin: some plane through it has one set on one side and the
    // other on the other. Two polyhedral cones so parted are parted by a plane spanned by two of their vectors, on which
    // only those lie; so each such plane is tried, the vectors on it allowed where they leave the cones apart there (all
    // from one set, or one direction from each, not the same). Decision 99001: a plane found so is then tilted, by a few
    // small multiples of the difference of the two sets' units on it, until it parts the exact vectors strictly (Parts):
    // the plane itself, holding vectors to rounding, parts nothing for sure. Two pointed polyhedral cones that meet only at
    // the origin are always parted strictly so (A − B is then a pointed cone), so the tilt loses nothing but slivers
    // under the rounding.
    private static bool Separated(TipDirections da, TipDirections db)
    {
        const double on = 1e-12;
        var (a, b) = (da.Vectors!, db.Vectors!);
        var ua = a.Select(x => x / x.Magnitude).ToArray();
        var ub = b.Select(x => x / x.Magnitude).ToArray();
        var all = ua.Concat(ub).ToArray();
        for (int i = 0; i < all.Length; i++)
            for (int j = i + 1; j < all.Length; j++)
            {
                var n = all[i].Cross(all[j]);
                if (!(n.Magnitude > 1e-9))
                    continue;
                n = n / n.Magnitude;
                foreach (var sign in new[] { 1.0, -1.0 })
                {
                    var parted = true;
                    var (onA, onB) = (new List<Vector3D>(), new List<Vector3D>());
                    foreach (var x in ua)
                    {
                        var d = sign * n.Dot(x);
                        if (d < -on) { parted = false; break; }
                        if (d <= on)
                            onA.Add(x);
                    }
                    if (!parted)
                        continue;
                    foreach (var x in ub)
                    {
                        var d = sign * n.Dot(x);
                        if (d > on) { parted = false; break; }
                        if (d >= -on)
                            onB.Add(x);
                    }
                    if (!parted)
                        continue;
                    // On the plane: where both sets have vectors, one ray of each, not the same ray
                    bool OneRay(List<Vector3D> list) => list.All(x => x.Cross(list[0]).Magnitude <= 1e-9 && x.Dot(list[0]) > 0);
                    if (onA.Count == 0 || onB.Count == 0 || (OneRay(onA) && OneRay(onB) && !(onA[0].Cross(onB[0]).Magnitude <= 1e-9 && onA[0].Dot(onB[0]) > 0)))
                    {
                        var tilt = new Vector3D(0, 0, 0);
                        foreach (var x in onA)
                            tilt += x;
                        foreach (var x in onB)
                            tilt -= x;
                        var normal = sign * n;
                        if (Parts(normal, da, db))
                            return true;
                        if (tilt.Magnitude > 0)
                            foreach (var by in (ReadOnlySpan<double>)[1e-9, 1e-7, 1e-5, 1e-3])
                                if (Parts(normal + by * tilt, da, db))
                                    return true;
                    }
                }
            }
        return false;
    }

    /// <summary>A patch's directions from a tip, each with its bound (decision 99001), and the cone they span.</summary>
    private readonly record struct TipDirections((Vector3D Axis, double Spread)? Cone, Vector3D[]? Vectors, double[]? Errors);

    // A patch's directions from a tip and the cone they span (no right-angle limit but a half turn's); null where one vanishes.
    // Decision 99001: each vector within its bound of the exact (DirectionsFrom), the spread widened by each one's slack and
    // bounded upward (0.12.1's own spread a floor), no cone where a vector's bound reaches a quarter of its length (its
    // direction unknown). Beside a column closed to a point, a pole within 1e-12 of the largest direction of the point is
    // the point, identified so as the topology has it (the faces meet there), and adds no direction: a stated step of the
    // model (as decision 98201's pole rows), not a rounding.
    private static TipDirections DirectionCone(Patch p, Point3D tip)
    {
        if (p.StartTip is not null && p.EndTip is not null)
            return default;
        var reaches = p.EndTip == tip || p.StartTip == tip;
        if (p.DirectionsFrom(tip, reaches) is not { } made)
            return default;
        var (vectors, errors) = made;
        // A pole at the point itself (a corner of a patch beside a column closed to it) adds no direction: it is left out
        var largest = 0.0;
        foreach (var x in vectors)
            largest = Math.Max(largest, x.Magnitude);
        if (!reaches)
        {
            var kept = Enumerable.Range(0, vectors.Length).Where(k => !(vectors[k].Magnitude <= 1e-12 * largest)).ToArray();
            (vectors, errors) = ([.. kept.Select(k => vectors[k])], [.. kept.Select(k => errors[k])]);
        }
        var sum = new Vector3D(0, 0, 0);
        foreach (var x in vectors)
        {
            if (!(x.Magnitude > 0))
                return default;
            sum += x / x.Magnitude;
        }
        if (!(sum.Magnitude > 0))
            return new TipDirections(null, vectors, errors);
        var axis = sum / sum.Magnitude;
        double spread = 0;
        for (int k = 0; k < vectors.Length; k++)
        {
            var length = vectors[k].Magnitude;
            // The vector's bound (√3 its coordinates') and its unit's rounding (2u of its length)
            var slack = Slack(ProofRounding.AddUp(ProofRounding.MulUp(Root3, errors[k]), ProofRounding.MulUp(2 * ProofRounding.U, length)), length);
            if (!(slack >= 0))
                return new TipDirections(null, vectors, errors);
            spread = Math.Max(spread, Math.Max(Angle(axis, vectors[k]), ProofRounding.AddUp(AngleUp(axis, vectors[k] / length), slack)));
        }
        return new TipDirections(spread < Math.PI / 2 ? (axis, spread) : null, vectors, errors);
    }
}
