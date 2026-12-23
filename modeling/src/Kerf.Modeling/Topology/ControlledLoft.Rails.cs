using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

// A loft's rails (decisions 3281 to 3283, 3287): where each crosses the sections, how the loft's v runs along
// it, and the loft's faces beside it made from the loft without rails by each rail's map, a complex multiplier about the
// sections' centers in the plane square to the loft's axis (a swung surface, exactly: no fitting).
internal static partial class ControlledLoft
{
    // How near a rail must pass a section (as a share of the section's size, at least 1e-6 mm), as a point given on one
    private const double RailOnSection = 1e-6;
    // How near a rail must meet a section's curve for the loft to pass through both (the edges' tolerance, halved)
    private static double RailMeets => EdgeTolerance / 2;

    /// <summary>One rail as the loft reads it: its pieces (exact curves, each on [0, 1]) run the loft's way, its parameter
    /// t running from 0 to the number of pieces, and where it crosses each section along the loft.</summary>
    private sealed class RailPath
    {
        public required int Index { get; init; }
        public required LoftRail Given { get; init; }
        public required List<HCurve> Pieces { get; set; }
        /// <summary>Its parameter at each section along the loft (a point section's too).</summary>
        public double[] At { get; set; } = [];
        public Point3D[] Crossings { get; set; } = [];
        public bool TrimmedStart { get; set; }
        public bool TrimmedEnd { get; set; }
        /// <summary>The joins between its pieces strictly between its first and last crossings, by parameter.</summary>
        public List<double> Joins { get; } = [];
        /// <summary>v to its parameter, and the factor its homogeneous point is scaled by there (a Möbius map's), and where
        /// along v the map's pieces end (a cut, its faces' rows).</summary>
        public Func<double, (double T, double Scale)> Phi { get; set; } = null!;
        public List<double> Cuts { get; } = [];
        public int Degree => Pieces.Max(p => p.Degree);
        public bool Rational { get; set; }
        public double CurvatureJump { get; set; }
        public bool Fitted { get; set; }
        /// <summary>The rail as drawn, where it was fitted (its pieces then the fit's): what its deviation is measured against.</summary>
        public RailPath? Drawn { get; set; }
        /// <summary>The v of each knot of its pieces within the loft, with its multiplicity's continuity, through Phi.</summary>
        public List<(double V, int Continuity)> Knots { get; } = [];

        public H4 Hom(double t)
        {
            var n = Pieces.Count;
            var k = Math.Clamp((int)Math.Floor(t), 0, n - 1);
            return Pieces[k].Evaluate(Math.Clamp(t - k, 0, 1));
        }

        public Point3D Point(double t) => Hom(t).Point;

        public Vector3D Tangent(double t)
        {
            var n = Pieces.Count;
            var k = Math.Clamp((int)Math.Floor(t), 0, n - 1);
            return Pieces[k].TangentAt(Math.Clamp(t - k, 0, 1));
        }

        public H4 AtV(double v)
        {
            var (t, scale) = Phi(v);
            return scale * Hom(t);
        }

        /// <summary>Phi's parameter and its first and second derivatives in v, one-sided inward at an end: exact, as Phi is
        /// affine, a Möbius map, or the identity of a fit.</summary>
        public Func<double, (double T, double D1, double D2)> PhiJet { get; set; } = null!;

        /// <summary>
        /// Its point and first and second derivatives along the loft's v at an end (x 0 or 1), taken analytically (review 5,
        /// S3; decision 3266): the piece's homogeneous derivatives at Phi's parameter, one-sided inward, made Cartesian
        /// (C' = (A' − w′C)/w, C'' = (A'' − 2w′C' − w″C)/w) and carried through Phi (D1 = C'·t', D2 = C''·t'² + C'·t'').
        /// Nothing is differenced, so far from the origin it is as exact as near it.
        /// </summary>
        public (Point3D P, Vector3D D1, Vector3D D2) Jet(double x)
        {
            var (t, t1, t2) = PhiJet(x);
            var n = Pieces.Count;
            var inward = x < 0.5;
            // The piece the loft runs into: at a join the one inside the loft
            var k = inward ? Math.Clamp((int)Math.Floor(t), 0, n - 1) : Math.Clamp((int)Math.Ceiling(t) - 1, 0, n - 1);
            var u = Math.Clamp(t - k, 0, 1);
            var piece = Pieces[k];
            H4 h, d1, d2;
            if (!inward && u > 0 && u < 1 && piece.Knots.Any(knot => knot == u))
            {
                // At an inner knot, from the side before it: the piece run backwards, whose span there is the one before
                var reversed = new HCurve(piece.Degree, [.. Enumerable.Reverse(piece.Knots).Select(knot => 1 - knot)], [.. Enumerable.Reverse(piece.Poles)]);
                (h, d1, d2) = (reversed.Evaluate(1 - u), -1 * reversed.Evaluate(1 - u, 1), reversed.Evaluate(1 - u, 2));
            }
            else
                (h, d1, d2) = (piece.Evaluate(u), piece.Evaluate(u, 1), piece.Evaluate(u, 2));
            var c = h.Spatial / h.W;
            var c1 = (d1.Spatial - d1.W * c) / h.W;
            var c2 = (d2.Spatial - 2 * d1.W * c1 - d2.W * c) / h.W;
            return (h.Point, t1 * c1, t1 * t1 * c2 + t2 * c1);
        }
    }

    /// <summary>
    /// A smooth function's first and second derivatives at an end of [0, 1] (x 0 or 1), from the degree-6 polynomial
    /// through seven of its points h apart, one side of the end, inward (decision 3266): exact for a polynomial of that
    /// degree, and within about 1e-11 for a smooth one at h a hundredth of the run it is smooth over.
    /// </summary>
    private static (Vector3D D1, Vector3D D2) EndDerivatives(Func<double, Point3D> at, double x, double h)
    {
        const int n = 7;
        var direction = x == 0 ? 1.0 : -1.0;
        var points = Enumerable.Range(0, n).Select(k => at(x + direction * k * h)).ToArray();
        // Taylor coefficients c_j (f(kh) = Σ c_j k^j) from the Vandermonde system, by elimination
        var m = new double[n, n + 3];
        for (int k = 0; k < n; k++)
        {
            for (int j = 0; j < n; j++)
                m[k, j] = Math.Pow(k, j);
            (m[k, n], m[k, n + 1], m[k, n + 2]) = (points[k].X - points[0].X, points[k].Y - points[0].Y, points[k].Z - points[0].Z);
        }
        for (int c = 0; c < n; c++)
        {
            var pivot = Enumerable.Range(c, n - c).MaxBy(r => Math.Abs(m[r, c]));
            for (int j = 0; j < n + 3; j++)
                (m[c, j], m[pivot, j]) = (m[pivot, j], m[c, j]);
            for (int r = 0; r < n; r++)
            {
                if (r == c)
                    continue;
                var f = m[r, c] / m[c, c];
                for (int j = c; j < n + 3; j++)
                    m[r, j] -= f * m[c, j];
            }
        }
        Vector3D Coefficient(int j) => new Vector3D(m[j, n], m[j, n + 1], m[j, n + 2]) / m[j, j];
        return (direction / h * Coefficient(1), 2 / (h * h) * Coefficient(2));
    }

    /// <summary>
    /// The loft's rails read: each one's pieces, its crossings with the sections, and the connectors that join them, said in
    /// the report as the rail's (and its tag's). A rail that misses a section, crosses one twice, crosses them out of order,
    /// lies in a section's plane, or crosses a section with no plane fails with
    /// <see cref="ModelingDiagnostics.LoftRailOffSection"/> or <see cref="ModelingDiagnostics.LoftRailCrossesTwice"/>; one
    /// whose tag's point isn't at its crossing with <see cref="ModelingDiagnostics.LoftRailOffTag"/>; one that turns a corner
    /// between its first and last crossings with <see cref="ModelingDiagnostics.LoftRailNotSmooth"/>.
    /// </summary>
    private static List<RailPath> ReadRails(ModelLoftOptions options, IReadOnlyList<IShape>? objects, int count, Func<int, bool> isTip,
        int first, List<Section> sections, List<List<Section>> holes, Point3D[] centers, bool banded, LoftPairing pairing)
    {
        var rails = new List<RailPath>();
        for (int r = 0; r < options.Rails.Length; r++)
        {
            var given = options.Rails[r];
            var shape = ((IShape)given.Path).AsShape();
            Wire wire;
            if (shape.TryAs<Wire>(out var w))
                wire = w;
            else if (shape.TryAs<Edge>(out var e))
                wire = Failures.Get(Wire.FromEdges([e]), () => "a rail's wire");
            else if (given.Path.Wires() is { Count: 1 } wires)
                wire = wires[0];
            else
                throw Refusal(ModelingDiagnostics.LoftRailNotSmooth, string.Create(CultureInfo.InvariantCulture,
                    $"Rail {r + 1} isn't one connected curve, so the loft can't follow it."), [("rail", r)], shape);
            var read = ReadWire(wire, shape, -1, -1, open: true);
            var pieces = new List<HCurve>();
            for (int i = 0; i < read.Pieces.Count; i++)
                pieces.Add(Exact(read, i, read.Pieces[i].T0, read.Pieces[i].T1, out _));
            var rail = new RailPath { Index = r, Given = given, Pieces = pieces };
            rail.Rational = pieces.Any(p => p.Poles.Any(h => Math.Abs(h.W - p.Poles[0].W) > 1e-15 * Math.Abs(p.Poles[0].W)));
            Cross(rail, count, isTip, first, sections, holes, centers, pairing);
            // Its tag, where given, at every crossing
            if (given.Tag is { } tag)
                for (int s = 0; s < count; s++)
                {
                    if (isTip(s))
                        continue;
                    var section = sections[s - first];
                    var p = TaggedPointOn(objects, s, tag, section.Given);
                    var off = p.DistanceTo(rail.Crossings[s]);
                    if (off > RailOnSection * Math.Max(1, section.Size))
                        throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.LoftRailOffTag, string.Create(CultureInfo.InvariantCulture,
                            $"Rail {r + 1} crosses section {s + 1} {off:G3} mm from the tag \"{tag}\"'s point there, which it was said to run through."))
                            .WithIds(tag).WithValue("rail", r).WithValue("section", s).WithValue("distance", off).WithShapes(section.Given, shape)]);
                }
            // Smooth between its first and last crossings: a corner is allowed only at a section of a loft whose spans are
            // faces of their own
            for (int k = 1; k < pieces.Count; k++)
            {
                var (lo, hi) = (rail.At[0], rail.At[^1]);
                if (k <= lo + 1e-12 || k >= hi - 1e-12)
                    continue;
                var angle = Angle(pieces[k - 1].TangentAt(1), pieces[k].TangentAt(0));
                var atSection = rail.At.Any(t => Math.Abs(t - k) < 1e-9);
                if (angle > AngularTolerance && !(banded && atSection))
                    throw Refusal(ModelingDiagnostics.LoftRailNotSmooth, string.Create(CultureInfo.InvariantCulture,
                        $"Rail {r + 1} turns a corner of {angle * 180 / Math.PI:G3}° between its crossings, which the loft can't follow smoothly: join its curves smoothly there{(banded ? "" : ", or make the corner at a section of a Straight or NoOvershoot loft")}."),
                        [("rail", r), ("angle", angle)], shape);
                if (!atSection)
                    rail.Joins.Add(k);
            }
            rails.Add(rail);
        }
        // Round every section the rails come in one order: else two of them cross between sections
        if (rails.Count > 1)
        {
            int[]? order0 = null;
            for (int s = 0; s < count; s++)
            {
                if (isTip(s))
                    continue;
                var section = sections[s - first];
                var total = section.Length(pairing);
                var c0 = section.Project(rails[0].Crossings[s], pairing).Coordinate;
                var order = rails.Select(x => (x.Index, F: ((section.Project(x.Crossings[s], pairing).Coordinate - c0) % total + total) % total))
                                 .OrderBy(x => x.F).Select(x => x.Index).ToArray();
                if (order0 is null)
                    order0 = order;
                else if (!order.SequenceEqual(order0))
                {
                    var at = Enumerable.Range(0, order.Length).First(i => order[i] != order0[i]);
                    throw Refusal(ModelingDiagnostics.LoftRailsCross, string.Create(CultureInfo.InvariantCulture,
                        $"Rails {order0[at] + 1} and {order[at] + 1} come round section {s + 1} in the other order than round the sections before, so they cross between them and the loft would fold."),
                        [("rail", order0[at]), ("other", order[at]), ("section", s)], section.Given);
                }
            }
        }
        return rails;
    }

    /// <summary>Two rails that meet or cross (within a millionth of the loft's size), sampled along both: the pair and where.</summary>
    private static (int Rail, int Other, Point3D At)? RailsMeet(List<RailPath> rails, double size)
    {
        var points = rails.Select(r => Enumerable.Range(0, 257).Select(i => r.AtV(i / 256.0).Point).ToArray()).ToList();
        for (int a = 0; a < rails.Count; a++)
            for (int b = a + 1; b < rails.Count; b++)
            {
                var best = (Distance: double.PositiveInfinity, At: new Point3D(0, 0, 0));
                for (int i = 1; i < 256; i++)
                    for (int j = 1; j < 256; j++)
                    {
                        var d = points[a][i].DistanceTo(points[b][j]);
                        if (d < best.Distance)
                            best = (d, points[a][i]);
                    }
                if (best.Distance < Math.Max(1e-6 * Math.Max(1, size), 2 * (points[a][1].DistanceTo(points[a][0]) + points[b][1].DistanceTo(points[b][0])) / 3))
                    return (rails[a].Index, rails[b].Index, best.At);
            }
        return null;
    }

    /// <summary>
    /// Where a rail crosses each section: the roots of its height above the section's plane, counted for certain from its
    /// pieces' Bézier coefficients (halved until each piece holds none, or one where its height runs one way), each one
    /// kept where it lies on the section; a point section's crossing is the rail's nearest point to it. The rail is run so
    /// its crossings come in the sections' order.
    /// </summary>
    private static void Cross(RailPath rail, int count, Func<int, bool> isTip, int first, List<Section> sections, List<List<Section>> holes, Point3D[] centers, LoftPairing pairing)
    {
        var r = rail.Index;
        var at = new double[count];
        var points = new Point3D[count];
        for (int s = 0; s < count; s++)
        {
            if (isTip(s))
            {
                var (t, d) = Nearest(rail, centers[s]);
                if (d > RailMeets)
                    throw Refusal(ModelingDiagnostics.LoftRailOffSection, string.Create(CultureInfo.InvariantCulture,
                        $"Rail {r + 1} passes {d:G3} mm from the point section {s + 1}, where it must end or pass through, within {RailMeets:G1} mm."),
                        [("rail", r), ("section", s), ("distance", d)]);
                (at[s], points[s]) = (t, centers[s]);
                continue;
            }
            var section = sections[s - first];
            var size = Math.Max(1, section.Size);
            if (!section.Planar)
                throw Refusal(ModelingDiagnostics.LoftRailOffSection, string.Create(CultureInfo.InvariantCulture,
                    $"Section {s + 1} {(section.Straight ? "is straight" : "isn't planar")}, so it has no plane for rail {r + 1} to cross: rails cross planar sections only (in 0.12)."),
                    [("rail", r), ("section", s)], section.Given);
            var found = new List<(double T, Point3D P, double Off)>();
            for (int k = 0; k < rail.Pieces.Count; k++)
                foreach (var (tau, grazes) in PlaneRoots(rail.Pieces[k], section.Centroid, section.Normal, 1e-12 * size))
                {
                    if (double.IsNaN(tau))
                        throw Refusal(ModelingDiagnostics.LoftRailUnsettled, string.Create(CultureInfo.InvariantCulture,
                            $"Rail {r + 1} runs so close along section {s + 1}'s plane that where it crosses the section can't be counted for certain: make it cross the section's plane at an angle."),
                            [("rail", r), ("section", s)], section.Given);
                    var p = rail.Pieces[k].PointAt(tau);
                    var off = section.Project(p, pairing).Distance;
                    if (grazes && off <= RailOnSection * size)
                        throw Refusal(ModelingDiagnostics.LoftRailUnsettled, string.Create(CultureInfo.InvariantCulture,
                            $"Rail {r + 1} runs along section {s + 1}'s plane near the section, so where it crosses the section can't be told for certain: make it cross the section's plane at an angle."),
                            [("rail", r), ("section", s)], section.Given);
                    if (grazes)
                        continue;
                    var t = k + tau;
                    if (found.Any(x => Math.Abs(x.T - t) < 1e-12 || x.P.DistanceTo(p) < 1e-12 * size))
                        continue;
                    found.Add((t, p, off));
                }
            var on = found.Where(x => x.Off <= RailMeets).ToList();
            // A rail that ends on the section, within RailMeets, but that its plane's roots miss: its end a rounding short
            // of the plane, as far from the origin (decision 3244; review 1, S5: 1e5 away, the plane's height at the end
            // rounds to 1e-11, past the 1e-12 of the section's size the roots are counted to), crosses it at that end
            if (on.Count == 0)
                foreach (var end in new[] { 0.0, rail.Pieces.Count })
                {
                    var p = rail.Point(end);
                    var off = section.Project(p, pairing).Distance;
                    if (off <= RailMeets && !on.Any(x => Math.Abs(x.T - end) < 1e-12))
                        on.Add((end, p, off));
                }
            // A rail through a hole: rails run on outer wires only, in 0.12 (review 1, S4)
            if (on.Count == 0)
                for (int h = 0; h < holes[s - first].Count; h++)
                    if (found.Any(x => holes[s - first][h].Project(x.P, pairing).Distance <= RailMeets))
                        throw Refusal(ModelingDiagnostics.LoftRailOffSection, string.Create(CultureInfo.InvariantCulture,
                            $"Rail {r + 1} crosses hole {h + 1} of section {s + 1}: in this release rails run on the sections' outer wires only, not on their holes."),
                            [("rail", r), ("section", s), ("hole", h)], section.Given);
            if (on.Count == 0)
            {
                // How far it misses: the nearest the rail comes to the section anywhere (review 2: not from the
                // section's piece midpoints, which overstated it), sampled along the rail and along the section
                var miss = found.Count > 0 ? found.Min(x => x.Off) : double.PositiveInfinity;
                for (int k = 0; k < rail.Pieces.Count; k++)
                    for (int i = 0; i <= 64; i++)
                        miss = Math.Min(miss, section.Project(rail.Pieces[k].PointAt(i / 64.0), pairing).Distance);
                foreach (var pc in section.Pieces)
                    for (int i = 0; i <= 64; i++)
                        miss = Math.Min(miss, Nearest(rail, pc.At(pc.T0 + (pc.T1 - pc.T0) * i / 64)).Distance);
                throw Refusal(ModelingDiagnostics.LoftRailOffSection, miss <= RailMeets
                    ? string.Create(CultureInfo.InvariantCulture, $"Rail {r + 1} comes within {miss:G3} mm of section {s + 1} but doesn't cross its plane there, as far as can be told: it must cross each section's plane, within {RailMeets:G1} mm of the section, as the loft passes through both.")
                    : string.Create(CultureInfo.InvariantCulture, $"Rail {r + 1} misses section {s + 1} by {miss:G3} mm: it must cross each section within {RailMeets:G1} mm, as the loft passes through both."),
                    [("rail", r), ("section", s), ("distance", miss)], section.Given);
            }
            if (on.Count > 1)
            {
                var apart = on[0].P.DistanceTo(on[1].P);
                throw Refusal(ModelingDiagnostics.LoftRailCrossesTwice, string.Create(CultureInfo.InvariantCulture,
                    $"Rail {r + 1} crosses section {s + 1} {on.Count} times ({apart:G3} mm apart), where it must cross it once."),
                    [("rail", r), ("section", s), ("apart", apart)], section.Given);
            }
            // The crossing exactly on the section: its nearest point there
            var coordinate = section.Project(on[0].P, pairing).Coordinate;
            var (piece, tt) = section.Locate(coordinate, pairing);
            (at[s], points[s]) = (on[0].T, section.Pieces[piece].At(tt));
        }
        // In the sections' order, either way along the rail
        var increasing = at[^1] > at[0];
        for (int s = 1; s < count; s++)
            if (increasing ? !(at[s] > at[s - 1]) : !(at[s] < at[s - 1]))
                throw Refusal(ModelingDiagnostics.LoftRailOffSection, string.Create(CultureInfo.InvariantCulture,
                    $"Rail {r + 1} crosses section {s + 1} before section {s}, out of the sections' order, so the loft can't run along it."),
                    [("rail", r), ("section", s), ("out-of-order", 1)]);
        var n = rail.Pieces.Count;
        if (!increasing)
        {
            rail.Pieces = [.. Enumerable.Reverse(rail.Pieces).Select(Reversed)];
            for (int s = 0; s < count; s++)
                at[s] = n - at[s];
        }
        rail.At = at;
        rail.Crossings = points;
        rail.TrimmedStart = at[0] > 1e-9;
        rail.TrimmedEnd = at[^1] < n - 1e-9;
    }

    private static HCurve Reversed(HCurve c)
    {
        var knots = new double[c.Knots.Length];
        for (int i = 0; i < knots.Length; i++)
            knots[i] = 1 - c.Knots[knots.Length - 1 - i];
        return new HCurve(c.Degree, knots, [.. Enumerable.Reverse(c.Poles)]);
    }

    /// <summary>The rail's nearest point to p: its parameter and distance (sampled, then Newton's method on each piece).</summary>
    private static (double T, double Distance) Nearest(RailPath rail, Point3D p)
    {
        var (bestT, best) = (0.0, double.PositiveInfinity);
        for (int k = 0; k < rail.Pieces.Count; k++)
        {
            var piece = rail.Pieces[k];
            for (int i = 0; i <= 64; i++)
            {
                var d = piece.PointAt(i / 64.0).DistanceTo(p);
                if (d < best)
                    (best, bestT) = (d, k + i / 64.0);
            }
        }
        var kk = Math.Clamp((int)Math.Floor(bestT), 0, rail.Pieces.Count - 1);
        var c = rail.Pieces[kk];
        var tau = bestT - kk;
        for (int iteration = 0; iteration < 50; iteration++)
        {
            var h = c.Evaluate(tau);
            var pt = h.Point;
            var d1 = c.TangentAt(tau);
            // A step along the unit tangent by the offset's component, in the parameter by the speed
            var speed = (c.Evaluate(Math.Min(1, tau + 1e-7)).Point - c.Evaluate(Math.Max(0, tau - 1e-7)).Point).Magnitude / (Math.Min(1, tau + 1e-7) - Math.Max(0, tau - 1e-7));
            if (!(speed > 0))
                break;
            var step = (p - pt).Dot(d1) / speed;
            var next = Math.Clamp(tau + step, 0, 1);
            if (Math.Abs(next - tau) < 1e-15)
                break;
            tau = next;
        }
        var final = c.PointAt(tau).DistanceTo(p);
        return final < best ? (kk + tau, final) : (bestT, best);
    }

    /// <summary>
    /// The parameters where a curve crosses the plane through <paramref name="origin"/> square to <paramref name="normal"/>,
    /// each with whether it only grazes the plane there (its count can't be settled). The height's sign is its homogeneous
    /// numerator's, a B-spline whose coefficients are the poles' heights: split into Béziers, each halved until its
    /// coefficients hold one sign (no root), or run one way with a change of sign (one root, found by bisection).
    /// </summary>
    private static List<(double T, bool Grazes)> PlaneRoots(HCurve curve, Point3D origin, Vector3D normal, double flat)
    {
        var copy = new HCurve(curve.Degree, [.. curve.Knots], [.. curve.Poles]);
        var inner = new List<double>();
        foreach (var (u, times) in copy.InnerKnots())
            for (int n = times; n < copy.Degree; n++)
                inner.Add(u);
        copy.InsertKnots(inner);
        var p = copy.Degree;
        var values = copy.Knots.Distinct().ToArray();
        var found = new List<(double, bool)>();
        var work = 0;
        // Each height is a difference of terms as large as the coordinates: their rounding is its floor (review 6 of L5,
        // N4: at an offset of 1e5 a rail ending on a section's plane was 1.5e-11 off it, past 1e-12 of its size, and missed)
        var rounding = 0.0;
        for (int b = 0; b + 1 < values.Length; b++)
        {
            var coefficients = new double[p + 1];
            for (int i = 0; i <= p; i++)
            {
                var h = copy.Poles[b * p + i];
                var (spatial, planar) = (h.Spatial.Dot(normal), h.W * (origin - new Point3D(0, 0, 0)).Dot(normal));
                coefficients[i] = spatial - planar;
                rounding = Math.Max(rounding, 4e-16 * Math.Max(Math.Abs(spatial), Math.Abs(planar)));
            }
            Isolate(coefficients, values[b], values[b + 1], 0);
        }
        return found;

        void Isolate(double[] c, double a, double b, int depth)
        {
            // Lying in the plane (every coefficient within its tolerance): a stretch that grazes it, settled at once
            if (c.All(x => Math.Abs(x) <= flat))
            {
                found.Add((a, true));
                found.Add((b, true));
                found.Add(((a + b) / 2, true));
                return;
            }
            // The whole search bounded, not only its depth: past this many pieces it is unsettled (a NaN says so)
            if (++work > 20000)
            {
                found.Add((double.NaN, true));
                return;
            }
            var scale = c.Max(Math.Abs);
            var tiny = Math.Max(Math.Max(flat, rounding), 1e-15 * scale);
            if (c.All(x => x > tiny) || c.All(x => x < -tiny))
                return;
            bool rising = true, falling = true;
            for (int i = 0; i + 1 < c.Length; i++)
            {
                rising &= c[i + 1] - c[i] > 0;
                falling &= c[i + 1] - c[i] < 0;
            }
            if ((rising || falling) && Math.Sign(c[0]) != Math.Sign(c[^1]))
            {
                // One root: bisection on the Bézier
                double lo = 0, hi = 1;
                var s0 = Math.Sign(c[0]);
                for (int i = 0; i < 80; i++)
                {
                    var m = (lo + hi) / 2;
                    if (Math.Sign(DeCasteljau(c, m)) == s0)
                        lo = m;
                    else
                        hi = m;
                }
                found.Add((a + (b - a) * (lo + hi) / 2, false));
                return;
            }
            if ((rising || falling) && Math.Abs(c[0]) <= tiny)
            {
                found.Add((a, false));
                return;
            }
            if ((rising || falling) && Math.Abs(c[^1]) <= tiny)
            {
                found.Add((b, false));
                return;
            }
            if (rising || falling)
                return;
            if (depth >= 40 || b - a < 1e-14)
            {
                // Unsettled: the curve keeps within the plane's tolerance here, or touches it
                if (c.All(x => Math.Abs(x) <= 1e3 * tiny))
                    found.Add(((a + b) / 2, true));
                else if (Math.Abs(DeCasteljau(c, 0.5)) <= 1e3 * tiny)
                    found.Add(((a + b) / 2, true));
                return;
            }
            var (left, right) = Halves(c);
            Isolate(left, a, (a + b) / 2, depth + 1);
            Isolate(right, (a + b) / 2, b, depth + 1);
        }
    }

    private static double DeCasteljau(double[] c, double t)
    {
        var w = (double[])c.Clone();
        for (int r = 1; r < w.Length; r++)
            for (int i = 0; i + r < w.Length; i++)
                w[i] = (1 - t) * w[i] + t * w[i + 1];
        return w[0];
    }

    private static (double[] Left, double[] Right) Halves(double[] c)
    {
        var n = c.Length;
        var (left, right) = (new double[n], new double[n]);
        var w = (double[])c.Clone();
        for (int r = 0; r < n; r++)
        {
            left[r] = w[0];
            right[n - 1 - r] = w[n - 1 - r];
            for (int i = 0; i + 1 < n - r; i++)
                w[i] = (w[i] + w[i + 1]) / 2;
        }
        return (left, right);
    }

    /// <summary>The connectors that join each rail's crossings, section to section (none to a point section).</summary>
    private static IEnumerable<(LoftConnector Connector, int Rail, string? Tag)> RailConnectors(List<RailPath> rails, int count, bool closed, Func<int, bool> isTip)
    {
        foreach (var rail in rails)
            for (int s = 0; s < (closed ? count : count - 1); s++)
            {
                var next = (s + 1) % count;
                if (!isTip(s) && !isTip(next))
                    yield return (new LoftConnector(s, new SectionPoint.Near(rail.Crossings[s]), new SectionPoint.Near(rail.Crossings[next])), rail.Index, rail.Given.Tag);
            }
    }

    /// <summary>
    /// The halfway stops of a lone rail on a loop without corners (decision 3282, as ruled): the point half way round each
    /// section by arc length from the rail's crossing, joined section to section, where the rail's reach ends.
    /// </summary>
    /// <remarks>
    /// To a point from one section (decision 83301) there is no pair to join: the stop is given by <paramref name="alone"/>.
    /// </remarks>
    private static List<(LoftConnector Connector, Point3D First)> HalfwayStops(List<RailPath> rails, int count, bool closed, Func<int, bool> isTip, int first,
        List<Section> sections, LoftPairing pairing, out Point3D? alone)
    {
        alone = null;
        if (rails.Count != 1 || sections.Any(s => s.Open) || sections.Any(s => s.Corners().Any(c => c)))
            return [];
        var rail = rails[0];
        var half = new Point3D?[count];
        for (int s = 0; s < count; s++)
        {
            if (isTip(s))
                continue;
            var section = sections[s - first];
            var c = section.Project(rail.Crossings[s], LoftPairing.ArcLength).Coordinate + section.Length(LoftPairing.ArcLength) / 2;
            var (piece, t) = section.Locate(c, LoftPairing.ArcLength);
            half[s] = section.Pieces[piece].At(t);
        }
        if (sections.Count == 1)
            alone = half[first];
        var stops = new List<(LoftConnector, Point3D)>();
        for (int s = 0; s < (closed ? count : count - 1); s++)
        {
            var next = (s + 1) % count;
            if (!isTip(s) && !isTip(next))
                stops.Add((new LoftConnector(s, new SectionPoint.Near(half[s]!.Value), new SectionPoint.Near(half[next]!.Value)), half[first]!.Value));
        }
        return stops;
    }

    /// <summary>
    /// The loft's v at its sections taken from the rails (decision 3283) and each rail's map from v to its parameter: where
    /// every rail's crossings are spaced alike (their parameters affine in one another), the sections' v are those spacings
    /// and each map is affine, so the rails are followed exactly, curvature-continuously; otherwise the sections' v are the
    /// rails' spacings' mean and each rail's map is a Möbius map on each span, slope-continuous at the sections (its faces
    /// cut there), its one free slope set by least squares on the logarithms of the spans' slopes. Where a Möbius span's
    /// slopes would differ from its secant's by more than a thousand times (or with <see cref="ModelLoftOptions.RailsByHeight"/>),
    /// the rail is fitted to the loft's spacing instead (within 5e-8 mm).
    /// </summary>
    private static void Spacing(List<RailPath> rails, double[] v, int count, bool byHeight)
    {
        var tau = rails.Select(r => Enumerable.Range(0, count).Select(s => (r.At[s] - r.At[0]) / (r.At[^1] - r.At[0])).ToArray()).ToList();
        var alike = tau.All(t => Enumerable.Range(0, count).All(s => Math.Abs(t[s] - tau[0][s]) < 1e-9));
        if (!byHeight)
            for (int s = 1; s + 1 < count; s++)
                v[s] = alike ? tau[0][s] : tau.Average(t => t[s]);
        foreach (var rail in rails)
        {
            var (a, b) = (rail.At[0], rail.At[^1]);
            if (byHeight)
                continue;    // fitted later, once the loft's heights are known
            var affine = Enumerable.Range(0, count).All(s => Math.Abs(a + (b - a) * v[s] - rail.At[s]) < 1e-9 * Math.Max(1, Math.Abs(b - a)));
            if (affine)
            {
                rail.Phi = x => (a + (b - a) * x, 1);
                rail.PhiJet = x => (a + (b - a) * x, b - a, 0);
                continue;
            }
            // A Möbius map on each span: x the span's fraction, y = x / (λ + (1 − λ) x), slopes 1/λ and λ at its ends (as
            // fractions of its secant); λ chained so the slope runs on across each section, the one free λ by least squares
            var spans = count - 1;
            var secant = Enumerable.Range(0, spans).Select(s => (rail.At[s + 1] - rail.At[s]) / (v[s + 1] - v[s])).ToArray();
            var shift = new double[spans];
            var sign = new double[spans];
            sign[0] = 1;
            for (int s = 0; s + 1 < spans; s++)
            {
                shift[s + 1] = Math.Log(secant[s + 1] / secant[s]) - shift[s];
                sign[s + 1] = -sign[s];
            }
            var a0 = -Enumerable.Range(0, spans).Sum(s => sign[s] * shift[s]) / spans;
            var lambda = Enumerable.Range(0, spans).Select(s => Math.Exp(sign[s] * a0 + shift[s])).ToArray();
            if (lambda.Any(l => !(l > 1e-3 && l < 1e3)))
            {
                rail.Fitted = true;
                continue;
            }
            // Each span's homogeneous point scaled by (λ + (1 − λ) x)^p, and by a constant so the weight runs on at the sections
            var degree = rail.Degree;
            var kappa = new double[spans];
            kappa[0] = 1;
            for (int s = 1; s < spans; s++)
                kappa[s] = kappa[s - 1] / Math.Pow(lambda[s], degree);
            var vs = (double[])v.Clone();
            var at = rail.At;
            rail.Phi = x =>
            {
                int s = 0;
                while (s < spans - 1 && x > vs[s + 1])
                    s++;
                var f = (x - vs[s]) / (vs[s + 1] - vs[s]);
                var l = lambda[s];
                var d = l + (1 - l) * f;
                var y = f / d;
                return (at[s] + y * (at[s + 1] - at[s]), kappa[s] * Math.Pow(d, degree));
            };
            // Its derivatives in v: y' = λ/d², y'' = −2λ(1 − λ)/d³ in the span's fraction, by the span's lengths
            rail.PhiJet = x =>
            {
                int s = 0;
                while (s < spans - 1 && x > vs[s + 1])
                    s++;
                var (dv, dt) = (vs[s + 1] - vs[s], at[s + 1] - at[s]);
                var f = (x - vs[s]) / dv;
                var l = lambda[s];
                var d = l + (1 - l) * f;
                return (at[s] + f / d * dt, dt * l / (d * d) / dv, dt * -2 * l * (1 - l) / (d * d * d) / (dv * dv));
            };
            rail.Rational = true;
            for (int s = 1; s + 1 < count; s++)
                rail.Cuts.Add(v[s]);
        }
    }

    /// <summary>
    /// A rail fitted to the loft's spacing (decision 3287 for <see cref="ModelLoftOptions.RailsByHeight"/>; the warned
    /// fallback otherwise): its point at each v (its height along the loft's axis matching <paramref name="height"/> at v, or
    /// its parameter by the spans' secants) interpolated by a cubic B-spline whose knots start from the loft's and the
    /// rail's own and are halved where it strays past 5e-8 mm, until it doesn't.
    /// </summary>
    private static void FitRail(RailPath rail, double[] v, int count, Func<double, double>? height, Frame frame, int sectionContinuity = 2)
    {
        double ParameterAt(double x)
        {
            if (height is null)
                return Pchip(v, rail.At, count, x);
            // The parameter whose height is the loft's at x, by bisection within the span's crossings
            int k = 0;
            while (k < count - 2 && x > v[k + 1])
                k++;
            // As a share of the span's rise, the loft's and the rail's, so the rail's crossings stay at the sections' v
            // (review 3: by the height itself, a section not square to the loft's axis put the rail's point at its v off
            // the section, as the rail's height there isn't the centre's)
            double lo = rail.At[k], hi = rail.At[k + 1];
            double H(double t) => frame.Of(rail.Point(t)).Z;
            var (h0, h1) = (height(v[k]), height(v[k + 1]));
            var target = h1 == h0 ? (x - v[k]) / (v[k + 1] - v[k]) : (height(x) - h0) / (h1 - h0);
            var (r0, r1) = (H(lo), H(hi));
            if (r1 == r0)
                return Pchip(v, rail.At, count, x);
            double Share(double t) => (H(t) - r0) / (r1 - r0);
            for (int i = 0; i < 80; i++)
            {
                var m = (lo + hi) / 2;
                if (Share(m) < target)
                    lo = m;
                else
                    hi = m;
            }
            return (lo + hi) / 2;
        }
        var breaks = new SortedSet<double>(v.Take(count));
        foreach (var piece in rail.Pieces.Select((p, i) => (p, i)))
            foreach (var (u, _) in piece.p.InnerKnots())
            {
                var t = piece.i + u;
                for (int s = 0; s + 1 < count; s++)
                    if (t > rail.At[s] && t < rail.At[s + 1])
                    {
                        double lo = v[s], hi = v[s + 1];
                        for (int i = 0; i < 60; i++)
                        {
                            var m = (lo + hi) / 2;
                            if (ParameterAt(m) < t)
                                lo = m;
                            else
                                hi = m;
                        }
                        breaks.Add((lo + hi) / 2);
                    }
            }
        var breakList = breaks.ToList();
        var sections = new HashSet<double>(v.Skip(1).Take(count - 2));
        LoftBasis basis = null!;
        H4[] poles = [];
        for (int round = 0; round < 24; round++)
        {
            var knots = new List<double> { breakList[0], breakList[0], breakList[0] };
            // At an inner section, as smooth as the loft is there (review 4, SHOULD 3: Straight's height along the loft turns
            // at each section, which a cubic smooth across it only met by halving its spans to 4e-7 there, slivers the fold
            // proof couldn't part)
            foreach (var x in breakList)
                knots.AddRange(Enumerable.Repeat(x, sections.Contains(x) ? 3 - sectionContinuity : 1));
            knots.AddRange([breakList[^1], breakList[^1], breakList[^1]]);
            basis = new LoftBasis(3, [.. knots]);
            var nodes = basis.Greville();
            // Through the rail's points at the nodes, but at each end along the rail's own tangent there in place of the
            // node beside it (review 3: interpolated only, the fit's ends leaned off the rails', 1.95° in the leaning case,
            // and an end with a condition is judged by them); its speed there by the parameter's rate
            var rows = nodes.Select(x => basis.Row(x, 0)).ToArray();
            var values = nodes.Select(x => H4.Of(rail.Point(ParameterAt(x)), 1)).ToArray();
            if (nodes.Length >= 4)
                foreach (var (node, end, step) in new[] { (1, breakList[0], 1.0), (nodes.Length - 2, breakList[^1], -1.0) })
                {
                    var h = step * 1e-7 * (breakList[^1] - breakList[0]);
                    var t = ParameterAt(end);
                    var moved = rail.Point(ParameterAt(end + h)) - rail.Point(t);
                    var tangent = rail.Tangent(t);
                    if (tangent.Dot(moved) * step < 0)
                        tangent = -tangent;
                    var speed = moved.Magnitude / Math.Abs(h);
                    rows[node] = basis.Row(end, 1);
                    var d = tangent * speed;
                    values[node] = new H4(d.X, d.Y, d.Z, 0);
                }
            var lu = LoftLu.Of(rows) ?? throw new InvalidOperationException("A rail's fit is singular.");
            poles = lu.Solve(values);
            var split = new List<double>();
            for (int i = 0; i + 1 < breakList.Count; i++)
            {
                double worst = 0;
                for (int j = 1; j < 12; j++)
                {
                    var x = breakList[i] + (breakList[i + 1] - breakList[i]) * j / 12;
                    worst = Math.Max(worst, basis.Evaluate(poles, x).Point.DistanceTo(rail.Point(ParameterAt(x))));
                }
                if (worst > 5e-8)
                    split.Add((breakList[i] + breakList[i + 1]) / 2);
            }
            if (split.Count == 0)
                break;
            breakList = [.. breakList.Concat(split).Order()];
            if (breakList.Count > 4000)
                throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                    $"Rail {rail.Index + 1} couldn't be fitted to the loft's spacing within 5e-8 mm."), [("rail", rail.Index)]);
        }
        // The fitted rail replaces the rail as drawn (kept, to measure the loft against): one piece on [0, 1], run by v itself
        rail.Drawn = new RailPath { Index = rail.Index, Given = rail.Given, Pieces = rail.Pieces, At = rail.At, Crossings = rail.Crossings };
        var normalized = basis.Knots.Select(x => x).ToArray();
        rail.Pieces = [new HCurve(3, normalized, poles)];
        rail.Phi = x => (x, 1);
        rail.PhiJet = x => (x, 1, 0);
        rail.At = [.. v.Take(count)];
        rail.Fitted = true;
        rail.Rational = false;
        rail.Joins.Clear();
    }

    /// <summary>A monotone cubic (Fritsch and Carlson) through (x_s, y_s), s from 0 to count − 1, at <paramref name="at"/>.</summary>
    private static double Pchip(double[] x, double[] y, int count, double at)
    {
        var d = new double[count - 1];
        for (int i = 0; i + 1 < count; i++)
            d[i] = (y[i + 1] - y[i]) / (x[i + 1] - x[i]);
        var m = new double[count];
        (m[0], m[count - 1]) = (d[0], d[count - 2]);
        for (int i = 1; i + 1 < count; i++)
            m[i] = d[i - 1] * d[i] <= 0 ? 0 : 2 / (1 / d[i - 1] + 1 / d[i]);
        int k = 0;
        while (k < count - 2 && at > x[k + 1])
            k++;
        var h = x[k + 1] - x[k];
        var t = (at - x[k]) / h;
        return (2 * t * t * t - 3 * t * t + 1) * y[k] + (t * t * t - 2 * t * t + t) * h * m[k] + (-2 * t * t * t + 3 * t * t) * y[k + 1] + (t * t * t - t * t) * h * m[k + 1];
    }

    /// <summary>The v of each of a rail's knots and joins within the loft, with its continuity there.</summary>
    private static void RailKnots(RailPath rail, double[] v, int count)
    {
        rail.Knots.Clear();
        double VAt(double t)
        {
            double lo = 0, hi = 1;
            for (int i = 0; i < 60; i++)
            {
                var m = (lo + hi) / 2;
                if (rail.Phi(m).T < t)
                    lo = m;
                else
                    hi = m;
            }
            return (lo + hi) / 2;
        }
        for (int k = 0; k < rail.Pieces.Count; k++)
            foreach (var (u, times) in rail.Pieces[k].InnerKnots())
            {
                var t = k + u;
                if (t > rail.At[0] + 1e-12 && t < rail.At[^1] - 1e-12)
                    rail.Knots.Add((VAt(t), rail.Pieces[k].Degree - times));
            }
        foreach (var join in rail.Joins)
        {
            var at = VAt(join);
            rail.Knots.Add((at, 0));
            rail.Cuts.Add(at);
        }
    }

    /// <summary>
    /// A loop's centers along the loft (decision 3282): each section's center (its least-squares circle's, in the plane
    /// square to the loft's axis; a point section's point) carried along by the loft's own rule, as its poles are, with the
    /// ends' conditions as its poles take them. For similar sections it is the center of each of the loft's curves across.
    /// </summary>
    private static Column CenterColumn(Loop loop, int count, int first, Func<int, bool> isTip, Point3D[] centers, Frame frame,
        IReadOnlyList<(int Section, SectionCondition End)> ends, double length, (Vector3D Axis, double Reach)?[] noses, double[] v,
        IReadOnlyList<RailPath>? rails = null)
    {
        // With rails, an end's speed is the rails' (review 1, S1): the center leaves as the rails do, so the swung surface
        // leaves every point of the section at the rails' velocity, which the condition then only has to point; the mean
        // of the rails' velocities there, each one-sided to second order
        Vector3D? RailsLeave(int s)
        {
            if (rails is null || rails.Count == 0)
                return null;
            var (x, h) = s == 0 ? (v[0], 1e-6) : (v[count - 1], -1e-6);
            var sum = new Vector3D(0, 0, 0);
            foreach (var rail in rails)
            {
                var (a, b, c) = (rail.AtV(x).Point, rail.AtV(x + h).Point, rail.AtV(x + 2 * h).Point);
                sum += (-3 * (a - new Point3D(0, 0, 0)) + 4 * (b - new Point3D(0, 0, 0)) - (c - new Point3D(0, 0, 0))) / (2 * h);
            }
            return sum / rails.Count;
        }
        var curves = new HCurve[count];
        for (int s = 0; s < count; s++)
        {
            var c = isTip(s) ? centers[s] : CircleCenter(loop.Sections[s - first], frame);
            curves[s] = new HCurve(0, [0, 1], [H4.Of(c, 1)]);
        }
        var column = new Column { B0 = 0, B1 = 1, Piece = [], TA = [], TB = [], Curves = curves, Guess = new Func<double, double>?[count] };
        column.Derivatives = new H4[]?[count];
        foreach (var (s, end) in ends)
        {
            if (end is not SectionCondition.Free && !isTip(s) && RailsLeave(s) is { } differenced)
            {
                // At a Curvature end the rails' exact velocity (review 5, S3), the one their bending is checked with
                var leave = end is SectionCondition.Curvature ? rails!.Aggregate(new Vector3D(0, 0, 0), (sum, rail) => sum + rail.Jet(s == 0 ? v[0] : v[count - 1]).D1) / rails!.Count : differenced;
                column.Derivatives[s] = [H4.OfVector(leave)];
                // A Curvature end's bending likewise the mean of the rails' (decision 3266), as each rail's own map then
                // carries its own bending round the section
                if (end is SectionCondition.Curvature)
                {
                    if (column.SecondDerivatives.Length == 0)
                        column.SecondDerivatives = new H4[]?[count];
                    var x = s == 0 ? v[0] : v[count - 1];
                    var bend = rails!.Aggregate(new Vector3D(0, 0, 0), (sum, rail) => sum + rail.Jet(x).D2) / rails!.Count;
                    column.SecondDerivatives[s] = [H4.OfVector(bend)];
                }
                continue;
            }
            switch (end)
            {
                case SectionCondition.Free:
                    break;
                case SectionCondition.Perpendicular p when !isTip(s) && !Tapered(p):
                    column.Derivatives[s] = [H4.OfVector(p.Weight * length * loop.Sections[s - first].Normal)];
                    break;
                case SectionCondition.Along a when !isTip(s):
                    column.Derivatives[s] = [H4.OfVector(a.Weight * length * a.Direction.Normalized())];
                    break;
                case SectionCondition.Tangent or SectionCondition.Perpendicular when !isTip(s):
                {
                    // The mean of the loop's columns' derivatives at their starts (each a point of the section, weight 1);
                    // a taper's too (decision 3255)
                    var sum = new Vector3D(0, 0, 0);
                    foreach (var other in loop.Columns)
                        sum += other.Derivatives[s]![0].Spatial;
                    column.Derivatives[s] = [H4.OfVector(sum / loop.Columns.Length)];
                    break;
                }
                default:
                    if (isTip(s) && noses[s == 0 ? 0 : 1] is { } nose)
                    {
                        // A nose's row, as the poles' (TipConditions)
                        var neighbor = s == 0 ? 1 : count - 2;
                        var span = s == 0 ? v[1] - v[0] : v[count - 1] - v[count - 2];
                        var c = WeightOf(end)!.Value / span * (s == 0 ? -1 : 1);
                        var d = (centers[s] - new Point3D(0, 0, 0)) - curves[neighbor].Poles[0].Spatial;
                        d -= nose.Axis * d.Dot(nose.Axis);
                        column.Derivatives[s] = [H4.OfVector(c * d)];
                    }
                    break;
            }
        }
        return column;
    }

    /// <summary>
    /// The center of a section's least-squares circle in the plane square to the frame's axis, at its mean height. Along a
    /// centerline (decision 3239), where the rails are applied in each section's own frame there, in that frame and its
    /// coordinates.
    /// </summary>
    private static Point3D CircleCenter(Section section, Frame frame)
    {
        var own = section.CenterlineFrame;
        if (own is { } f)
            frame = f;
        const int n = 256;
        double sxx = 0, sxy = 0, sx = 0, syy = 0, sy = 0, sxz = 0, syz = 0, sz = 0, height = 0;
        var total = section.Length(LoftPairing.ArcLength);
        var count = section.Open ? n + 1 : n;
        for (int i = 0; i < count; i++)
        {
            var (piece, t) = section.Locate(total * i / n, LoftPairing.ArcLength);
            var (x, y, h) = frame.Of(section.Pieces[piece].At(t));
            var z = -(x * x + y * y);
            (sxx, sxy, sx, syy, sy) = (sxx + x * x, sxy + x * y, sx + x, syy + y * y, sy + y);
            (sxz, syz, sz) = (sxz + x * z, syz + y * z, sz + z);
            height += h;
        }
        // Normal equations for x² + y² + D x + E y + F = 0
        var m = new double[,] { { sxx, sxy, sx }, { sxy, syy, sy }, { sx, sy, count } };
        var b = new[] { sxz, syz, sz };
        var solved = Solve3(m, b);
        var (cx, cy) = solved is { } s ? (-s[0] / 2, -s[1] / 2) : (sx / count, sy / count);
        if (own is not null)
            return new Point3D(cx, cy, height / count);
        return frame.Origin + frame.E1 * cx + frame.E2 * cy + frame.E3 * (height / count);
    }

    private static double[]? Solve3(double[,] a, double[] b)
    {
        var det = a[0, 0] * (a[1, 1] * a[2, 2] - a[1, 2] * a[2, 1]) - a[0, 1] * (a[1, 0] * a[2, 2] - a[1, 2] * a[2, 0]) + a[0, 2] * (a[1, 0] * a[2, 1] - a[1, 1] * a[2, 0]);
        if (!(Math.Abs(det) > 1e-300))
            return null;
        double D(int col)
        {
            var m = (double[,])a.Clone();
            for (int i = 0; i < 3; i++)
                m[i, col] = b[i];
            return m[0, 0] * (m[1, 1] * m[2, 2] - m[1, 2] * m[2, 1]) - m[0, 1] * (m[1, 0] * m[2, 2] - m[1, 2] * m[2, 0]) + m[0, 2] * (m[1, 0] * m[2, 1] - m[1, 1] * m[2, 0]);
        }
        return [D(0) / det, D(1) / det, D(2) / det];
    }
}
