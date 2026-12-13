using System.Collections.Immutable;
using System.Globalization;
using System.Numerics;

namespace Kerf.Modeling;

// The faces beside a controlled loft's rails (decision 89503): each column between a rail and the next rail or stop made from
// the loft without rails by the rails' maps, blended across the column by a partition of unity, and represented exactly
// (a tensor-product NURBS of the smallest degrees that hold it, found and then checked against the definition).
internal static partial class ControlledLoft
{
    private static Complex Planar((double X, double Y, double Z) p) => new(p.X, p.Y);

    /// <summary>A column's homogeneous point at (u, v).</summary>
    private static H4 EvalH(H4[,] grid, LoftBasis uBasis, LoftBasis vBasis, double u, double v)
    {
        var (ru, rv) = (uBasis.Row(u, 0), vBasis.Row(v, 0));
        var h = H4.Zero;
        for (int i = 0; i < ru.Length; i++)
        {
            if (ru[i] == 0)
                continue;
            var row = H4.Zero;
            for (int m = 0; m < rv.Length; m++)
                if (rv[m] != 0)
                    row += rv[m] * grid[i, m];
            h += ru[i] * row;
        }
        return h;
    }

    /// <summary>One side's map in a column: a rail's (with its own reference for similar sections), or none (a stop).</summary>
    private sealed class SideMap
    {
        public RailPath? Rail { get; init; }
        public Func<double, H4> Q { get; init; } = null!;
        public bool Similar { get; set; }
        public double VRef { get; set; }
        public bool Turns { get; set; } = true;
    }

    /// <summary>
    /// A loop's Curvature ends beside its rails (decision 89720): each end's section, faces and weight's scale, the faces'
    /// cache, the loft without rails made again from a column's fields, and the second derivative added at each
    /// breakpoint inside a region (shared by the columns either side, so their edge stays one curve).
    /// </summary>
    private sealed class RailEnds
    {
        public required List<(int S, double X, Section Section, ImmutableArray<Face> Faces, double Scale)> Ends { get; init; }
        public required FaceCache Cache { get; init; }
        public required Func<Column, H4[,]> GridOf { get; init; }
        public Dictionary<(int S, int Break), Vector3D> AtBreaks { get; } = [];
    }

    /// <summary>
    /// How far a rail bends across a Curvature end's face unlike it (decision 89720): its second derivative's part along
    /// the face's normal against the face's bending along the rail's way, over its speed squared, over the larger of the
    /// face's largest principal curvature and one over the section's size, as the end is measured.
    /// </summary>
    private static double RailBending(Form face, Vector3D tangent, Vector3D d1, Vector3D d2, double size)
    {
        var t = tangent.Normalized();
        var x = face.Normal.Cross(t).Normalized();
        var (ftt, ftx, fxx) = (face.Of(t, t), face.Of(t, x), face.Of(x, x));
        var principal = Math.Abs(ftt + fxx) / 2 + Math.Sqrt((ftt - fxx) * (ftt - fxx) / 4 + ftx * ftx);
        return Math.Abs(d2.Dot(face.Normal) - face.Of(d1, d1)) / d1.Dot(d1) / Math.Max(principal, 1 / size);
    }

    /// <summary>
    /// The loft's rails applied to every loop's columns (decision 89503). Each column between a rail and the next rail or
    /// stop (a corner on any section, an open section's end, a lone rail's halfway point) takes S = β·S_L + (1 − β)·S_R:
    /// each side's map, a rail's (the similarity about the center that takes the loft's point at the rail to the rail's,
    /// and the rail's lift along the axis) or a stop's (none), and β the cubic that is 1 at the left with no slope and 0 at
    /// the right with none, in the face's own u across the region. Where both sides' maps are one (rails that agree) the
    /// column keeps its own degree across; where the sections are similar the map is a swung surface, section poles times
    /// rail poles.
    /// </summary>
    private static void ApplyRails(List<Loop> loops, List<RailPath> rails, List<Point3D> stops, Func<Column, H4[,]> gridOf, LoftBasis vBasis,
        int count, int first, Func<int, bool> isTip, Point3D[] centers, Frame frame, IReadOnlyList<(int Section, SectionCondition End)> ends,
        double length, (Vector3D Axis, double Reach)?[] noses, double[] v, double size, FaceCache cache, double startScale, double endScale)
    {
        foreach (var loop in loops)
        {
            var columns = loop.Columns;
            var n = columns.Length;
            var open = loop.Sections[0].Open;
            var breaks = open ? n + 1 : n;
            var at = loop.Points;
            var tol = 1e-7 * Math.Max(1, size);
            // Each rail's breakpoint on this loop
            var railAt = new Dictionary<int, RailPath>();
            foreach (var rail in rails)
                for (int j = 0; j < breaks; j++)
                    if (at[0, j].DistanceTo(rail.Crossings[first]) <= tol)
                        railAt[j] = rail;
            if (railAt.Count == 0)
                continue;
            // The stops: an open loop's ends, every breakpoint that is a corner on some section, a lone rail's halfway points
            var stop = new bool[breaks];
            if (open)
                (stop[0], stop[n]) = (true, true);
            for (int j = open ? 1 : 0; j < (open ? n : n); j++)
            {
                var (before, after) = (columns[(j + n - 1) % n], columns[j]);
                for (int s = 0; s < count && !stop[j]; s++)
                    if (!isTip(s) && Angle(before.Curves[s].TangentAt(1), after.Curves[s].TangentAt(0)) > 1e-6)
                        stop[j] = true;
                if (stops.Any(p => p.DistanceTo(at[0, j]) <= tol))
                    stop[j] = true;
            }
            foreach (var j in railAt.Keys)
                stop[j] = false;
            // The loft without rails, kept: its columns' boundary paths and points are what the maps take
            var plain = columns.Select(c => new PlainLoft(c.Grid, c.Basis, c.VBasis)).ToArray();
            var center = gridOf(CenterColumn(loop, count, first, isTip, centers, frame, ends, length, noses, v, rails));
            Point3D Center(double x) => vBasis.Evaluate(Enumerable.Range(0, center.GetLength(1)).Select(m => center[0, m]).ToArray(), x).Point;
            Func<double, H4> Boundary(int j)
            {
                var (grid, _, vb) = plain[Math.Min(j, n - 1)];
                var side = j == n ? grid.GetLength(0) - 1 : 0;
                var poles = Enumerable.Range(0, grid.GetLength(1)).Select(m => grid[side, m]).ToArray();
                return x => vb.Evaluate(poles, x);
            }
            // At an end with a condition, the rails set the loft's speed there (review 1, S1): the centre leaves at their
            // mean velocity. Each rail's own lift is its own (the swung form adds it), so only what moves the section
            // across must agree: the velocities' parts square to the condition's own direction (Along's, a Perpendicular
            // end's normal) or, at a Tangent end, square to the loft's axis (review 2, S1). Agree means one motion of the
            // section: the centre's, and one growth and turn about it (the rails' maps are similarities about the centre,
            // so rails flaring alike off a cone's face are one motion). Where they aren't, the rails can't hold the
            // condition all round in this release; what passes here is still measured on the surface as made
            foreach (var (s, end) in ends)
            {
                if (end is SectionCondition.Free || isTip(s) || railAt.Count < 2)
                    continue;
                var x = s == 0 ? 0.0 : 1.0;
                var h = s == 0 ? 1e-6 : -1e-6;
                Vector3D Leave(RailPath rail)
                {
                    var (a, b, c) = (rail.AtV(x).Point, rail.AtV(x + h).Point, rail.AtV(x + 2 * h).Point);
                    return (-3 * (a - new Point3D(0, 0, 0)) + 4 * (b - new Point3D(0, 0, 0)) - (c - new Point3D(0, 0, 0))) / (2 * h);
                }
                var lift = end switch
                {
                    SectionCondition.Along along => along.Direction.Normalized(),
                    SectionCondition.Perpendicular => loop.Sections[s - first].Normal.Normalized(),
                    _ => frame.E3,
                };
                Vector3D Across(Vector3D velocity) => velocity - lift * velocity.Dot(lift);
                var leaving = railAt.Values.Distinct().Select(r => (Rail: r, Velocity: Leave(r))).ToList();
                var mean = leaving.Aggregate(new Vector3D(0, 0, 0), (sum, r) => sum + r.Velocity) / leaving.Count;
                var meanAcross = Across(mean);
                // The growth and turn about the centre that best explains the rails' motions across (least squares: a·z
                // grows, b·(lift × z) turns, z the rail's point from the centre across), and what each rail leaves unexplained
                var middle = Center(x);
                var moved = leaving.Select(r => (r.Rail, r.Velocity, From: Across(r.Rail.AtV(x).Point - middle), Off: Across(r.Velocity) - meanAcross)).ToList();
                var spread = moved.Sum(r => r.From.Dot(r.From));
                var (grow, turn) = spread > 0
                    ? (moved.Sum(r => r.Off.Dot(r.From)) / spread, moved.Sum(r => r.Off.Dot(lift.Cross(r.From))) / spread)
                    : (0.0, 0.0);
                Vector3D Unexplained((RailPath Rail, Vector3D Velocity, Vector3D From, Vector3D Off) r) => r.Off - grow * r.From - turn * lift.Cross(r.From);
                var worst = moved.MaxBy(r => Unexplained(r).Magnitude);
                if (Unexplained(worst).Magnitude > 1e-5 * mean.Magnitude)
                {
                    // The angle between the rail's way and the way the section's motion would take it there
                    var expected = worst.Velocity - Unexplained(worst);
                    var angle = Angle(worst.Velocity, expected);
                    throw Refusal(ModelingDiagnostics.LoftRailAgainstEnd, string.Create(CultureInfo.InvariantCulture,
                        $"The rails leave section {s + 1}, which has a condition, moving across the section differently: rail {worst.Rail.Index + 1} leaves {angle * 180 / Math.PI:G3}° from the way the others take the section there ({Unexplained(worst).Magnitude / mean.Magnitude:P2} of their speed off it across the section). There the rails set the loft's speed, and in this release they must move the section across alike, as one shift, growth and turn (each may rise at its own speed), or the end be left free."),
                        [("rail", worst.Rail.Index), ("section", s), ("angle", angle)]);
                }
            }
            // At an end with a condition, each rail must leave along the loft's own way there (the condition's)
            foreach (var (j, rail) in railAt)
                foreach (var (s, end) in ends)
                {
                    if (end is SectionCondition.Free || isTip(s))
                        continue;
                    var x = s == 0 ? 0.0 : 1.0;
                    var h = s == 0 ? 1e-6 : -1e-6;
                    var q = Boundary(j);
                    var along = q(x + h).Point - q(x).Point;
                    var leaves = rail.AtV(x + h).Point - rail.AtV(x).Point;
                    var angle = Angle(along, leaves);
                    // A first look only (the surface as made is measured to 1e-7 rad after): differences of a millionth
                    if (angle > 1e-5)
                        throw Refusal(ModelingDiagnostics.LoftRailAgainstEnd, string.Create(CultureInfo.InvariantCulture,
                            $"Rail {rail.Index + 1} leaves section {s + 1} {angle * 180 / Math.PI:G3}° from the direction its condition asks: give the rail's spline a tangent condition there (along the loft's way), or leave the end free."),
                            [("rail", rail.Index), ("section", s), ("angle", angle)]);
                }
            // At a Curvature end each rail is the loft's edge, so its own bending there must be the faces' (decision 89720):
            // no surface between the rails can change it. Its second derivative across the face against the face's bending
            // along the rail's way, measured as the end is
            var curving = new List<(int S, double X, Section Section, ImmutableArray<Face> Faces, double Scale)>();
            foreach (var (s, end) in ends)
            {
                if (end is not SectionCondition.Curvature curvature || isTip(s))
                    continue;
                var section = loop.Sections[s - first];
                var x = s == 0 ? 0.0 : 1.0;
                curving.Add((s, x, section, curvature.Faces, s == 0 ? startScale : endScale));
                foreach (var (j, rail) in railAt.OrderBy(r => r.Value.Index))
                {
                    var (p, d1, d2) = rail.Jet(x);
                    var tangent = j == n ? columns[n - 1].Curves[s].TangentAt(1) : columns[j].Curves[s].TangentAt(0);
                    var form = FormOf(Across(section, curvature.Faces, p, tangent, null, cache).Face, p, section, cache);
                    var bent = RailBending(form, tangent, d1, d2, section.Size);
                    if (!(bent <= CurvatureTolerance))
                        throw Refusal(ModelingDiagnostics.LoftRailAgainstEnd, string.Create(CultureInfo.InvariantCulture,
                            $"Rail {rail.Index + 1} bends across section {s + 1}, whose end asks curvature, unlike the faces there: its curvature into them differs from theirs along its way by {bent:G3} of theirs, beyond {CurvatureTolerance:G1}. At a rail the loft is the rail, so no surface beside it can bend as the faces do: draw the rail to bend as the faces do there (along a face's own curve, as a meridian of a surface of revolution), or make the end Tangent."),
                            [("rail", rail.Index), ("section", s), ("largest", bent), ("tolerance", CurvatureTolerance)], section.Given);
                }
            }
            var bending = curving.Count == 0 ? null : new RailEnds { Ends = curving, Cache = cache, GridOf = gridOf };
            var conditioned = (ends.Any(e => e.Section == 0 && e.End is not SectionCondition.Free && !isTip(0)),
                ends.Any(e => e.Section == count - 1 && e.End is not SectionCondition.Free && !isTip(count - 1)));
            // The master fraction of each breakpoint, for β
            double Fraction(int j) => j == n ? 1.0 : columns[j].B0;
            int Mark(int j, int step)
            {
                for (int i = 0; i < breaks; i++)
                {
                    var b = open ? j + step * i : ((j + step * i) % n + n) % n;
                    if (b < 0 || b >= breaks)
                        return -1;
                    if (railAt.ContainsKey(b) || stop[b])
                        return b;
                }
                return -1;
            }
            for (int j = 0; j < n; j++)
            {
                var (left, right) = (Mark(j, -1), Mark(open ? j + 1 : (j + 1) % n, 1));
                var leftRail = left >= 0 && railAt.TryGetValue(left, out var lr) ? lr : null;
                var rightRail = right >= 0 && railAt.TryGetValue(right, out var rr) ? rr : null;
                if (leftRail is null && rightRail is null)
                    continue;
                // The region's fractions, round from its left
                var (f0, f1) = (Fraction(left), Fraction(right));
                var width = f1 - f0;
                if (!open && width <= 1e-12)
                    width += 1;
                double Across(double f) { var d = f - f0; if (!open && d < -1e-12) d += 1; return d / width; }
                var tA = Across(columns[j].B0);
                var tB = Across(j + 1 < n ? columns[j + 1].B0 : (open ? 1 : columns[0].B0 + 1));
                if (tB < tA)
                    tB += 1;
                var mapL = leftRail is null ? null : new SideMap { Rail = leftRail, Q = Boundary(left) };
                var mapR = rightRail is null ? null : new SideMap { Rail = rightRail, Q = Boundary(right) };
                var next = open ? j + 1 : (j + 1) % n;
                Swing(columns[j], plain[j], mapL, mapR, tA, tB, Center, frame, count, first, isTip, v, size, bending,
                    (j, !railAt.ContainsKey(j) && !stop[j]), (next, !railAt.ContainsKey(next) && !stop[next]), conditioned);
            }
        }
    }

    /// <summary>One column made by its sides' maps, exactly (see <see cref="ApplyRails"/>).</summary>
    private static void Swing(Column column, PlainLoft plain, SideMap? left, SideMap? right, double tA, double tB,
        Func<double, Point3D> center, Frame frame, int count, int first, Func<int, bool> isTip, double[] v, double size,
        RailEnds? bending, (int Break, bool Free) leftBreak, (int Break, bool Free) rightBreak, (bool Start, bool End) conditioned)
    {
        // A Curvature end's rounds (decision 89720): each made, measured, its field corrected once through the maps, then
        // its failing spans refined
        var (corrected, breaksDone, refinements, stalled, before) = (false, false, 0, 0, double.PositiveInfinity);
        for (;;)
        {
            var (grid, uBasis, vBasis) = plain;
            var origin = frame.Origin;
            var ref0 = Enumerable.Range(0, count).First(s => !isTip(s));
            // Sample places along the loft, off the tips
            var samples = Enumerable.Range(0, 17).Select(i => i / 16.0).Where(x => !(isTip(0) && x == 0) && !(isTip(count - 1) && x == 1)).ToArray();
            var uSamples = new[] { 0.0, 0.2, 0.5, 0.8, 1.0 };
            Point3D Out(Complex z, double h) => origin + frame.E1 * z.Real + frame.E2 * z.Imaginary + frame.E3 * h;
            // Is a rail's map a similarity of this column's curves across, the same shape at every v?
            void Settle(SideMap map)
            {
                var vRef = v[ref0];
                var c0 = frame.Of(center(vRef));
                var q0 = frame.Of(map.Q(vRef).Point);
                var dq0 = Planar(q0) - Planar(c0);
                if (!(dq0.Magnitude > RailOnSection * Math.Max(1, size)))
                    throw Refusal(ModelingDiagnostics.LoftRailAtCenter, string.Create(CultureInfo.InvariantCulture,
                        $"Rail {map.Rail!.Index + 1} crosses section {ref0 + 1} at its center, about which the loft turns and scales it: move the rail off the center."),
                        [("rail", map.Rail!.Index), ("section", ref0)]);
                // Similar is decided on the sections themselves (review 1, M2): each section's curve across this column the
                // same shape about its center relative to the rail's point there, whatever the loft's rule does between them;
                // the map then carries the reference section along the rail, the swung form, exactly under every rule
                var similar = true;
                for (int s = 0; s < count && similar; s++)
                {
                    if (isTip(s))
                        continue;
                    var x = v[s];
                    var c = frame.Of(center(x));
                    var q = frame.Of(map.Q(x).Point);
                    var dq = Planar(q) - Planar(c);
                    if (!(dq.Magnitude > RailOnSection * Math.Max(1, size)))
                        throw Refusal(ModelingDiagnostics.LoftRailAtCenter, string.Create(CultureInfo.InvariantCulture,
                            $"Rail {map.Rail!.Index + 1} crosses section {s + 1} at its center, about which the loft turns and scales it: move the rail off the center."),
                            [("rail", map.Rail!.Index), ("section", s)]);
                    foreach (var u in uSamples.Concat([0.1, 0.35, 0.65, 0.9]))
                    {
                        var p = frame.Of(column.Curves[s].PointAt(u));
                        var p0 = frame.Of(column.Curves[ref0].PointAt(u));
                        var nHere = (Planar(p) - Planar(c)) / dq;
                        var nRef = (Planar(p0) - Planar(c0)) / dq0;
                        if ((nHere - nRef).Magnitude * dq.Magnitude > 1e-10 * Math.Max(1, size)
                            || Math.Abs((p.Z - q.Z) - (p0.Z - q0.Z)) > 1e-10 * Math.Max(1, size))
                            similar = false;
                    }
                }
                // Whether the rail's point turns about the center along the loft (a dissimilar map's denominator), and that it
                // keeps off the center between the sections
                var turns = false;
                foreach (var x in samples)
                {
                    var c = frame.Of(center(x));
                    var q = frame.Of(map.Q(x).Point);
                    var dq = Planar(q) - Planar(c);
                    if (Math.Abs(Complex.Abs(dq) * Math.Sin((dq / dq0).Phase)) > 1e-10 * Math.Max(1, size))
                        turns = true;
                    if (!similar && !(dq.Magnitude > RailOnSection * Math.Max(1, size)))
                        throw Refusal(ModelingDiagnostics.LoftRailAtCenter, string.Create(CultureInfo.InvariantCulture,
                            $"Rail {map.Rail!.Index + 1} passes the loft's center between its sections, about which the loft turns and scales it: move the rail off the center."),
                            [("rail", map.Rail!.Index)]);
                }
                (map.Similar, map.VRef, map.Turns) = (similar, vRef, turns);
            }
            if (left is not null)
                Settle(left);
            if (right is not null)
                Settle(right);
            // Rails that agree: one map across the column (the same object both sides); β then has nothing to blend
            if (left is not null && right is not null && (left.Rail == right.Rail || Agree(left, right)))
                right = left;
            var blend = left != right;
            // Where both maps agree, at the seventeen places and at three places of every span between the loft's knots and
            // either rail's
            // (decision 89817; review 2 of L6, S1: two rails through nodes at every eightieth of the loft agreed at the
            // seventeen, which are nodes of both, and differed up to 3.9e-4 between them, so a column swung by one rail's map
            // missed the other's, and its faces parted at that rail's edge)
            bool Agree(SideMap a, SideMap b)
            {
                var stops = samples.Concat(vBasis.Distinct().Item1).Concat(a.Rail!.Knots.Select(k => k.V)).Concat(b.Rail!.Knots.Select(k => k.V)).Where(x => x > 0 && x < 1)
                    .Concat([samples[0], samples[^1]]).Distinct().Order().ToArray();
                var places = samples.Concat(Enumerable.Range(0, stops.Length - 1).SelectMany(i => new[] { 0.21, 0.5, 0.79 }.Select(f => stops[i] + (stops[i + 1] - stops[i]) * f)));
                foreach (var x in places)
                {
                    var c = Planar(frame.Of(center(x)));
                    var (ga, gb) = (frame.Of(a.Rail!.AtV(x).Point), frame.Of(b.Rail!.AtV(x).Point));
                    var (qa, qb) = (frame.Of(a.Q(x).Point), frame.Of(b.Q(x).Point));
                    var ma = (Planar(ga) - c) / (Planar(qa) - c);
                    var mb = (Planar(gb) - c) / (Planar(qb) - c);
                    if ((ma - mb).Magnitude * Math.Max(1, size) > 1e-10 * Math.Max(1, size) || Math.Abs((ga.Z - qa.Z) - (gb.Z - qb.Z)) > 1e-10 * Math.Max(1, size))
                        return false;
                }
                return true;
            }
            var weightsAlong = Enumerable.Range(0, grid.GetLength(0)).Any(i => Enumerable.Range(0, grid.GetLength(1)).Any(m => Math.Abs(grid[i, m].W - grid[i, 0].W) > 1e-14 * Math.Abs(grid[i, 0].W)));
            var sides = blend ? new[] { left, right } : [left];
            // The surface at (u, v) and its denominator: the plain loft's weight (or a similar map's reference weight), times
            // each dissimilar map's |q − c|² (or |q − c| where it doesn't turn), times each rational rail's weight
            (Point3D P, double Den) At(double u, double x)
            {
                var h = EvalH(grid, uBasis, vBasis, u, x);
                var (p, w) = (h.Point, h.W);
                var pf = frame.Of(p);
                var c = frame.Of(center(x));
                double den = 1;
                var plainNeeded = left is null || right is null || sides.Any(x => x is { Similar: false });
                if (plainNeeded)
                    den *= w;
                if (sides.Any(x => x is { Similar: true }) && (weightsAlong || !plainNeeded))
                    den *= EvalH(grid, uBasis, vBasis, u, v[ref0]).W;
                (Complex Z, double H) Map(SideMap? map)
                {
                    if (map is null)
                        return (Planar(pf), pf.Z);
                    var gh = map.Rail!.AtV(x);
                    var g = frame.Of(gh.Point);
                    var q = frame.Of(map.Q(x).Point);
                    if (map.Rail.Rational)
                        den *= gh.W;
                    if (map.Similar)
                    {
                        var c0 = frame.Of(center(map.VRef));
                        var q0 = frame.Of(map.Q(map.VRef).Point);
                        var p0 = frame.Of(EvalH(grid, uBasis, vBasis, u, map.VRef).Point);
                        var nRef = (Planar(p0) - Planar(c0)) / (Planar(q0) - Planar(c0));
                        return (Planar(c) + (Planar(g) - Planar(c)) * nRef, g.Z + (p0.Z - q0.Z));
                    }
                    var dq = Planar(q) - Planar(c);
                    den *= map.Turns ? dq.Magnitude * dq.Magnitude : dq.Magnitude;
                    return (Planar(c) + (Planar(g) - Planar(c)) / dq * (Planar(pf) - Planar(c)), pf.Z + g.Z - q.Z);
                }
                var (zl, hl) = Map(left);
                if (!blend)
                    return (Out(zl, hl), den);
                var (zr, hr) = Map(right);
                var t = tA + (tB - tA) * u;
                var beta = 1 - t * t * (3 - 2 * t);
                return (Out(beta * zl + (1 - beta) * zr, beta * hl + (1 - beta) * hr), den);
            }
            // Held about the loft's own origin where that lies further than ten sizes from the world's (review 5, S3): the degree
            // search and the interpolation then see the surface's own extent, not its distance from the origin (at an offset
            // of 1e5 a fit held to 1e-11 of the coordinates strayed 1.6e-7 mm). Nearer, nothing is moved, to the bit
            var shift = frame.Origin - new Point3D(0, 0, 0);
            // Ten sizes, not ten millimetres: the rounding grows with the distance over the size (review 6 of L5, S1)
            var reach = shift.Magnitude;
            if (reach <= 10 * size)
                shift = new Vector3D(0, 0, 0);
            H4 Field(double u, double x)
            {
                var (p, den) = At(u, x);
                return H4.Of(shift == default ? p : p - shift, den);
            }
            var centerMoves = samples.Any(x => (Planar(frame.Of(center(x))) - Planar(frame.Of(center(samples[0])))).Magnitude > 1e-12 * Math.Max(1, size));
            // A banded rule's sections are rows of edges (its basis C0 there): the faces keep those knots, so the fold and crease
            // proofs see each band's patches apart
            var (loftKnots, loftTimes) = vBasis.Distinct();
            var banded = Enumerable.Range(1, Math.Max(0, loftKnots.Length - 2)).Any(i => loftTimes[i] >= vBasis.Degree);
            var plainAlong = left is null || right is null || sides.Any(x => x is { Similar: false }) || centerMoves || banded;
            // The smallest degrees that hold it: along v from the loft's and the rails' knots, across from the column's own
            var railKnots = sides.Where(s => s is not null).SelectMany(s => s!.Rail!.Knots).ToList();
            var cuts = sides.Where(s => s is not null).SelectMany(s => s!.Rail!.Cuts).Distinct().ToList();
            var leastV = Math.Max(vBasis.Degree, sides.Where(s => s is not null).Select(s => s!.Rail!.Degree).DefaultIfEmpty(0).Max());
            LoftBasis VSpace(int d)
            {
                var knots = new List<(double At, int Times)>();
                void Add(double x, int times)
                {
                    times = Math.Clamp(times, 1, d);
                    var i = knots.FindIndex(k => Math.Abs(k.At - x) <= 1e-12);
                    if (i < 0)
                        knots.Add((x, times));
                    else if (knots[i].Times < times)
                        knots[i] = (knots[i].At, times);
                }
                // The loft's own knots only where the surface takes something from the loft between its sections: a stop's
                // side, a dissimilar map, or a center that moves across the axis
                var (values, multiplicities) = vBasis.Distinct();
                if (plainAlong)
                    for (int i = 1; i + 1 < values.Length; i++)
                        Add(values[i], d - (vBasis.Degree - multiplicities[i]));
                foreach (var (x, continuity) in railKnots)
                    if (x > 1e-12 && x < 1 - 1e-12)
                        Add(x, d - continuity);
                foreach (var x in cuts)
                    Add(x, d);
                var list = new List<double>();
                for (int i = 0; i <= d; i++)
                    list.Add(0);
                foreach (var (x, times) in knots.OrderBy(k => k.At))
                    for (int i = 0; i < times; i++)
                        list.Add(x);
                for (int i = 0; i <= d; i++)
                    list.Add(1);
                return new LoftBasis(d, [.. list]);
            }
            LoftBasis USpace(int d)
            {
                var (values, multiplicities) = uBasis.Distinct();
                var list = new List<double>();
                for (int i = 0; i <= d; i++)
                    list.Add(values[0]);
                for (int i = 1; i + 1 < values.Length; i++)
                    for (int k = 0; k < Math.Clamp(d - (uBasis.Degree - multiplicities[i]), 1, d); k++)
                        list.Add(values[i]);
                for (int i = 0; i <= d; i++)
                    list.Add(values[^1]);
                return new LoftBasis(d, [.. list]);
            }
            // A degree holds the surface where every slice the other way is reproduced by interpolation: the basis's LU taken
            // once a candidate, for every slice
            LoftLu? Factored(LoftBasis basis) => LoftLu.Of([.. basis.Greville().Select(x => basis.Row(x, 0))]);
            bool Holds(LoftBasis basis, LoftLu lu, Func<double, H4> slice, out H4[] poles)
            {
                poles = lu.Solve([.. basis.Greville().Select(slice)]);
                var (values, _) = basis.Distinct();
                double scale = 0, worst = 0, weight = 0;
                for (int i = 0; i + 1 < values.Length; i++)
                    foreach (var f in new[] { 0.21, 0.5, 0.79 })
                    {
                        var x = values[i] + (values[i + 1] - values[i]) * f;
                        var (a, b) = (basis.Evaluate(poles, x), slice(x));
                        scale = Math.Max(scale, Math.Max(Math.Abs(b.X), Math.Max(Math.Abs(b.Y), Math.Max(Math.Abs(b.Z), Math.Abs(b.W)))));
                        weight = Math.Max(weight, Math.Abs(b.W));
                        worst = Math.Max(worst, Math.Max(Math.Abs(a.X - b.X), Math.Max(Math.Abs(a.Y - b.Y), Math.Max(Math.Abs(a.Z - b.Z), Math.Abs(a.W - b.W)))));
                    }
                // Held about the loft's own origin, its points are still only known to their rounding where they lie (the
                // rails' and sections' own, about 1e-16 of their distance from the world's origin), which interpolation
                // carries on: allowed for, a hundred times over, where the surface is moved (review 5, S3)
                return worst <= 1e-11 * Math.Max(scale, 1e-300) + (shift == default ? 0 : 1e-14 * shift.Magnitude * weight);
            }
            // At an end with a condition the degree must also hold the surface's slope, which the end is measured on to 1e-7
            // rad (decision 89721): a fit within 1e-11 of the points can lean off it by more (2.4e-7 rad, a quintic end
            // span swung by four rails), so the slope leaving it is checked to a tenth of that against the surface's own.
            // The poles are those the points were held by (review 5, S4), and the surface's own slope is the same for every
            // candidate, so it is taken once a slice and end
            var wantedSlopes = new Dictionary<(double U, double X, double Run), Vector3D>();
            bool Leaves(LoftBasis basis, H4[] poles, double u)
            {
                if (!conditioned.Start && !conditioned.End)
                    return true;
                var (values, _) = basis.Distinct();
                foreach (var (x, asked, run) in new[] { (0.0, conditioned.Start, values[1] - values[0]), (1.0, conditioned.End, values[^1] - values[^2]) })
                {
                    if (!asked)
                        continue;
                    var (h, d) = (basis.Evaluate(poles, x), basis.Evaluate(poles, x, 1));
                    var p = h.Point;
                    var made = (d.Spatial - d.W * new Vector3D(p.X, p.Y, p.Z)) / h.W;
                    if (!wantedSlopes.TryGetValue((u, x, run), out var wanted))
                        wantedSlopes[(u, x, run)] = wanted = EndDerivatives(t => At(u, t).P, x, 0.01 * run).D1;
                    // Far from the world's origin the surface's own slope, differenced, carries its points' rounding (about
                    // 1e-16 of their distance from the origin, over the step, thirty times over for the degree-6 formula):
                    // allowed for there, as the end's G1 is measured on the surface as made after (review 5, S3)
                    var rounding = shift == default ? 0 : 1e-14 * shift.Magnitude / (0.01 * run * wanted.Magnitude);
                    if (!(Angle(made, wanted) <= 0.1 * AngularTolerance + rounding))
                        return false;
                }
                return true;
            }
            LoftBasis? vSpace = null, uSpace = null;
            for (int d = leastV; d <= leastV + 4 * vBasis.Degree + 8 && vSpace is null; d++)
            {
                var candidate = VSpace(d);
                if (Factored(candidate) is { } lu && uSamples.All(u => Holds(candidate, lu, x => Field(u, x), out var poles) && Leaves(candidate, poles, u)))
                    vSpace = candidate;
            }
            var leastU = uBasis.Degree + (blend ? 3 : 0);
            // The degree across tried at five places along; where the surface as made then strays from its definition, once
            // more at three places of every span along (decision 89815: a rail's feature between the five, a bump near one
            // end, can ask a higher degree across than they do; what built before is unchanged, as the first try held it)
            IEnumerable<double> across = [0.0, 0.3, 0.5, 0.7, 1.0];
            H4[,] made;
            double off;
            for (var wide = false; ; wide = true)
            {
                uSpace = null;
                for (int d = uBasis.Degree; d <= leastU + 2 * uBasis.Degree + 2 && uSpace is null; d++)
                {
                    var candidate = USpace(d);
                    if (Factored(candidate) is { } lu && across.All(x => Holds(candidate, lu, u => Field(u, x), out _)))
                        uSpace = candidate;
                }
                if (vSpace is null || uSpace is null)
                    throw Refusal(ModelingDiagnostics.LoftInexact, shift == default
                        ? "The loft's surface beside a rail couldn't be represented exactly: no B-spline of moderate degree holds it."
                        : string.Create(CultureInfo.InvariantCulture, $"The loft's surface beside a rail couldn't be represented exactly: no B-spline of moderate degree holds it. The loft lies {reach:G3} mm from the origin, {reach / size:G3} times its size, where the rounding of its coordinates passes into the surface's slope at its ends: build it nearer the origin and move the part after."), []);
                // The tensor-product interpolation at both Greville sets
                var (un, vn) = (uSpace.Greville(), vSpace.Greville());
                var luU = LoftLu.Of([.. un.Select(x => uSpace.Row(x, 0))])!;
                var luV = LoftLu.Of([.. vn.Select(x => vSpace.Row(x, 0))])!;
                var alongV = un.Select(u => luV.Solve([.. vn.Select(x => Field(u, x))])).ToArray();
                made = new H4[un.Length, vn.Length];
                for (int m = 0; m < vn.Length; m++)
                {
                    var solved = luU.Solve([.. Enumerable.Range(0, un.Length).Select(i => alongV[i][m])]);
                    for (int i = 0; i < un.Length; i++)
                        made[i, m] = shift == default ? solved[i] : solved[i] + H4.OfVector(solved[i].W * shift);
                }
                // Checked against the definition everywhere it is sampled; after the retry, also at places along that it
                // didn't choose its degree at (review 2, N1: its places 0.2, 0.5 and 0.6 of each span are the check's own,
                // so the check alone was no longer a witness apart from them)
                var (uv, _) = uSpace.Distinct();
                var (vv, _) = vSpace.Distinct();
                off = 0;
                (double, double)[] places = wide ? [(0.3, 0.6), (0.7, 0.2), (0.5, 0.5), (0.3, 0.35), (0.7, 0.85), (0.5, 0.05)] : [(0.3, 0.6), (0.7, 0.2), (0.5, 0.5)];
                for (int a = 0; a + 1 < uv.Length; a++)
                    for (int b = 0; b + 1 < vv.Length; b++)
                        foreach (var (fu, fv) in places)
                        {
                            var (u, x) = (uv[a] + (uv[a + 1] - uv[a]) * fu, vv[b] + (vv[b + 1] - vv[b]) * fv);
                            off = Math.Max(off, EvalH(made, uSpace, vSpace, u, x).Point.DistanceTo(At(u, x).P));
                        }
                if (off <= 1e-9 * Math.Max(1, size) || wide)
                    break;
                across = [.. across, .. Enumerable.Range(0, vv.Length - 1).SelectMany(b => new[] { 0.2, 0.5, 0.6 }.Select(f => vv[b] + (vv[b + 1] - vv[b]) * f))];
            }
            if (!(off <= 1e-9 * Math.Max(1, size)))
                throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The loft's surface beside a rail strays {off:G3} mm from what its rails ask, as made."), [("largest", off)]);
            if (bending is not null && Bend())
                continue;
            column.Plain = plain;
            // What the overshoot measure allows here (review 1, S2): each rail's share of how far its map scales the loft's
            // point away from the center (|m| − 1, where it grows) and of how far the rail's own height strays past its
            // crossings; everything where one map of similar sections carries the column, every point a section's carried
            column.RailAllowance = (s, u, x) =>
            {
                if (!blend && left!.Similar)
                    return double.PositiveInfinity;
                var t = tA + (tB - tA) * u;
                var beta = blend ? 1 - t * t * (3 - 2 * t) : 1;
                var p = Planar(frame.Of(EvalH(grid, uBasis, vBasis, u, x).Point));
                var c = Planar(frame.Of(center(x)));
                double allowed = 0;
                foreach (var (map, share) in new[] { (left, beta), (blend ? right : null, 1 - beta) })
                {
                    if (map is null || share <= 0)
                        continue;
                    var g = frame.Of(map.Rail!.AtV(x).Point);
                    var q = Planar(frame.Of(map.Q(x).Point));
                    var m = (Planar(g) - c) / (q - c);
                    var (h0, h1) = (frame.Of(map.Rail.AtV(v[s]).Point).Z, frame.Of(map.Rail.AtV(v[s + 1]).Point).Z);
                    allowed += share * (Math.Max(0, m.Magnitude - 1) * (p - c).Magnitude + Past(g.Z, h0, h1));
                }
                return allowed;
            };
            column.Rails = [.. sides.Where(x => x is not null).Select(x => x!.Rail!.Index)];
            column.Grid = made;
            column.UBasis = uSpace;
            column.VBasis = vSpace;
            column.Cuts = [.. cuts.Where(x => x > 1e-12 && x < 1 - 1e-12).Concat(column.Cuts).Distinct().Order()];
            return;

            // The surface as made against each Curvature end's faces (decision 89720), measured as the end is (at each knot
            // across the column and four points of each span, then every span searched across where all pass, decision
            // 89725); where it isn't within 0.98 of the tolerance, the loft without rails is corrected through the maps
            // (once), or its failing spans refined: true to make it again
            bool Bend()
            {
                // A breakpoint inside a region first, whatever the column's measure: both columns beside it move it alike
                if (!breaksDone)
                {
                    breaksDone = true;
                    if (Correct(ends: true))
                    {
                        plain = new PlainLoft(bending.GridOf(column), column.Basis, column.VBasis);
                        return true;
                    }
                }
                var (values, _) = LoftBasis.DistinctKnots(column.Basis.Knots);
                var spans = values.Length - 1;
                var failing = new bool[spans];
                var (worst, where) = (0.0, column.Curves[0].PointAt(0));
                var (worstEnd, worstAt) = (bending.Ends[0], 0.0);
                // Where the surface leaves the faces at an angle, no bending is measured: the end's own measure refuses it as that
                var turned = false;
                foreach (var end in bending.Ends)
                {
                    var hint = Across(end.Section, end.Faces, column.Curves[end.S].PointAt(0.5), column.Curves[end.S].TangentAt(0.5), null, bending.Cache).Face;
                    double Measure(double u)
                    {
                        var (p, su, sv, suu, suv, svv) = Evaluate2(made, uSpace, vSpace, u, end.X);
                        var normal = su.Cross(sv).Normalized();
                        var loft = new Form(normal, su, sv, suu.Dot(normal), suv.Dot(normal), svv.Dot(normal));
                        var face = Across(end.Section, end.Faces, p, su, hint, bending.Cache).Face;
                        var form = FormOf(face, p, end.Section, bending.Cache);
                        turned |= !(Angle(normal, form.Normal.Dot(normal) < 0 ? -form.Normal : form.Normal) <= AngularTolerance);
                        var w = Compared(loft, form, su, end.Section.Size).Worst;
                        return double.IsFinite(w) ? w : double.PositiveInfinity;
                    }
                    var offs = new double[spans];
                    var ats = new double[spans];
                    double Visit(int a, double u)
                    {
                        var off = Measure(u);
                        if (!(off <= offs[a]))
                            (offs[a], ats[a]) = (off, u);
                        return off;
                    }
                    for (int a = 0; a < spans; a++)
                    {
                        var (lo, hi) = (values[a], values[a + 1]);
                        for (int m = 0; m <= 4; m++)
                            Visit(a, lo + (hi - lo) * m / 5);
                        if (a + 1 == spans)
                            Visit(a, hi);
                    }
                    // Every span searched across once all pass (decision 89725): a field corrected at the Greville points
                    // through a map meets the faces exactly there, and is most off between them, in bumps evenly spaced
                    // points can step over (review 6 of L5)
                    if (!offs.Any(x => !(x <= CurvatureRefined)))
                        for (int a = 0; a < spans; a++)
                        {
                            var span = a;
                            PiecesSearched(values[a], values[a + 1], column.Basis.Degree, end.Faces, bending.Cache, 1e-6 * Math.Max(1, end.Section.Size), u =>
                            {
                                var (p, su, _, _, _, _) = Evaluate2(made, uSpace, vSpace, u, end.X);
                                return (Across(end.Section, end.Faces, p, su, hint, bending.Cache).Face, p);
                            }, u => Visit(span, u));
                        }
                    for (int a = 0; a < spans; a++)
                    {
                        failing[a] |= !(offs[a] <= NearLimit * CurvatureTolerance);
                        if (!(offs[a] <= worst))
                            (worst, worstEnd, worstAt) = (offs[a], end, ats[a]);
                    }
                }
                if (worst <= CurvatureRefined || turned)
                    return false;
                where = EvalH(made, uSpace, vSpace, worstAt, worstEnd.X).Point;
                var named = string.Join(" and ", sides.Where(x => x is not null).Select(x => $"rail {x!.Rail!.Index + 1}").Distinct());
                if (!corrected)
                {
                    corrected = true;
                    if (Correct(ends: false))
                    {
                        plain = new PlainLoft(bending.GridOf(column), column.Basis, column.VBasis);
                        return true;
                    }
                    // Nothing here takes the loft without rails' bending: the rails' maps of similar sections carry the
                    // section along them whatever it does, so their own surface is what bends there
                    throw Refusal(ModelingDiagnostics.LoftRailAgainstEnd, string.Create(CultureInfo.InvariantCulture,
                        $"Beside {named} the loft is the rails' own swung surface, which bends across section {worstEnd.S + 1}, whose end asks curvature, unlike its faces near ({where.X:G6}, {where.Y:G6}, {where.Z:G6}): its curvature there differs from theirs by {worst:G3} of theirs, beyond {CurvatureTolerance:G1}. There the rails carry the section whatever the loft between them does: draw the rails to carry it as the faces bend (each rail and the sections' centre bending alike, as on a surface of revolution about the centre, or translates of one curve), or make the end Tangent."),
                        [("section", worstEnd.S), ("largest", worst), ("tolerance", CurvatureTolerance), ("x", where.X), ("y", where.Y), ("z", where.Z)], worstEnd.Section.Given);
                }
                stalled = Stalled(worst, before, stalled);
                if (refinements >= MostRefinements || stalled >= Stalls)
                    throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                        $"Section {worstEnd.S + 1}'s curvature end couldn't follow its faces' bending beside {named} within {CurvatureTolerance:G1} near ({where.X:G6}, {where.Y:G6}, {where.Z:G6}): it strays {worst:G3} of their curvature there{(refinements < MostRefinements ? ", and refining doesn't bring that down fast enough to reach it, so the loft can't be shown to follow them" : "")}."),
                        [("section", worstEnd.S), ("largest", worst), ("tolerance", CurvatureTolerance), ("x", where.X), ("y", where.Y), ("z", where.Z)], worstEnd.Section.Given);
                before = worst;
                refinements++;
                // Every section's curve, first and second derivatives refined alike (the ends' second derivatives with them:
                // they are corrected afresh on the finer spans)
                Inserted(column, Failing(values, [.. failing]), -1, keepFirst: true);
                plain = new PlainLoft(bending.GridOf(column), column.Basis, column.VBasis);
                corrected = false;
                return true;
            }

            // The loft without rails' second derivative at each end corrected so the surface as made bends as the faces do
            // (decision 89720): there S_vv = 𝒜(U_vv) + terms U_vv doesn't touch, 𝒜 each side's share of its map's linear part
            // (a stop's one, a dissimilar map's m = (g − c)/(q − c) across and one along the axis, a similar map's none), so
            // U_vv moves by 𝒜ᵀn times what the face's bending II(S_v, S_v) is off along its normal n, over |𝒜ᵀn|², at the
            // column's Greville points; its ends at a rail or a stop kept (the rail is the surface there; a stop's is the
            // loft without rails', already the face's), and at a breakpoint inside a region moved once, alike for both columns.
            // The breakpoints inside a region alone (ends), first, whatever the measure, true where one moved; else the
            // points inside, false where 𝒜 is none at all of them
            bool Correct(bool ends)
            {
                var any = false;
                foreach (var end in bending.Ends)
                {
                    var curve = column.Curves[end.S];
                    var basis = curve.Basis;
                    var greville = basis.Greville();
                    var lu = LoftLu.Of([.. greville.Select(u => basis.Row(u, 0))])
                        ?? throw Refusal(ModelingDiagnostics.LoftInexact, "A curvature end's bending beside a rail couldn't be interpolated.", [], end.Section.Given);
                    var hint = Across(end.Section, end.Faces, curve.PointAt(0.5), curve.TangentAt(0.5), null, bending.Cache).Face;
                    var c = Planar(frame.Of(center(end.X)));
                    Vector3D Needed(double u, out bool moves, out double share)
                    {
                        var (p, su, sv, _, _, svv) = Evaluate2(made, uSpace, vSpace, u, end.X);
                        var form = FormOf(Across(end.Section, end.Faces, p, su, hint, bending.Cache).Face, p, end.Section, bending.Cache);
                        var want = form.Of(sv, sv);
                        var off = want - svv.Dot(form.Normal);
                        share = Math.Abs(off) / Math.Max(Math.Abs(want), sv.Dot(sv) / end.Section.Size);
                        Complex a = 0;
                        double h = 0;
                        void Add(SideMap? map, double share)
                        {
                            if (share == 0)
                                return;
                            if (map is null)
                            {
                                (a, h) = (a + share, h + share);
                                return;
                            }
                            if (map.Similar)
                                return;
                            var g = Planar(frame.Of(map.Rail!.AtV(end.X).Point));
                            var q = Planar(frame.Of(map.Q(end.X).Point));
                            (a, h) = (a + share * (g - c) / (q - c), h + share);
                        }
                        if (!blend)
                            Add(left, 1);
                        else
                        {
                            var t = tA + (tB - tA) * u;
                            var beta = 1 - t * t * (3 - 2 * t);
                            Add(left, beta);
                            Add(right, 1 - beta);
                        }
                        var n = form.Normal;
                        var dPlanar = Complex.Conjugate(a) * new Complex(n.Dot(frame.E1), n.Dot(frame.E2));
                        var dAxis = h * n.Dot(frame.E3);
                        var square = dPlanar.Magnitude * dPlanar.Magnitude + dAxis * dAxis;
                        moves = square > 1e-12;
                        if (!moves)
                            return new Vector3D(0, 0, 0);
                        return off / square * (frame.E1 * dPlanar.Real + frame.E2 * dPlanar.Imaginary + frame.E3 * dAxis);
                    }
                    var rhs = new H4[greville.Length];
                    for (int i = 0; i < greville.Length; i++)
                    {
                        var u = greville[i];
                        var atEnd = i == 0 || i == greville.Length - 1;
                        var (brk, free) = i == 0 ? leftBreak : rightBreak;
                        Vector3D delta;
                        if (atEnd != ends || (atEnd && !free))
                            delta = new Vector3D(0, 0, 0);
                        else if (atEnd && bending.AtBreaks.TryGetValue((end.S, brk), out var known))
                            delta = known;
                        else
                        {
                            delta = Needed(u, out var moves, out var share);
                            any |= moves && !atEnd;
                            // A breakpoint already within a thousandth of the tolerance is left (alike for both columns)
                            if (atEnd && share <= 1e-3 * CurvatureTolerance)
                                delta = new Vector3D(0, 0, 0);
                            if (atEnd)
                                bending.AtBreaks[(end.S, brk)] = delta;
                        }
                        any |= ends && delta.Magnitude > 0;
                        rhs[i] = H4.OfVector(curve.Evaluate(u).W / (end.Scale * end.Scale) * delta);
                    }
                    var poles = lu.Solve(rhs);
                    var field = column.SecondDerivatives[end.S]!;
                    for (int i = 0; i < field.Length; i++)
                        field[i] += poles[i];
                }
                return any;
            }
        }
    }
}
