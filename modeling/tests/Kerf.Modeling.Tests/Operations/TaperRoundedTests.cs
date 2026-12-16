// K-19: a taper's rounded corners (decision 2923), the true offset of its outline: each corner the taper opens out rounded
// about the profile's vertex, a cone from the vertex tangent to both its sides. Each volume here is checked against a
// reference worked out apart from Kerf's taper: for a convex profile widening, Steiner's A + P·d + π·d²; for a polygon,
// Steiner's formula with each corner's term (tan of half its turn where it stays sharp, half its turn where it rounds); for
// a letter, Green's theorem on the true offset's section found from the kernel's distances alone (TrueArea), integrated over
// the height by Gauss–Legendre. Every side's points are checked against the true offset (their distance from the profile's
// boundary is the distance moved), and every round's rulings for tangency with its neighbours.
using Kerf.Modeling.Tests.Topology;
using static Kerf.Modeling.Operations;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class TaperRoundedTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static Result<Part> Tapered(Face face, double length, double taper, TaperCorners corners = TaperCorners.Rounded, Vector3D? slant = null,
                                        IEnumerable<Vertex>? at = null) =>
        slant is { } s
            ? Extrude([face], s.Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper), Direction = s, TaperCorners = corners, RoundedCorners = [.. at ?? []] })
            : Extrude([face], length, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper), TaperCorners = corners, RoundedCorners = [.. at ?? []] });

    private static Part Built(Face face, double length, double taper, Vector3D? slant = null, IEnumerable<Vertex>? at = null)
    {
        var made = Tapered(face, length, taper, slant: slant, at: at);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.TaperApproximate);
        Assert.True(made.Value.IsValid);
        return made.Value;
    }

    private static Face Letter(string letter, double size = 10) => TaperProfiles.Letters(letter, size)[0];

    // A round's face: a cone from the vertex, bounded by its two rulings and its arc at the far end (its apex's edge is
    // degenerate, which a face's edges leave out)
    private static List<Face> Rounds(Part part) => [.. part.Faces().Where(f => f.GeometryKind == GeometryKind.Cone && f.Edges().Count == 3)];

    // ---- References ----

    private static readonly double[] GaussX = [-0.9324695142031521, -0.6612093864662645, -0.2386191860831969, 0.2386191860831969, 0.6612093864662645, 0.9324695142031521];
    private static readonly double[] GaussW = [0.1713244923791704, 0.3607615730481386, 0.4679139345726910, 0.4679139345726910, 0.3607615730481386, 0.1713244923791704];

    // ∫ area(d(z)) dz over the height, d moving linearly from 0 to `far`, by 6-point Gauss–Legendre (the area is a smooth
    // function of the distance while the outline keeps its shape)
    private static double Volume(Func<double, double> area, double height, double far)
    {
        double sum = 0;
        for (int k = 0; k < GaussX.Length; k++)
            sum += GaussW[k] * height / 2 * area((1 + GaussX[k]) / 2 * far);
        return sum;
    }

    // The true offset of a face's region by d (outward for d > 0, inward for d < 0; its holes the other way, as a taper's
    // are flipped), worked out from the kernel's distances alone: each edge's offset C ± |d|·n kept where its distance from
    // the face's boundary is |d| (trimmed by halving where it comes nearer), an arc of radius |d| about each vertex where both
    // its edges' offsets reach it, a chord where the halvings leave a corner's two trims; its area by Green's theorem, each
    // piece run with the region on its left, by 10-point Gauss–Legendre on 16 pieces of each stretch kept
    internal static double TrueArea(Face face, double d)
    {
        var boundary = Compound.Create(face.Wires().Select(w => (Shape)w));
        var size = Math.Max(1, face.Bounds().Value.Diagonal);
        var gap = Math.Abs(d);
        double total = 0;
        foreach (var wire in face.Wires())
        {
            var pieces = new List<(Curve3D Curve, double T0, double T1, int Run)>();
            foreach (var edge in wire.OrderedEdges().Value)
            {
                Assert.True(edge.TryGetCurve(out var curve, out var range));
                var mid = (range.Minimum + range.Maximum) / 2;
                var at = curve!.Derivatives(mid, 1);
                var tangent = new Vector3D(at.FirstDerivative.X, at.FirstDerivative.Y, 0).Normalized();
                var inside = face.IsInside(new Point3D(at.Point.X - 1e-5 * size * tangent.Y, at.Point.Y + 1e-5 * size * tangent.X, 0));
                pieces.Add((curve, range.Minimum, range.Maximum, inside ? 1 : -1));
            }
            // The offset point and its derivative: along the run's left normal (into the region) for d < 0, its right for d > 0
            (Vector3D P, Vector3D D) Off((Curve3D Curve, double T0, double T1, int Run) e, double t)
            {
                var q = e.Curve.Derivatives(t, 2);
                var d1 = new Vector3D(q.FirstDerivative.X, q.FirstDerivative.Y, 0);
                var d2 = new Vector3D(q.SecondDerivative.X, q.SecondDerivative.Y, 0);
                var speed = d1.Magnitude;
                var tan = (1 / speed) * d1;
                var dtan = (1 / speed) * (d2 - tan.Dot(d2) * tan);
                var k = (d > 0 ? -1 : 1) * e.Run;
                return (new Vector3D(q.Point.X, q.Point.Y, 0) + gap * new Vector3D(-k * tan.Y, k * tan.X, 0), d1 + gap * new Vector3D(-k * dtan.Y, k * dtan.X, 0));
            }
            bool Kept((Curve3D Curve, double T0, double T1, int Run) e, double t)
            {
                var p = Off(e, t).P;
                return boundary.DistanceTo(new Point3D(p.X, p.Y, 0)) >= gap - 1e-10 * size;
            }
            double Green((Curve3D Curve, double T0, double T1, int Run) e, double a, double b)
            {
                double sum = 0;
                const int parts = 16;
                // (split at a B-spline's knots, where its derivatives jump)
                var cuts = new List<double> { a, b };
                if (e.Curve is BSplineCurve3D spline)
                    cuts.AddRange(spline.Knots.Where(k => k > a && k < b));
                cuts = [.. cuts.Distinct().Order()];
                for (int c = 0; c + 1 < cuts.Count; c++)
                    for (int j = 0; j < parts; j++)
                    {
                        var (lo, hi) = (cuts[c] + (cuts[c + 1] - cuts[c]) * j / parts, cuts[c] + (cuts[c + 1] - cuts[c]) * (j + 1) / parts);
                        foreach (var (x, w) in Gauss10)
                        {
                            var (p, dp) = Off(e, (lo + hi) / 2 + (hi - lo) / 2 * x);
                            sum += w * (hi - lo) / 2 * (p.X * dp.Y - p.Y * dp.X);
                        }
                    }
                return sum / 2;
            }
            var ends = new (Vector3D First, Vector3D Last)?[pieces.Count];
            for (int index = 0; index < pieces.Count; index++)
            {
                var e = pieces[index];
                const int n = 64;
                var ts = Enumerable.Range(0, n + 1).Select(j => e.T0 + (e.T1 - e.T0) * j / n).ToArray();
                var keep = ts.Select(t => Kept(e, t)).ToArray();
                double Change(int j)
                {
                    var (a, b) = (ts[j - 1], ts[j]);
                    for (int step = 0; step < 60; step++)
                    {
                        var m = (a + b) / 2;
                        if (Kept(e, m) == keep[j - 1])
                            a = m;
                        else
                            b = m;
                    }
                    return (a + b) / 2;
                }
                var stretches = new List<(double A, double B)>();
                double? start = keep[0] ? e.T0 : null;
                for (int j = 1; j <= n; j++)
                    if (keep[j] != keep[j - 1])
                    {
                        var at = Change(j);
                        if (keep[j])
                            start = at;
                        else
                        {
                            stretches.Add((start!.Value, at));
                            start = null;
                        }
                    }
                if (start is { } s0)
                    stretches.Add((s0, e.T1));
                foreach (var (a, b) in stretches)
                    total += e.Run * Green(e, a, b);
                if (stretches.Count > 0)
                {
                    var (lo, hi) = (Off(e, stretches[0].A).P, Off(e, stretches[^1].B).P);
                    ends[index] = e.Run > 0 ? (lo, hi) : (hi, lo);
                }
            }
            for (int k = 0; k < pieces.Count; k++)
            {
                var (ia, ib) = (k, (k + 1) % pieces.Count);
                var (ea, eb) = (pieces[ia], pieces[ib]);
                var (ta, tb) = (ea.Run > 0 ? ea.T1 : ea.T0, eb.Run > 0 ? eb.T0 : eb.T1);
                var (pa, pb) = (ea.Curve.Evaluate(ta), eb.Curve.Evaluate(tb));
                if (pa.DistanceTo(pb) > 1e-7 * size)
                {
                    // (the wire's order runs against the region's: the vertex is b's end and a's start)
                    (ta, tb) = (ea.Run > 0 ? ea.T0 : ea.T1, eb.Run > 0 ? eb.T1 : eb.T0);
                    (pa, pb) = (ea.Curve.Evaluate(ta), eb.Curve.Evaluate(tb));
                    if (pa.DistanceTo(pb) > 1e-7 * size)
                        continue;
                    (ea, eb, ta, tb, ia, ib) = (eb, ea, tb, ta, ib, ia);
                }
                if (!Kept(ea, ta) || !Kept(eb, tb))
                {
                    if (ends[ia] is { } ka && ends[ib] is { } kb)
                        total += 0.5 * (ka.Last.X * kb.First.Y - kb.First.X * ka.Last.Y);
                    continue;
                }
                // Both offsets reach the vertex: the arc between them about it
                var v = new Vector3D(pa.X, pa.Y, 0);
                var (na, nb) = ((1 / gap) * (Off(ea, ta).P - v), (1 / gap) * (Off(eb, tb).P - v));
                var sweep = Math.Atan2(na.X * nb.Y - na.Y * nb.X, na.Dot(nb));
                var (t1, t2) = (Math.Atan2(na.Y, na.X), Math.Atan2(na.Y, na.X) + sweep);
                total += 0.5 * (gap * v.X * (Math.Sin(t2) - Math.Sin(t1)) - gap * v.Y * (Math.Cos(t2) - Math.Cos(t1)) + gap * gap * sweep);
            }
        }
        return total;
    }

    private static readonly (double X, double W)[] Gauss10 =
    [
        (-0.9739065285171717, 0.0666713443086881), (-0.8650633666889845, 0.1494513491505806), (-0.6794095682990244, 0.2190863625159820),
        (-0.4333953941292472, 0.2692667193099963), (-0.1488743389816312, 0.2955242247147529), (0.1488743389816312, 0.2955242247147529),
        (0.4333953941292472, 0.2692667193099963), (0.6794095682990244, 0.2190863625159820), (0.8650633666889845, 0.1494513491505806),
        (0.9739065285171717, 0.0666713443086881),
    ];

    // The furthest any point of a side is from the true offset, on a 41 × 7 grid of each side face's parameters, kept where
    // it lies on its face: its distance from the profile's boundary, slid back by the slant, against the distance moved
    internal static double FurthestFromTrueOffset(Part part, Face profile, Vector3D direction, double taper)
    {
        var boundary = Compound.Create(profile.Wires().Select(w => (Shape)w));
        var up = profile.NormalAt().Normalized();
        var origin = profile.OuterWire().Value.Edges()[0].PositionAt(0);
        var height = direction.Dot(up);
        var far = direction.Magnitude * Math.Tan(taper * Math.PI / 180);
        double most = 0;
        foreach (var side in part.Faces())
        {
            if (side.GeometryKind == GeometryKind.Plane && Math.Abs(side.NormalAt(0.5, 0.5).Normalized().Dot(up)) > 1 - 1e-12)
                continue;
            for (int j = 1; j < 7; j++)
                for (int i = 0; i <= 40; i++)
                {
                    var p = side.PositionAt(i / 40.0, j / 7.0);
                    if (side.DistanceTo(p) > 1e-9)
                        continue;
                    var phi = (p - origin).Dot(up) / height;
                    var q = p - phi * direction;
                    most = Math.Max(most, Math.Abs(boundary.DistanceTo(q) - phi * Math.Abs(far)));
                }
        }
        return most;
    }

    // The largest angle between a round's normal and its neighbour's, at five points along each of its rulings: G1 is nothing
    internal static double LargestKink(Part part, Face profile)
    {
        var up = profile.NormalAt().Normalized();
        var faces = part.Faces();
        double most = 0;
        foreach (var round in Rounds(part))
            foreach (var edge in round.Edges())
            {
                var other = faces.FirstOrDefault(x => !x.IsSame(round) && x.Edges().Any(e => e.IsSame(edge)));
                if (other.IsEmpty || (other.GeometryKind == GeometryKind.Plane && Math.Abs(other.NormalAt(0.5, 0.5).Normalized().Dot(up)) > 1 - 1e-12))
                    continue;
                for (int k = 1; k <= 5; k++)
                {
                    var at = edge.PositionAt(k / 6.0);
                    var (a, b) = (round.NormalAt(at).Normalized(), other.NormalAt(at).Normalized());
                    most = Math.Max(most, Math.Acos(Math.Min(1, Math.Abs(a.Dot(b)))));
                }
            }
        return most;
    }

    // ---- A taper that doesn't ask for rounded corners is built as before ----

    // A representative third of the K3e corpus (the K3c review's sweep, the spike's and K3d's adversarial cases, K3e's own),
    // each as 4bd14d67c built or refused it, before rounded corners: the volume it held, or the code and bound it was refused
    // with. The whole corpus, 557 tapers, gave the same results, codes, bounds and words (but the corner-unmet's) to the bit
    // on one machine (the branch's report); here volumes within 1e-9 of themselves and bounds within 1e-9 of the length, as
    // the platforms' mathematics libraries differ in their last places and the trace's stopping decisions may follow them
    [Theory]
    [InlineData("O", 1, 1, 16.629279946084957, null)]
    [InlineData("D", 1, 0.75, 16.795963846465376, null)]
    [InlineData("neg O", 1, -20, 24.09901104532297, null)]
    [InlineData("A", 1, 1, 13.964037918609241, null)]
    [InlineData("B", 1, 1, 18.245715584583333, null)]
    [InlineData("S", 1, 1, 14.880957245798696, null)]
    [InlineData("a", 1, 1, 12.458820316395409, null)]
    [InlineData("e", 1, 1, 11.824605243327143, null)]
    [InlineData("g", 1, 1, 15.767521755938532, null)]
    [InlineData("s", 1, 1, 10.091491542467216, null)]
    [InlineData("t", 1, 1, 6.970933137532241, null)]
    [InlineData("8", 1, 1, 15.018265198007612, null)]
    [InlineData("&", 1, 1, 16.11980104208652, null)]
    [InlineData("arch", 4, 20, 1422.51279582432, null)]
    [InlineData("blob", 4, 10, 1714.0325065761476, null)]
    [InlineData("half disc", 5.5, -60, 2781.636006382317, null)]
    [InlineData("plate near hole", 5, 10, 1009.2614519261223, null)]
    [InlineData("near-tangent", 4, 5, 666.7814726642583, null)]
    [InlineData("near-tangent", 4, -5, 744.453636410703, null)]
    [InlineData("run-on square", 4, -10, 761.712359255844, null)]
    [InlineData("p", 1, 1, 0.1707520484924316, "modeling.taper-corner-gap")]
    [InlineData("y", 1, 1, 0.648380696773529, "modeling.taper-corner-gap")]
    [InlineData("4", 1, 1, 0.058574110269546516, "modeling.taper-corner-gap")]
    [InlineData("4", 1, 0.5, 0.11715716123580934, "modeling.taper-corner-gap")]
    [InlineData("chamfered rectangle", 6, 45, 0.7071067839860916, "modeling.taper-changes-shape")]
    [InlineData("ellipse", 2, 10, 1.1342563666403296, "modeling.taper-changes-shape")]
    public void A_taper_with_sharp_corners_is_built_as_before_rounded_corners(string name, double length, double taper, double figure, string? refused)
    {
        var face = name switch
        {
            "neg O" => Letter("O"),
            "arch" => TaperProfiles.Arch(),
            "blob" => TaperProfiles.Blob(),
            "half disc" => TaperProfiles.HalfDisc(),
            "plate near hole" => global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-12 * 0.5, 12 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1.5)).Value]).Value.Moved(Placement.At(new Point3D(0, 4, 0))).Reversed()]).Value,
            "near-tangent" => global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value, new Bezier(P(0, 0), P(5, 5 * Math.Tan(1e-5)), P(10, 5), P(10, 10)).Edge,
                                                   global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(-10, 10)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, 0)).Value]).Value).Value,
            "run-on square" => global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value,
                                                    new Bezier(P(0, 0), P(6, 2), P(10, 6), P(10, 10)).Edge, global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(-10, 10)).Value]).Value).Value,
            "chamfered rectangle" => TaperProfiles.ChamferedRectangle(),
            "ellipse" => global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 20, 2))).Value]).Value).Value,
            _ => Letter(name),
        };
        foreach (var made in new[] { Extrude([face], length, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper) }), Tapered(face, length, taper, TaperCorners.Sharp) })
        {
            if (refused is null)
            {
                Assert.True(made.IsSuccess, made.Error?.Message);
                Assert.Equal(figure, made.Value.Volume, 1e-9 * figure);
                continue;
            }
            Assert.False(made.IsSuccess);
            Assert.Equal(refused, made.Error!.Code.ToString());
            Assert.True(made.Error.TryGetValue(DiagnosticValue.Bound, out var bound));
            Assert.Equal(figure, bound, 1e-9 * length);
        }
    }

    // ---- Polygons and convex profiles, by Steiner's formula ----

    [Theory]
    [InlineData(-10, 2)]
    [InlineData(-30, 5)]
    [InlineData(-60, 1)]
    [InlineData(-0.01, 1)]
    public void A_square_widening_rounds_each_corner_with_a_cone_from_its_vertex(double taper, double length)
    {
        // Widened by d a square of side a holds a² + 4a·d + π·d²: its sides moved out, and a quarter disc at each corner
        var square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var part = Built(square, length, taper);
        Assert.Equal(4, Rounds(part).Count);
        var tan = Math.Tan(-taper * Math.PI / 180);
        var expected = Volume(d => 100 + 40 * d + Math.PI * d * d, length, length * tan);
        Assert.Equal(expected, part.Volume, 1e-9 * expected);
        Assert.InRange(FurthestFromTrueOffset(part, square, new Vector3D(0, 0, length), taper), 0, 1e-9);
        Assert.InRange(LargestKink(part, square), 0, 1e-9);
        // Each round's arc at the far end is a quarter circle of radius d about the vertex moved up
        foreach (var round in Rounds(part))
            Assert.Equal(Math.PI * length * tan * Math.Sqrt(length * length * (1 + tan * tan)) / 4, round.Area, 1e-6 * round.Area);
    }

    [Fact]
    public void A_square_narrowing_keeps_its_corners_sharp_and_is_the_sharp_taper_exactly()
    {
        // Every corner closes as it narrows: no corner rounds, so the taper is built as with sharp corners, to the bit
        var square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var (rounded, sharp) = (Built(square, 2, 10), Tapered(square, 2, 10, TaperCorners.Sharp).Value);
        Assert.Empty(Rounds(rounded));
        Assert.Equal(sharp.Volume, rounded.Volume);
        Assert.Equal(sharp.Faces().Count, rounded.Faces().Count);
    }

    [Theory]
    [InlineData(10, 2)]
    [InlineData(-10, 2)]
    [InlineData(20, 3)]
    [InlineData(-45, 1)]
    public void An_L_rounds_the_corners_its_taper_opens_and_keeps_those_it_closes_sharp(double taper, double length)
    {
        // An L 10 × 10, its arms 3 wide: area 51, perimeter 40, five convex corners of 90° and one concave. Moved by d (out
        // positive) it holds 51 + 40·d + c·d², each corner adding to c tan 45° = 1 where it stays sharp (a convex corner
        // narrowing, d < 0, or the concave one widening, as −1) and a quarter turn's π/4 where it rounds (the five convex
        // ones widening, or the concave one narrowing, as −π/4)
        var l = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([P(0, 0), P(10, 0), P(10, 3), P(3, 3), P(3, 10), P(0, 10)], closed: true).Value).Value;
        var part = Built(l, length, taper);
        var widening = taper < 0;
        Assert.Equal(widening ? 5 : 1, Rounds(part).Count);
        var c = widening ? 5 * Math.PI / 4 - 1 : 5 - Math.PI / 4;
        var expected = Volume(d => 51 + 40 * d + c * d * d, length, -length * Math.Tan(taper * Math.PI / 180));
        Assert.Equal(expected, part.Volume, 1e-9 * expected);
        Assert.InRange(FurthestFromTrueOffset(part, l, new Vector3D(0, 0, length), taper), 0, 1e-9);
        Assert.InRange(LargestKink(part, l), 0, 1e-9);
    }

    [Theory]
    [InlineData("half disc", -20, 2)]
    [InlineData("half disc", -60, 5.5)]
    [InlineData("arch", -20, 4)]
    [InlineData("arch", -5, 4)]
    [InlineData("D-shaft", -30, 2)]
    public void A_convex_profile_widening_holds_steiners_volume_its_curved_corners_rounded(string name, double taper, double length)
    {
        // Any convex region widened by d holds A + P·d + π·d², whatever its sides: the half disc's arc meets its line at two
        // right angles, the arch's Bézier meets its line at two sharper ones, the D-shaft's arc meets its flat. Each corner's
        // round is a cone from the vertex, tangent to an arc's cone, a Bézier's ruled side or a line's plane
        var face = name switch
        {
            "half disc" => TaperProfiles.HalfDisc(),
            "arch" => TaperProfiles.Arch(),
            _ => TaperProfiles.DShaft(),
        };
        var part = Built(face, length, taper);
        Assert.Equal(2, Rounds(part).Count);
        var (area, perimeter) = (face.Area, face.OuterWire().Value.Length);
        var expected = Volume(d => area + perimeter * d + Math.PI * d * d, length, -length * Math.Tan(taper * Math.PI / 180));
        Assert.Equal(expected, part.Volume, 1e-8 * expected);
        var direction = face.NormalAt().Normalized() * length;
        Assert.InRange(FurthestFromTrueOffset(part, face, direction, taper), 0, 1e-7);
        Assert.InRange(LargestKink(part, face), 0, 1e-7);
    }

    [Fact]
    public void A_slanted_taper_rounds_with_oblique_cones()
    {
        // Along (1, 0, 4) each section is the true offset slid by the slant: a round is the oblique cone from the vertex
        var square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var slant = new Vector3D(1, 0, 4);
        var part = Built(square, slant.Magnitude, -10, slant);
        var tan = Math.Tan(10 * Math.PI / 180);
        var expected = Volume(d => 100 + 40 * d + Math.PI * d * d, 4, slant.Magnitude * tan);
        Assert.Equal(expected, part.Volume, 1e-9 * expected);
        Assert.InRange(FurthestFromTrueOffset(part, square, slant, -10), 0, 1e-8);
    }

    [Fact]
    public void A_plate_with_a_hole_rounds_where_its_region_opens()
    {
        // A 20 × 20 plate with a 6 × 6 hole, narrowing: its outline's corners close (sharp), its hole widens with it (flipped)
        // and the hole's corners, concave for the plate, round. The section is the plate's region moved in by d:
        // (400 − 80·d + 4·d²) less (36 + 24·d + π·d²)
        var plate = global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(6 / 2.0, 6 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(6 / 2.0, 6 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(6 / -2.0, 6 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(6 / -2.0, 6 / 2.0, 0))], closed: true).Value]).Value;
        var part = Built(plate, 3, 10);
        Assert.Equal(4, Rounds(part).Count);
        var expected = Volume(d => 400 - 80 * d + 4 * d * d - (36 + 24 * d + Math.PI * d * d), 3, 3 * Math.Tan(10 * Math.PI / 180));
        Assert.Equal(expected, part.Volume, 1e-9 * expected);
        Assert.InRange(FurthestFromTrueOffset(part, plate, new Vector3D(0, 0, 3), 10), 0, 1e-9);
    }

    // ---- Letters, against Green's theorem on the true offset ----

    // K3e's never-meet list (decision 2936): each refused taper-corner-unmet with sharp corners, at a corner whose sides,
    // carried on past their ends, curve away from each other. With rounded corners no side is carried on there
    [Theory]
    [InlineData("y", 1, 1)]
    [InlineData("y", 2, 1)]
    [InlineData("y", 1, 2)]
    [InlineData("4", 1, 1)]
    [InlineData("4", 0.5, 1)]
    [InlineData("4", 2, 1)]
    [InlineData("4", 1, 2)]
    [InlineData("p", 0.5, 1)]
    [InlineData("B", 5, 1)]
    [InlineData("&", -20, 1)]
    public void A_letter_whose_sharp_corner_never_meets_is_built_rounded(string letter, double taper, double length)
    {
        var face = Letter(letter);
        var sharp = Tapered(face, length, taper, TaperCorners.Sharp);
        Assert.False(sharp.IsSuccess);
        Assert.Equal(ModelingDiagnostics.TaperCornerGap, sharp.Error!.Code);
        var made = Tapered(face, length, taper);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.TaperApproximate);
        var part = made.Value;
        Assert.True(part.IsValid);
        Assert.NotEmpty(Rounds(part));
        var direction = face.NormalAt().Normalized() * length;
        Assert.InRange(FurthestFromTrueOffset(part, face, direction, taper), 0, 1e-7);
        Assert.InRange(LargestKink(part, face), 0, 1e-7);
        var expected = Volume(d => TrueArea(face, d), length, -length * Math.Tan(taper * Math.PI / 180));
        Assert.Equal(expected, part.Volume, 1e-8 * expected);
    }

    [Fact]
    public void A_B_drawn_in_is_rounded_and_its_holes_meeting_its_outline_said()
    {
        // Liberation Sans's B narrowing 20° over 1: with sharp corners a concave corner's sides part 0.042 along; rounded,
        // it is built, and its holes, widening, meet its outline part way, which is warned as with any taper (decision
        // 2937, amended)
        var b = Letter("B");
        Assert.Equal(ModelingDiagnostics.TaperCornerGap, Tapered(b, 1, 20, TaperCorners.Sharp).Error!.Code);
        var made = Tapered(b, 1, 20);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.NotEmpty(Rounds(made.Value));
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.TaperChangesShape && !d.IsError);
    }

    [Theory]
    [InlineData(-1)]
    [InlineData(-5)]
    public void A_spike_widening_is_rounded_at_its_tip(double taper)
    {
        // A sharp spike between two Béziers, its tip about 1° (the K3e review's): widened, its tip's sides carried on part
        // after a move of 0.00103 with sharp corners; rounded, the tip turns nearly a half turn about its vertex
        var spike = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new Bezier(P(-5, 0), P(-2, 3), P(-0.05, 8), P(0, 10)).Edge,
                                         new Bezier(P(0, 10), P(0.05, 8), P(2, 3), P(5, 0)).Edge, global::Kerf.Construction.ShapeFactory.Line(P(5, 0), P(-5, 0)).Value]).Value).Value;
        Assert.Equal(ModelingDiagnostics.TaperCornerGap, Tapered(spike, 1, taper, TaperCorners.Sharp).Error!.Code);
        var part = Built(spike, 1, taper);
        Assert.Equal(3, Rounds(part).Count);
        Assert.InRange(FurthestFromTrueOffset(part, spike, spike.NormalAt().Normalized(), taper), 0, 1e-7);
        Assert.InRange(LargestKink(part, spike), 0, 1e-7);
        var expected = Volume(d => TrueArea(spike, d), 1, Math.Tan(-taper * Math.PI / 180));
        Assert.Equal(expected, part.Volume, 1e-8 * expected);
    }

    // ---- Where the rounded outline changes shape ----

    [Fact]
    public void A_p_whose_curve_folds_is_refused_where_it_folds_and_built_just_short()
    {
        // Liberation Sans's p drawn in 1°: rounded, its corner no longer parts (0.1708 along with sharp corners), but a Bézier's
        // end curving at radius 0.0108 folds once drawn in by that, 0.6178 along (decision 2938): the true offset gains a cusp
        // there, a change of shape. 0.99 of the bound builds, 1.01 is refused at the same bound
        var p = Letter("p");
        var refused = Tapered(p, 1, 1);
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, refused.Error!.Code);
        Assert.True(refused.Error.TryGetValue(DiagnosticValue.Bound, out var bound));
        Assert.Equal(0.6178, bound, 1e-4);
        Built(p, 0.99 * bound, 1);
        var over = Tapered(p, 1.01 * bound, 1);
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, over.Error!.Code);
        Assert.True(over.Error.TryGetValue(DiagnosticValue.Bound, out var again));
        Assert.Equal(bound, again, 1e-6 * bound);
    }

    [Theory]
    [InlineData(-10)]
    [InlineData(-30)]
    public void A_slot_widening_closes_where_its_rounded_sides_meet(double taper)
    {
        // A 20 × 20 square with a slot 2 wide in from its side: widened, its sides move out 1 into the slot each and meet
        // there, at 1 / tan α along. The slot's mouth's corners, convex, round; its floor's, concave, stay sharp
        var slotted = TaperProfiles.SlottedSquare();
        var at = 1 / Math.Tan(-taper * Math.PI / 180);
        var refused = Tapered(slotted, 1.5 * at, taper);
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, refused.Error!.Code);
        Assert.True(refused.Error.TryGetValue(DiagnosticValue.Bound, out var bound));
        Assert.Equal(at, bound, 1e-8 * at);
        var part = Built(slotted, 0.99 * at, taper);
        Assert.Equal(6, Rounds(part).Count);
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, Tapered(slotted, 1.01 * at, taper).Error!.Code);
    }

    // ---- Which corners are rounded ----

    [Fact]
    public void Only_the_vertices_named_are_rounded()
    {
        // A square widening with one corner named: that one a quarter disc, the other three sharp (each adding d²)
        var square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var corner = square.Vertices().MaxBy(v => v.X + 2 * v.Y);
        var part = Built(square, 2, -10, at: [corner]);
        var round = Assert.Single(Rounds(part));
        Assert.Contains(round.Vertices(), v => v.Point.DistanceTo(corner.Point) < 1e-9);
        var expected = Volume(d => 100 + 40 * d + (3 + Math.PI / 4) * d * d, 2, 2 * Math.Tan(10 * Math.PI / 180));
        Assert.Equal(expected, part.Volume, 1e-9 * expected);
    }

    [Fact]
    public void Vertices_named_with_sharp_corners_or_off_the_profile_are_refused()
    {
        var square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var corner = square.Vertices()[0];
        KerfAssert.Throws<ArgumentException>(() => Tapered(square, 2, -10, TaperCorners.Sharp, at: [corner]));
        KerfAssert.Throws<ArgumentException>(() => Tapered(square, 2, -10, at: [global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3))]));
        KerfAssert.Throws<ArgumentException>(() => Extrude(square, 2, new ModelExtrudeOptions { Taper = Angle.FromDegrees(-10), Direction = new Vector3D(0, 0, 2), RoundedCorners = [corner], Clean = false }));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Extrude(square, 2, new ModelExtrudeOptions { Taper = Angle.FromDegrees(-10), Direction = new Vector3D(0, 0, 2), TaperCorners = (TaperCorners)7, Clean = false }));
    }

    [Fact]
    public void A_default_array_of_vertices_rounds_every_corner()
    {
        var square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var made = Extrude([square], 2, new ModelExtrudeOptions { Taper = Angle.FromDegrees(-10), TaperCorners = TaperCorners.Rounded, RoundedCorners = default });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(4, Rounds(made.Value).Count);
    }

    [Fact]
    public void The_shorthand_rounds_as_the_option_does()
    {
        var square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var made = Extrude(square, 2, new ModelExtrudeOptions { Taper = Angle.FromDegrees(-10), Direction = new Vector3D(0, 0, 2), TaperCorners = TaperCorners.Rounded, Clean = false }).Value.Solids()[0];
        Assert.Equal(Built(square, 2, -10).Volume, made.Volume);
    }

    // The square's corners as the cap at its far end has them, each's distance from the profile's boundary against the move
    private static double FurthestCorner(Part part, Face profile, double far)
    {
        var boundary = Compound.Create(profile.Wires().Select(w => (Shape)w));
        var top = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z);
        return top.Vertices().Max(v => Math.Abs(boundary.DistanceTo(new Point3D(v.X, v.Y, 0)) - Math.Abs(far)));
    }

    [Theory]
    [InlineData(0.99, 0)]
    [InlineData(1.01, 4)]
    public void A_round_is_kept_sharp_only_where_its_sharp_corner_is_within_the_tolerance_of_it(double times, int rounds)
    {
        // A square widened by s: its sharp corner lies s·(sec 45° − 1) from its round, which is the edges' tolerance, 1e-7,
        // at s = 2.41421e-7 (a taper of 1.38324e-5° over 1). Just short of it the corners are kept sharp, within the
        // tolerance of the true offset; just past it they are rounded, on it (decision 2924)
        var square = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([P(0, 0), P(10, 0), P(10, 10), P(0, 10)], closed: true).Value).Value;
        var limit = 1e-7 / (Math.Sqrt(2) - 1);
        var far = times * limit;
        var part = Built(square, 1, -Math.Atan(far) * 180 / Math.PI);
        Assert.Equal(rounds, Rounds(part).Count);
        Assert.InRange(FurthestCorner(part, square, far), 0, rounds == 0 ? 1e-7 : 1e-12);
        Assert.InRange(FurthestFromTrueOffset(part, square, new Vector3D(0, 0, 1), -Math.Atan(far) * 180 / Math.PI), 0, 1e-7);
    }

    [Fact]
    public void A_square_widened_by_a_hundred_thousandth_of_a_degree_is_rounded()
    {
        // The review's: widened −3.644e-5° over 1 its corners were kept sharp, 2.634e-7 mm off the true offset, and said
        // nothing; its rounds, of radius 6.36e-7 at the far end, are built
        var square = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([P(0, 0), P(10, 0), P(10, 10), P(0, 10)], closed: true).Value).Value;
        var part = Built(square, 1, -3.644e-5);
        Assert.Equal(4, Rounds(part).Count);
        Assert.InRange(FurthestCorner(part, square, Math.Tan(3.644e-5 * Math.PI / 180)), 0, 1e-12);
    }

    [Fact]
    public void A_round_too_small_to_be_an_edge_is_refused_where_its_sharp_corner_would_stray()
    {
        // A spike's tip turning 177° widened 1e-6° over 1: its sharp corner would lie 6.9e-7 mm from its round, past the
        // tolerance, and the round, of radius 1.75e-8 at the far end, can't be an edge; so the taper is refused, saying so
        var spike = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new Bezier(P(-5, 0), P(-2, 3), P(-0.05, 8), P(0, 10)).Edge,
                                         new Bezier(P(0, 10), P(0.05, 8), P(2, 3), P(5, 0)).Edge, global::Kerf.Construction.ShapeFactory.Line(P(5, 0), P(-5, 0)).Value]).Value).Value;
        var made = Tapered(spike, 1, -1e-6);
        Assert.Equal(ModelingDiagnostics.TaperNotOffset, made.Error!.Code);
        Assert.Contains("too small to be an edge", made.Error.Message);
        Assert.Contains("TaperCorners.Sharp", made.Error.Message);
        // The p at that taper keeps its corners sharp, each within the tolerance of its round, and is built
        Built(Letter("p"), 1, 1e-6);
    }

    // ---- Its record ----

    [Fact]
    public void A_round_is_generated_from_the_vertex_it_rounds()
    {
        // The square widening: its 4 sides, 4 rounds and its top new; each round, its arc at the top and its two rulings the
        // vertex's making; each profile edge the bottom's, rebuilt, and made its side
        var square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var part = Built(square, 2, -10);
        Assert.NotNull(part.History);
        Assert.Equal(9, part.Faces(Select.New).Value.Count);
        foreach (var vertex in square.Vertices())
        {
            var made = part.History!.Generated(vertex);
            var round = Assert.Single(made, g => g.IsFace());
            Assert.Equal(GeometryKind.Cone, ((Face)round).GeometryKind);
            Assert.Contains(made, g => g.IsEdge() && ((Edge)g).GeometryKind == GeometryKind.Circle);
            Assert.Single(part.History!.Modified(vertex));
        }
        foreach (var edge in square.Edges())
            Assert.Single(part.History!.Generated(edge), g => g.IsFace());
    }

    // ---- Shells ----

    [Theory]
    [InlineData(0.3, JoinKind.Arc)]
    [InlineData(0.3, JoinKind.Intersection)]
    [InlineData(-0.3, JoinKind.Arc)]
    [InlineData(-0.3, JoinKind.Intersection)]
    public void A_rounded_taper_offset_whole_is_checked_and_where_it_fails_says_the_kernel_cant_move_a_cone_at_its_apex(double thickness, JoinKind kind)
    {
        // Offset whole, a rounded taper is the kernel's offset's, which mostly fails at each round's apex with either join,
        // as at a cone's, and sometimes builds (decision 2925): what it builds is checked as a shell is (decision 2922),
        // and a failure says why, not that another join may work. The review's square at (0, 0) to (10, 10), and centred
        foreach (var square in new[] { global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([P(0, 0), P(10, 0), P(10, 10), P(0, 10)], closed: true).Value).Value, global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value })
        {
            var part = Built(square, 5, -10);
            var offset = Offset(part, thickness, new ModelOffsetOptions { Join = kind });
            if (offset.IsSuccess)
                continue;
            Assert.Contains("rounded corners", offset.Error!.Message);
            Assert.Contains("can't move a cone at its apex, with either join", offset.Error.Message);
            Assert.DoesNotContain("another kind of join may work", offset.Error.Message, StringComparison.OrdinalIgnoreCase);
        }
    }

    [Fact]
    public void A_rounded_taper_offset_whole_mitred_is_never_a_solid_of_the_wrong_size()
    {
        // The kernel's offset ran each round's offset cone on past the floor to its own tip, a shell it called wrong, and its
        // repair was a valid solid 0.4% too big (741.08, the square centred; 741.07 at (0, 0) to (10, 10)) which every check
        // passed (decision 2817). The right solid: the section Sq ⊕ B(z tan α + t / cos α) from z = −t to 5 + t, mitred at
        // the caps, integrated exactly (its area is a quadratic in z, so Simpson's rule is exact)
        double tan = Math.Tan(10 * Math.PI / 180), t = 0.3, grown = t / Math.Cos(10 * Math.PI / 180);
        double Section(double z) => 100 + 40 * (z * tan + grown) + Math.PI * Math.Pow(z * tan + grown, 2);
        double exact = (5 + 2 * t) / 6 * (Section(-t) + 4 * Section(2.5) + Section(5 + t));
        Assert.Equal(738.1854214, exact, 6);
        foreach (var square in new[] { global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([P(0, 0), P(10, 0), P(10, 10), P(0, 10)], closed: true).Value).Value, global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value })
        {
            // It fails, saying why; were it ever built, it would have to be the exact solid, and this test would change
            var offset = Offset(Built(square, 5, -10), t, new ModelOffsetOptions { Join = JoinKind.Intersection });
            Assert.False(offset.IsSuccess, offset.IsSuccess ? $"built {offset.Value.Volume} where {exact} is exact: pin the new outcome" : "");
            Assert.Contains("rounded corners", offset.Error!.Message);
        }
    }

    [Fact]
    public void A_rounded_tapers_shell_thickened_mitred_is_never_a_solid_of_the_wrong_size()
    {
        // The kernel's Thicken of the taper's closed shell by 0.3 with mitred joins gave 148.8232707 (the square at the origin's
        // corner) and 148.8324743 (centred), the offset cones crossing the floor's offset, with nothing said: the thickening
        // wasn't checked for crossing faces, as the offset was (review 1). The exact thickening is the exact offset less the taper
        double tan = Math.Tan(10 * Math.PI / 180), t = 0.3, grown = t / Math.Cos(10 * Math.PI / 180);
        double Section(double z) => 100 + 40 * (z * tan + grown) + Math.PI * Math.Pow(z * tan + grown, 2);
        double offsetExact = (5 + 2 * t) / 6 * (Section(-t) + 4 * Section(2.5) + Section(5 + t));
        var mitred = new Kerf.Offsets.OffsetOptions { Tolerance = 1e-5, IntersectAllFaces = true, Join = Kerf.Geometry.JoinKind.Intersection, RemoveInternalEdges = true };
        foreach (var square in new[] { global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([P(0, 0), P(10, 0), P(10, 10), P(0, 10)], closed: true).Value).Value, global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value })
        {
            Kerf.Topology.Shape part = Built(square, 5, -10);
            double exact = offsetExact - Kerf.Measurement.MeasureOperations.IntegrateVolume(part).Value;
            Assert.Equal(145.9521020, exact, 6);
            var thick = Kerf.Offsets.OffsetOperations.Thicken(part.AllShells().Single(), t, mitred);
            Assert.False(thick.IsSuccess, thick.IsSuccess ? $"built {Kerf.Measurement.MeasureOperations.IntegrateVolume(thick.Value.Shape).Value} where {exact} is exact: pin the new outcome" : "");
            Assert.Equal(Kerf.DiagnosticCode.InvalidResult, thick.Error!.Code);
            Assert.Contains("its faces cross each other where an offset cone runs on towards its apex", thick.Error.Message);
            // What was made is carried, and is the wrong solid. Its eight edges down the corners grew to 1.79 (vertices to 2.1):
            // the faces' figure (148.82 to 148.84 before the edge strips, decision 90401, placeholder) moved by 0.47 with the
            // point it was taken about; closed on the edges' curves 145.52 to 145.64, still 0.13 apart as the faces cross;
            // a mesh of it holds 121.9. None is the exact 145.952
            Assert.True(thick.TryGetInvalid(out var made));
            Assert.InRange(Kerf.Measurement.MeasureOperations.IntegrateVolume(made.Shape).Value, 145.5, 145.7);
        }
    }

    [Fact]
    public void A_rounded_taper_shelled_with_the_arc_join_where_it_fails_points_to_the_intersection_join()
    {
        // Liberation Sans's y narrowing 1° over 1, rounded, shelled 0.1 inwards open at its top: with the arc join it is the
        // kernel's offset's (a concave corner kept sharp within the tolerance, its edge curved), which can't move a round's
        // apex; with the intersection join it is built exactly, and the arc join's failure says so (decision 2925)
        var y = Letter("y");
        var part = Built(y, 1, 1);
        var top = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z);
        var arc = Offset(part, -0.1, new ModelOffsetOptions { Openings = [top], Join = JoinKind.Arc });
        Assert.False(arc.IsSuccess);
        Assert.Contains("with the intersection join Kerf shells this taper exactly", arc.Error!.Message);
        Assert.DoesNotContain("either join", arc.Error.Message);
        var sharp = Offset(part, -0.1, new ModelOffsetOptions { Openings = [top], Join = JoinKind.Intersection });
        Assert.True(sharp.IsSuccess, sharp.Error?.Message);
    }

    [Fact]
    public void A_cone_offset_whole_is_built_exactly()
    {
        // A cone from its apex, no taper, centred so moved: refused by OCCT's check of its input, which read the surface
        // unplaced, and with the arc join its tip's sphere was built about rounding's axis (decision 2817). Now exact: with the
        // arc join by Steiner's formula (its volume, area, integral of mean curvature over the side and the rim, a whole
        // sphere); mitred, the cone grown to its base's plane moved; inwards, either join, the cone shrunk
        var cone = Cone.Make(5, 0, 5).Value;
        double r2 = Math.Sqrt(2), t = 0.3;
        double volume = Math.PI * 125 / 3, area = Math.PI * 25 * r2 + 25 * Math.PI, mean = 5 * Math.PI + 5 * Math.PI * 3 * Math.PI / 4;
        Assert.Equal(volume + area * t + mean * t * t + 4 * Math.PI / 3 * t * t * t, Offset(cone, t, new ModelOffsetOptions { Join = JoinKind.Arc }).Value.Volume, 6);
        Assert.Equal(Math.PI / 3 * Math.Pow(5 + t + t * r2, 3), Offset(cone, t, new ModelOffsetOptions { Join = JoinKind.Intersection }).Value.Volume, 6);
        foreach (var kind in new[] { JoinKind.Arc, JoinKind.Intersection })
            Assert.Equal(Math.PI / 3 * Math.Pow(5 - t - t * r2, 3), Offset(cone, -t, new ModelOffsetOptions { Join = kind }).Value.Volume, 6);
    }

    [Theory]
    [InlineData(JoinKind.Intersection)]
    [InlineData(JoinKind.Arc)]
    public void A_rounded_taper_is_shelled_exactly(JoinKind kind)
    {
        // The square widening 10° over 5, rounded, shelled 0.5 inwards open at its top: recognised as the rounded taper, its
        // inside the taper carried on and moved, rounded where it opens (above the moved apex) and sharp below it, where
        // the corner closes. The inside's section at height z is the square moved out by z·tan α − t / cos α
        var square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var part = Built(square, 5, -10);
        var taper = TaperHollow.Recognise(part.Solids()[0]);
        Assert.NotNull(taper);
        Assert.Equal(4, taper!.Rounding!.At.Count);
        var top = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z);
        var shelled = Offset(part, -0.5, new ModelOffsetOptions { Openings = [top], Join = kind });
        Assert.True(shelled.IsSuccess, shelled.Error?.Message);
        var a = 10 * Math.PI / 180;
        static double Area(double d) => 100 + 40 * d + (d > 0 ? Math.PI : 4) * d * d;
        double Integral(Func<double, double> f, double lo, double hi)
        {
            double sum = 0;
            const int pieces = 64;
            for (int i = 0; i < pieces; i++)
                foreach (var (x, w) in Gauss10)
                {
                    var (l, h) = (lo + (hi - lo) * i / pieces, lo + (hi - lo) * (i + 1) / pieces);
                    sum += w * (h - l) / 2 * f((l + h) / 2 + (h - l) / 2 * x);
                }
            return sum;
        }
        var expected = Integral(z => Area(z * Math.Tan(a)), 0, 5) - Integral(z => Area(z * Math.Tan(a) - 0.5 / Math.Cos(a)), 0.5, 5);
        Assert.Equal(expected, shelled.Value.Volume, 1e-7 * expected);
    }
}
