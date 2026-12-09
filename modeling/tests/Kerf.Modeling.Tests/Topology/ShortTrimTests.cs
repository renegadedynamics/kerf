using Kerf.Construction;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// <c>Edge.Trim</c> to a piece too short for the kernel to resolve (decision 2859): a piece of a periodic curve spanning
/// less than <see cref="Tolerances.Parametric"/> of its parameter came back as the whole curve (span 6.28 for 5e-10 of a
/// circle). It is refused with <c>construction.piece-too-short</c>; a piece just longer, or just short of the whole turn,
/// is the piece asked for.
/// </summary>
public class ShortTrimTests
{
    private static readonly double[] Radii = [1, 1e3, 1e5];
    private static readonly double[] TooShort = [1e-12, 1e-11, 3e-11, 1e-10, 5e-10, 9e-10];
    private static readonly double[] Resolved = [1.5e-9, 2e-9, 5e-9, 1e-8];

    private static double SpanOf(Edge edge)
    {
        Assert.True(edge.TryGetCurve(out _, out var range));
        return range.Maximum - range.Minimum;
    }

    // The pieces spanning a given angle of a circle of radius r: at the seam (from position 0, and ending at 1), away from
    // it, and on an arc from −60 to 60 degrees whose middle is the circle's seam
    private static IEnumerable<(string Where, Func<Edge> Trim)> Pieces(double r, double span)
    {
        var circle = ShapeFactory.Circle(new Circle3D(Frame3D.XY, r)).Value;
        var across = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, r), Angle.FromDegrees(-60), Angle.FromDegrees(60)).Value).Value;
        double u = span / (2 * Math.PI), ua = span / (2 * Math.PI / 3);
        yield return ("at the seam", () => circle.Trim(0, u));
        yield return ("ending at the seam", () => circle.Trim(1 - u, 1));
        yield return ("away from the seam", () => circle.Trim(0.3, 0.3 + u));
        yield return ("on an arc, at the seam", () => across.Trim(0.5, 0.5 + ua));
        yield return ("on an arc, ending at the seam", () => across.Trim(0.5 - ua, 0.5));
    }

    private static void AssertTooShort(Func<Edge> trim, string what)
    {
        Edge? made = null;
        var e = Assert.Throws<ModelingException>(() => made = trim());
        Assert.True(e.Diagnostics.Any(d => d.Code == ConstructionDiagnostics.PieceTooShort), $"{what}: {e.Message}");
    }

    [Fact]
    public void A_piece_of_a_circle_too_short_to_resolve_is_refused_not_the_whole_circle()
    {
        foreach (double r in Radii)
            foreach (double span in TooShort)
                foreach (var (where, trim) in Pieces(r, span))
                    AssertTooShort(trim, $"R {r}, span {span}, {where}");
    }

    [Fact]
    public void A_piece_of_a_circle_just_long_enough_is_the_piece()
    {
        foreach (double r in Radii)
            foreach (double span in Resolved)
                foreach (var (where, trim) in Pieces(r, span))
                {
                    var piece = trim();
                    string what = $"R {r}, span {span}, {where}";
                    Assert.True(Math.Abs(SpanOf(piece) - span) <= 1e-6 * span, $"{what}: spans {SpanOf(piece)}");
                    Assert.True(Math.Abs(piece.Length - r * span) <= 1e-6 * r * span, $"{what}: {piece.Length} long");
                }
    }

    // The other way: within 1e-9 of the whole turn, the piece asked for, neither the whole circle nor nothing
    [Fact]
    public void A_piece_just_short_of_the_whole_circle_is_that_piece()
    {
        foreach (double r in Radii)
        {
            var circle = ShapeFactory.Circle(new Circle3D(Frame3D.XY, r)).Value;
            foreach (double gap in TooShort.Concat(Resolved))
            {
                double u = gap / (2 * Math.PI);
                foreach (var (where, trim) in new (string, Func<Edge>)[] { ("from the seam", () => circle.Trim(0, 1 - u)), ("to the seam", () => circle.Trim(u, 1)) })
                {
                    double span = SpanOf(trim());
                    Assert.True(Math.Abs(span - (2 * Math.PI - gap)) <= 1e-14, $"R {r}, gap {gap}, {where}: spans {span}");
                }
            }
        }
    }

    [Fact]
    public void The_same_position_twice_is_refused_not_the_whole_circle()
    {
        var circle = ShapeFactory.Circle(new Circle3D(Frame3D.XY, 5)).Value;
        AssertTooShort(() => circle.Trim(0.3, 0.3), "the same position");
        AssertTooShort(() => circle.Trim(0, 0), "the seam twice");
        Assert.Equal(2 * Math.PI, SpanOf(circle.Trim(0, 1)), 1e-14);
    }

    [Fact]
    public void Other_periodic_curves_refuse_a_piece_too_short()
    {
        var ellipse = ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 3, 1))).Value;
        var spline = new Spline([new(2, 0, 0), new(0, 2, 0), new(-2, 0, 0), new(0, -2, 0)], periodic: true).Edge;
        foreach (var (name, edge) in new[] { ("ellipse", ellipse), ("periodic spline", spline) })
        {
            Assert.True(edge.TryGetCurve(out var curve, out _) && curve!.IsPeriodic, name);
            double period = SpanOf(edge);
            // Positions go by length, not parameter, so spans well below the limit: the parameter runs up to a few times
            // faster than the length here
            foreach (double span in new[] { 1e-12, 1e-11, 1e-10, 2e-10 })
            {
                AssertTooShort(() => edge.Trim(0, span / period), $"{name}, span {span}");
                AssertTooShort(() => edge.Trim(1 - span / period, 1), $"{name}, span {span}, ending at the seam");
            }
            Assert.True(SpanOf(edge.Trim(0, 1e-8 / period)) > 1e-9, name);
            // Just short of the whole curve: a position goes by length, which the kernel finds along a spline to about
            // 1e-9 of it, so a gap well above that
            double gap = period - SpanOf(edge.Trim(0, 1 - 1e-8 / period));
            Assert.True(gap > 1e-9 && gap < 1e-7, $"{name}: {gap}");
        }
    }

    // An arc made from angles 5e-10 radians apart came back as the whole circle too, through the kernel's edge builder
    [Fact]
    public void An_arc_too_short_to_resolve_is_refused()
    {
        foreach (double r in Radii)
        {
            double degrees = 5e-10 * 180 / Math.PI;
            var e = Assert.Throws<ModelingException>(() => ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, r), Angle.FromDegrees(10), Angle.FromDegrees(10 + degrees)).Value).Value);
            Assert.Contains(e.Diagnostics, d => d.Code == ConstructionDiagnostics.PieceTooShort);
            Assert.Throws<ModelingException>(() => ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, r), Angle.FromDegrees(-degrees / 2), Angle.FromDegrees(degrees / 2)).Value).Value);
            Assert.Equal(2e-9 * r, ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, r), Angle.FromDegrees(10), Angle.FromDegrees(10 + 2e-9 * 180 / Math.PI)).Value).Value.Length, 1e-6 * 2e-9 * r);
        }
    }
    // Wire.Trim left out a piece of an edge shorter than the tolerance by position along it, not by length, so on a wire
    // of two lines 1e5 long a trim ending 1e-3 into the second one ended at the first's end, 1e-3 short
    [Fact]
    public void A_wire_trimmed_just_into_a_long_edge_keeps_the_piece()
    {
        var wire = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1e5, 0, 0)).Value, ShapeFactory.Line(new Point3D(1e5, 0, 0), new Point3D(1e5, 1e5, 0)).Value]).Value;
        var trimmed = wire.Trim(0, 0.5 + 1e-3 / 2e5);
        Assert.Equal(2, trimmed.Edges().Count);
        Assert.Equal(1e5 + 1e-3, trimmed.Length, 1e-6);
        // Within the tolerance of the end, the piece is left out and the wire ends within it of where it was asked to
        Assert.Single(wire.Trim(0, 0.5 + 5e-7 / 2e5).Edges());
        // A piece of an arc too short for the kernel fails loudly here too
        var arcs = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(new Point3D(-1, 0, 0), new Point3D(0, 0, 0)).Value, ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.At(new Point3D(1e5, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 1e5), Angle.FromDegrees(180), Angle.FromDegrees(270)).Value).Value]).Value;
        double arcLength = Math.PI / 2 * 1e5, total = 1 + arcLength;
        var e = Assert.Throws<ModelingException>(() => arcs.Trim(0, (1 + 5e-10 * 1e5) / total));
        Assert.Contains(e.Diagnostics, d => d.Code == ConstructionDiagnostics.PieceTooShort);
    }
    // Round 2: a whole circle from large angles, a turn apart by rounding, is the whole circle; it threw
    [Fact]
    public void A_whole_circle_from_large_angles_is_the_whole_circle()
    {
        var circle = ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 2), Angle.FromDegrees(3600033.3), Angle.FromDegrees(3600393.3)).Value).Value;
        Assert.Equal(4 * Math.PI, circle.Length, 1e-6);
    }
}
