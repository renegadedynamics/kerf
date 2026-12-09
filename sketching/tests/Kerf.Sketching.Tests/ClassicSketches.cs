using Kerf.Modeling;

namespace Kerf.Sketching.Tests;

/// <summary>
/// The classic sketches of Swarf's requirements, each drawn roughly, written fresh for these tests: a rectangle, a slot,
/// an L bracket, a hexagon and a rounded rectangle, each fully constrained. Each is given as a list of steps (adding an
/// entity, or a constraint) so the determinism tests can add them in other orders.
/// </summary>
internal static class ClassicSketches
{
    public static ConstrainedSketch Build(IEnumerable<Func<ConstrainedSketch, ConstrainedSketch>> steps, Frame3D? plane = null)
    {
        var sketch = new ConstrainedSketch(plane ?? Frame3D.XY);
        foreach (var step in steps)
            sketch = step(sketch);
        return sketch;
    }

    /// <summary>Swarf's 40 × 20 rectangle: entities, then constraints.</summary>
    public static (Func<ConstrainedSketch, ConstrainedSketch>[] Entities, Func<ConstrainedSketch, ConstrainedSketch>[] Constraints) Rectangle() =>
    (
        [
            s => s.Line("bottom", new(0, 0), new(38, 1)),
            s => s.Line("right", new(38, 1), new(39, 19)),
            s => s.Line("top", new(39, 19), new(1, 21)),
            s => s.Line("left", new(1, 21), new(0, 0)),
        ],
        [
            s => s.Coincident("c1", "bottom.end", "right.start"),
            s => s.Coincident("c2", "right.end", "top.start"),
            s => s.Coincident("c3", "top.end", "left.start"),
            s => s.Coincident("c4", "left.end", "bottom.start"),
            s => s.Horizontal("h1", "bottom"),
            s => s.Horizontal("h2", "top"),
            s => s.Vertical("v1", "left"),
            s => s.Vertical("v2", "right"),
            s => s.Length("width", "bottom", 40),
            s => s.Length("height", "left", 20),
            s => s.Fix("origin", "bottom.start"),
        ]
    );

    public static ConstrainedSketch RectangleSketch(Frame3D? plane = null)
    {
        var (entities, constraints) = Rectangle();
        return Build([.. entities, .. constraints], plane);
    }

    /// <summary>
    /// A slot: centres 40 apart on a horizontal line, radius 5, the left centre at the origin; two lines and two arcs,
    /// joined and tangent at their ends (or, with <paramref name="curves"/>, tangent as curves: unit 17E).
    /// </summary>
    public static (Func<ConstrainedSketch, ConstrainedSketch>[] Entities, Func<ConstrainedSketch, ConstrainedSketch>[] Constraints) Slot(bool curves = false) =>
    (
        [
            s => s.Line("bottom", new(0.5, -4.6), new(39, -5.4)),
            s => s.Arc("right", new(41, 0.3), new(39.2, -5.1), new(40.6, 5.2)),
            s => s.Line("top", new(40.3, 4.8), new(-0.4, 5.3)),
            s => s.Arc("left", new(0.2, -0.1), new(-0.3, 5.1), new(0.4, -4.8)),
        ],
        [
            s => s.Coincident("j1", "bottom.end", "right.start"),
            s => s.Coincident("j2", "right.end", "top.start"),
            s => s.Coincident("j3", "top.end", "left.start"),
            s => s.Coincident("j4", "left.end", "bottom.start"),
            s => curves ? s.Tangent("t1", "bottom", "right") : s.Tangent("t1", "bottom.end", "right.start"),
            s => curves ? s.Tangent("t2", "right", "top") : s.Tangent("t2", "right.end", "top.start"),
            s => curves ? s.Tangent("t3", "top", "left") : s.Tangent("t3", "top.end", "left.start"),
            s => curves ? s.Tangent("t4", "left", "bottom") : s.Tangent("t4", "left.end", "bottom.start"),
            s => s.Radius("radius", "right", 5),
            s => s.Equal("same", "left", "right"),
            s => s.Distance("centres", "left.center", "right.center", 40),
            s => s.Horizontal("level", "left.center", "right.center"),
            s => s.Fix("anchor", "left.center", new(0, 0)),
        ]
    );

    public static ConstrainedSketch SlotSketch(bool curves = false)
    {
        var (entities, constraints) = Slot(curves);
        return Build([.. entities, .. constraints]);
    }

    /// <summary>An L bracket: 50 wide, 40 high, its legs 10 thick, the outer corner at the origin.</summary>
    public static ConstrainedSketch LBracket() => new ConstrainedSketch()
        .Line("l1", new(0.4, -0.3), new(49, 0.6)).Line("l2", new(49.5, 0.2), new(50.8, 9.1))
        .Line("l3", new(51, 10.3), new(9.4, 10.6)).Line("l4", new(10.2, 9.8), new(9.7, 41))
        .Line("l5", new(10.3, 40.4), new(-0.6, 39.5)).Line("l6", new(0.3, 40.2), new(-0.2, 0.5))
        .Coincident("k1", "l1.end", "l2.start").Coincident("k2", "l2.end", "l3.start").Coincident("k3", "l3.end", "l4.start")
        .Coincident("k4", "l4.end", "l5.start").Coincident("k5", "l5.end", "l6.start").Coincident("k6", "l6.end", "l1.start")
        .Horizontal("h1", "l1").Vertical("v2", "l2").Horizontal("h3", "l3").Vertical("v4", "l4").Horizontal("h5", "l5").Vertical("v6", "l6")
        .Length("base", "l1", 50).Length("foot", "l2", 10).Length("tall", "l6", 40).Length("head", "l5", 10)
        .Fix("corner", "l1.start", new(0, 0));

    /// <summary>
    /// A hexagon from one radius and equal sides: six lines joined in a loop, every corner on a circle of radius 10
    /// about the origin, the sides equal, the bottom side horizontal.
    /// </summary>
    public static ConstrainedSketch Hexagon()
    {
        // Drawn roughly: the corners of a regular hexagon, nudged
        double[] nudge = [0.4, -0.3, 0.2, 0.5, -0.4, 0.3, -0.2, 0.1, 0.3, -0.5, 0.2, -0.1];
        var corners = new Point2D[6];
        for (int i = 0; i < 6; i++)
        {
            double a = (i * 60 - 120) * Math.PI / 180;
            corners[i] = new(10 * Math.Cos(a) + nudge[2 * i], 10 * Math.Sin(a) + nudge[2 * i + 1]);
        }

        var sketch = new ConstrainedSketch().Circle("rim", new(0.3, -0.2), 9.5);
        for (int i = 0; i < 6; i++)
            sketch = sketch.Line($"s{i}", corners[i], corners[(i + 1) % 6]);
        for (int i = 0; i < 6; i++)
        {
            sketch = sketch.Coincident($"join{i}", $"s{i}.end", $"s{(i + 1) % 6}.start").On($"on{i}", $"s{i}.start", "rim");
            if (i > 0)
                sketch = sketch.Equal($"eq{i}", "s0", $"s{i}");
        }

        return sketch.Horizontal("flat", "s0").Fix("hub", "rim.center", new(0, 0)).Radius("size", "rim", 10);
    }

    /// <summary>
    /// A rounded rectangle, 60 × 40 with fillets of radius 5, its lower left fillet's centre at (5, 5); tangent at the
    /// joints' ends (or, with <paramref name="curves"/>, tangent as curves: unit 17E).
    /// </summary>
    public static ConstrainedSketch RoundedRectangle(bool curves = false) => Tangents(new ConstrainedSketch()
        .Line("bottom", new(5.3, 0.2), new(54.6, -0.3)).Arc("br", new(55.2, 4.7), new(55.1, 0.1), new(60.3, 5.4))
        .Line("right", new(59.8, 5.2), new(60.4, 34.6)).Arc("tr", new(54.6, 35.3), new(60.2, 35.1), new(55.4, 40.3))
        .Line("top", new(54.7, 39.8), new(4.6, 40.2)).Arc("tl", new(5.3, 34.8), new(4.8, 40.1), new(-0.3, 35.2))
        .Line("left", new(0.2, 34.7), new(-0.4, 5.3)).Arc("bl", new(4.8, 5.2), new(0.3, 4.9), new(5.2, -0.2))
        .Coincident("j1", "bottom.end", "br.start").Coincident("j2", "br.end", "right.start")
        .Coincident("j3", "right.end", "tr.start").Coincident("j4", "tr.end", "top.start")
        .Coincident("j5", "top.end", "tl.start").Coincident("j6", "tl.end", "left.start")
        .Coincident("j7", "left.end", "bl.start").Coincident("j8", "bl.end", "bottom.start"), curves)
        .Horizontal("hb", "bottom").Vertical("vr", "right").Horizontal("ht", "top").Vertical("vl", "left")
        .Radius("fillet", "bl", 5).Equal("e1", "bl", "br").Equal("e2", "bl", "tr").Equal("e3", "bl", "tl")
        .HorizontalDistance("width", "left.end", "right.start", 60).VerticalDistance("height", "bottom.start", "top.start", 40)
        .Fix("anchor", "bl.center", new(5, 5));

    // The rounded rectangle's eight tangencies, at the joints' ends or as curves
    private static ConstrainedSketch Tangents(ConstrainedSketch s, bool curves)
    {
        (string Id, string A, string B)[] joints =
        [
            ("t1", "bottom.end", "br.start"), ("t2", "br.end", "right.start"), ("t3", "right.end", "tr.start"), ("t4", "tr.end", "top.start"),
            ("t5", "top.end", "tl.start"), ("t6", "tl.end", "left.start"), ("t7", "left.end", "bl.start"), ("t8", "bl.end", "bottom.start"),
        ];
        foreach (var (id, a, b) in joints)
            s = curves ? s.Tangent(id, a[..a.IndexOf('.')], b[..b.IndexOf('.')]) : s.Tangent(id, a, b);
        return s;
    }
}
