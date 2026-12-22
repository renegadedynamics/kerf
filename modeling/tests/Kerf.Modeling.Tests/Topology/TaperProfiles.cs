using System.IO.Compression;
using Kerf.Construction;
using Kerf.Fonts;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// The profiles of Swarf's requests 31 and 32 (Swarf's docs/kerf-requests.md), each made with Kerf.Modeling's own API.
/// </summary>
internal static class TaperProfiles
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    /// <summary>A 20 × 10 rectangle with its top corners cut off at 45°, leaving a 2 mm top and two 1 mm sides (area 119).</summary>
    public static Face ChamferedRectangle() =>
        ShapeFactory.FromWire(ShapeFactory.Polygon([P(-10, 0), P(10, 0), P(10, 1), P(1, 10), P(-1, 10), P(-10, 1)], closed: true).Value).Value;

    /// <summary>A 20 × 20 square with a slot 2 wide and 10 deep in from its side (area 380).</summary>
    public static Face SlottedSquare() =>
        ShapeFactory.FromWire(ShapeFactory.Polygon([P(0, 0), P(20, 0), P(20, 9), P(10, 9), P(10, 11), P(20, 11), P(20, 20), P(0, 20)], closed: true).Value).Value;

    /// <summary>Two discs of radius 3 with centres 5 apart, joined: a peanut.</summary>
    public static Face Peanut()
    {
        var disc = ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 3)).Value]).Value).Value;
        return (disc + disc.Moved(Placement.At(P(5, 0)))).SingleFace();
    }

    /// <summary>The upper half of a disc of radius 10.</summary>
    public static Face HalfDisc() =>
        ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([new ThreePointArc(P(10, 0), P(0, 10), P(-10, 0)).Edge, ShapeFactory.Line(P(-10, 0), P(10, 0)).Value]).Value).Value;

    /// <summary>A D-shaft's section: a disc of radius 2.5 with a flat 2 from its centre.</summary>
    public static Face DShaft() =>
        ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([new ThreePointArc(P(1.5, 2), P(0, -2.5), P(-1.5, 2)).Edge, ShapeFactory.Line(P(-1.5, 2), P(1.5, 2)).Value]).Value).Value;

    /// <summary>An L 10 × 10, its arms 3 wide, its inner corner rounded at 1.</summary>
    public static Face RoundedL()
    {
        var l = ShapeFactory.FromWire(ShapeFactory.Polygon([P(0, 0), P(10, 0), P(10, 3), P(3, 3), P(3, 10), P(0, 10)], closed: true).Value).Value;
        return l.Fillet2DOrThrow(1, [new ShapeList<Vertex>(l.Vertices()).OrderByDistanceTo(new Point3D(3, 3, 0))[0]]);
    }

    /// <summary>A plate 30 × 20 with a D-shaft's section as its hole.</summary>
    public static Face PlateWithDHole() => ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-30 * 0.5, 30 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value.WithHoles([DShaft().OuterWire().Value]).Value;

    /// <summary>A 20 × 10 rectangle whose bottom is two edges on one line, split 2 from a corner.</summary>
    public static Face SplitRectangle() =>
        ShapeFactory.FromWire(ShapeFactory.Polygon([P(-10, 0), P(-8, 0), P(10, 0), P(10, 10), P(-10, 10)], closed: true).Value).Value;

    /// <summary>A cubic Bézier arch, (0, 0), (10, 20), (30, 20), (40, 0), closed by the line back (area 420).</summary>
    public static Face Arch() =>
        ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([new Bezier(P(0, 0), P(10, 20), P(30, 20), P(40, 0)).Edge, ShapeFactory.Line(P(40, 0), P(0, 0)).Value]).Value).Value;

    /// <summary>
    /// A closed cubic B-spline through its control points as Swarf's Spline tool makes one: clamped, uniform, starting and
    /// ending halfway between the last and first of the points, so it closes smoothly.
    /// </summary>
    public static Face ClosedSpline(params (double X, double Y)[] points)
    {
        var (first, last) = (points[0], points[^1]);
        var middle = P((first.X + last.X) / 2, (first.Y + last.Y) / 2);
        var poles = new List<Point3D> { middle };
        poles.AddRange(points.Select(p => P(p.X, p.Y)));
        poles.Add(middle);
        var spans = poles.Count - 3;
        var knots = new List<double> { 0, 0, 0 };
        for (int i = 0; i <= spans; i++)
            knots.Add(i);
        knots.AddRange([spans, spans, spans]);
        return ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([new BSpline(poles, knots, 3).Edge]).Value).Value;
    }

    /// <summary>The smallest of request 31's badly wrong lofts: an eight-point blob.</summary>
    public static Face Blob() => ClosedSpline((13, 1), (5, 7), (-2, 20), (-6, 8), (-8, -2), (-10, -8), (0, -16), (16, -12));

    /// <summary>
    /// <paramref name="face"/>'s outline, one closed B-spline, with its seam moved to <paramref name="fraction"/> of its
    /// parameter: the same curve, cut there and joined end to start (Swarf's blob, drawn as its sketch makes it, has its
    /// seam at (−1.63, 15.84) where Kerf's starts at (14.5, −5.5)).
    /// </summary>
    public static Face WithSeamAt(Face face, double fraction)
    {
        var edge = face.OuterWire().Value.Edges().Single();
        edge.TryGetCurve(out var basis, out var range);
        var spline = (BSplineCurve3D)basis!;
        var cut = range.Minimum + (range.Maximum - range.Minimum) * fraction;
        var joined = BSplineCurve3D.Join([spline.Segmented(cut, range.Maximum), spline.Segmented(range.Minimum, cut)]).Value;
        return ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([Edge.FromCurve(joined).Value]).Value).Value;
    }

    /// <summary>
    /// The blob as Swarf's sketch makes it (a Swarf review), written out from Swarf's face: the same curve as
    /// <see cref="Blob"/> to 1.07e-14, cut at (−1.63, 15.84) and rejoined, with a double knot where Kerf's blob starts and two
    /// short spans by its seam. On 0631170c6 its loft twisted at 10° over 4 (9.87 mm off, 82.7 against 1714 mm³).
    /// </summary>
    public static Face SwarfBlob()
    {
        Point3D[] poles =
        [
            P(-1.628084421157837, 15.83824356396993), P(-3.395650227864583, 15.81268310546875), P(-6.015625, 7.921875), P(-8, -2),
            P(-10, -8.000000000000004), P(-1.255577525037928E-15, -15.999999999999995), P(15.999999999999998, -12), P(13, 1), P(5, 7),
            P(0.27864583333333304, 15.768229166666668), P(-1.585662841796875, 15.838857014973959), P(-1.628084421157837, 15.83824356396993),
        ];
        double[] knots = [2.0234375, 3, 4, 5, 6.000000000000001, 7.000000000000001, 8.000000000000002, 9.000000000000002, 9.023437500000002];
        int[] mults = [4, 1, 1, 1, 1, 2, 1, 1, 4];
        return ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([Edge.FromCurve(new BSplineCurve3D(poles, knots, mults, 3)).Value]).Value).Value;
    }

    /// <summary>The parameter fraction of <paramref name="face"/>'s one outline curve nearest <paramref name="point"/>.</summary>
    public static double FractionAt(Face face, Point3D point)
    {
        var edge = face.OuterWire().Value.Edges().Single();
        edge.TryGetCurve(out var basis, out var range);
        var nearest = basis!.Project(point).OrderBy(p => p.Distance).First();
        return (nearest.Parameter - range.Minimum) / (range.Maximum - range.Minimum);
    }

    /// <summary>A stretched smooth closed spline, control points (±20, ±5).</summary>
    public static Face Stretched() => ClosedSpline((20, 5), (-20, 5), (-20, -5), (20, -5));

    /// <summary>The faces of <paramref name="text"/> at <paramref name="size"/> (10 by default) in Kerf's own Liberation Sans.</summary>
    public static IReadOnlyList<Face> Letters(string text, double size = 10)
    {
        var path = Path.Combine(Path.GetTempPath(), "kerf-taper-liberation-" + Environment.ProcessId + ".ttf");
        lock (Gate)
        {
            if (!File.Exists(path))
            {
                using var compressed = typeof(FontLibrary).Assembly.GetManifestResourceStream("Kerf.Fonts.LiberationSans-Regular.ttf.gz")!;
                using var font = new GZipStream(compressed, CompressionMode.Decompress);
                using var file = File.Create(path);
                font.CopyTo(file);
            }
        }
        return Text.Make(text, size, new ModelTextOptions { Font = "Liberation Sans", FontPath = path }).Value.Faces();
    }

    private static readonly object Gate = new();
}
