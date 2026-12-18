// A face extruded both ways, untapered and cleaned, is one prism over twice the amount (lane PRF, decision 92205), where it
// was two prisms fused and cleaned. The owner's condition: what Swarf names a face or edge by must find the same one. Swarf
// names them by geometric selectors (and, as a warned last resort, by number, which this changes). These pin, for the
// inputs the base build was dumped on: the volume, area, counts, validity and Select.New as the base build gave them; the
// faces and edges as sets, against the two prisms fused and cleaned (the old construction, which Clean = false still
// takes); and that every selector Selector.For finds for a face of the old construction picks the same face of the new
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class SymmetricExtrudeOnePrismTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static Sketch Poly(params double[] xy)
    {
        var points = Enumerable.Range(0, xy.Length / 2).Select(i => P(xy[2 * i], xy[2 * i + 1])).ToList();
        return FillOutline(points.Select((p, i) => (IShape)(Curve)new Line(p, points[(i + 1) % points.Count])).ToList()).Value;
    }

    private static readonly Placement OnXZ = Placement.FromFrame(new Frame3D(new Point3D(0, 0, 0), new Direction3D(new Vector3D(0, 1, 0)), new Direction3D(new Vector3D(1, 0, 0))));

    // The inputs, each with its profile, amount and options (Clean on); and the base build's figures (0.13.0 at 95f84997e):
    // volume, area, faces, edges, vertices, and Select.New's faces and edges (-1: no record, refused)
    private static (IShape Profile, double Amount, ModelExtrudeOptions Options, double Volume, double Area, int F, int E, int V, int NewF, int NewE) Case(string name)
    {
        var both = new ModelExtrudeOptions { BothDirections = true };
        return name switch
        {
            "rect" => (new Rectangle(40, 30), 15, both, 36000, 6600, 6, 12, 8, 6, 12),
            "circle" => (new Circle(8), 15, both, 6031.857894892, 1910.088333383, 3, 3, 2, 3, 3),
            "holed" => (new Rectangle(40, 30).Subtract(new Circle(5)).Value, 7, both, 15700.442571244, 4642.743338823, 7, 15, 10, 7, 15),
            "tapered" => (new Rectangle(40, 30), 5, both with { Taper = Angle.FromDegrees(5) }, 11696.341099741, 3666.829925672, 10, 20, 12, -1, -1),
            "sc4-06" => (OnXZ * Poly(-25, -10, 25, -10, 25, 10, -25, 10), 15, both with { Direction = new Vector3D(0, 1, 0) }, 30000, 6200, 6, 12, 8, 6, 12),
            "negative" => (new Rectangle(40, 30), -6, both, 14400, 4080, 6, 12, 8, 6, 12),
            "skew (old path)" => (new Rectangle(20, 10), 10, both with { Direction = new Vector3D(1, 0, 3) }, 3794.733192202, 1558.94663844, 6, 12, 8, 6, 12),
            "slot" => (new SlotOverall(40, 10), 4, both, 3028.318531243, 1488.407044967, 6, 12, 8, 6, 12),
            "lshape" => (Poly(0, 0, 30, 0, 30, 10, 10, 10, 10, 30, 0, 30), 4, both, 4000, 1960, 8, 18, 12, 8, 18),
            "collinear (old path)" => (Poly(0, 0, 10, 0, 20, 0, 20, 10, 0, 10), 4, both, 1600, 880, 6, 12, 8, 6, 12),
            "moved" => (Placement.Translation(5, 6, 7) * new Rectangle(40, 30), 3, both, 7200, 3240, 6, 12, 8, 6, 12),
            "two faces" => (new Rectangle(10, 10).Add(Placement.Translation(30, 0, 0) * new Rectangle(10, 10)).Value, 3, both, 1200, 880, 12, 24, 16, 12, 24),
            _ => throw new ArgumentException(name),
        };
    }

    public static TheoryData<string> Cases => ["rect", "circle", "holed", "tapered", "sc4-06", "negative", "skew (old path)", "slot", "lshape", "collinear (old path)", "moved", "two faces"];

    [Theory]
    [MemberData(nameof(Cases))]
    public void FiguresAndSelectNewAreTheBaseBuilds(string name)
    {
        var c = Case(name);
        var made = Extrude(c.Profile, c.Amount, c.Options);
        Assert.True(made.IsSuccess);
        Assert.Empty(made.Diagnostics);
        var part = made.Value;
        Assert.Equal(c.Volume, part.Volume, 1e-9 * Math.Max(1, c.Volume));
        Assert.Equal(c.Area, part.Area, 1e-9 * Math.Max(1, c.Area));
        Assert.Equal((c.F, c.E, c.V), (part.Faces().Count, part.Edges().Count, part.Vertices().Count));
        Assert.True(part.IsValid);
        var newFaces = part.Faces(Select.New);
        var newEdges = part.Edges(Select.New);
        if (c.NewF < 0)
        {
            Assert.Equal(ModelingDiagnostics.NoHistory, newFaces.Error!.Code);
            return;
        }
        Assert.Equal(c.NewF, newFaces.Value.Count);
        Assert.Equal(c.NewE, newEdges.Value.Count);
        Assert.Equal(c.NewF, part.Faces(Select.Last).Value.Count);
    }

    [Fact]
    public void UncleanAProfileWithCollinearEdgesIsBuiltAsBefore()
    {
        // Clean off takes the old construction: the base build's 6 faces and 12 edges
        var part = Extrude(Poly(0, 0, 10, 0, 20, 0, 20, 10, 0, 10), 4, new ModelExtrudeOptions { BothDirections = true, Clean = false }).Value;
        Assert.Equal((6, 12, 8), (part.Faces().Count, part.Edges().Count, part.Vertices().Count));
        Assert.Equal(1600, part.Volume, 1e-9);
        Assert.Equal(6, part.Faces(Select.New).Value.Count);
        Assert.Equal(12, part.Edges(Select.New).Value.Count);
    }

    // To a millionth, -0 read as 0
    private static string Key(double x)
    {
        double r = Math.Round(x, 6);
        return (r == 0 ? 0.0 : r).ToString("R", System.Globalization.CultureInfo.InvariantCulture);
    }

    private static string Key(Point3D p) => $"({Key(p.X)},{Key(p.Y)},{Key(p.Z)})";

    private static string FaceKey(Face f) => $"{f.GeometryKind} {Key(f.Center())} {Key(f.Area)}";

    private static string EdgeKey(Edge e) => $"{e.GeometryKind} {Key(e.Center())} {Key(e.Length)}";

    // The old construction, which Clean = false still takes, cleaned as the operation cleaned it
    private static Part Old((IShape Profile, double Amount, ModelExtrudeOptions Options, double, double, int, int, int, int, int) c) =>
        new(Extrude(c.Profile, c.Amount, c.Options with { Clean = false }).Value.Solids().Select(s => (Shape)s.Clean()).ToList());

    public static TheoryData<string> OnePrismCases => ["rect", "circle", "holed", "sc4-06", "negative", "skew (old path)", "slot", "lshape", "collinear (old path)", "moved"];

    [Theory]
    [MemberData(nameof(OnePrismCases))]
    public void TheFacesAndEdgesAreTheOldConstructions(string name)
    {
        var c = Case(name);
        var part = Extrude(c.Profile, c.Amount, c.Options).Value;
        var old = Old(c);
        Assert.Equal(old.Faces().Select(FaceKey).Order(), part.Faces().Select(FaceKey).Order());
        Assert.Equal(old.Edges().Select(EdgeKey).Order(), part.Edges().Select(EdgeKey).Order());
        Assert.Equal(old.Vertices().Select(v => Key(v.Point)).Order(), part.Vertices().Select(v => Key(v.Point)).Order());
    }

    [Theory]
    [MemberData(nameof(OnePrismCases))]
    public void EverySelectorOfAnOldFacePicksTheSameFace(string name)
    {
        var c = Case(name);
        var part = Extrude(c.Profile, c.Amount, c.Options).Value;
        var old = Old(c);
        int tried = 0;
        foreach (var face in old.Faces())
        {
            foreach (var selector in Selector.For(old, [(Shape)face], 3, 3))
            {
                var picked = selector.Apply(part);
                Assert.True(picked.IsSuccess, $"{name}: {selector}");
                Assert.Equal(FaceKey(face), FaceKey((Face)Assert.Single(picked.Value)));
                tried++;
            }
        }
        Assert.True(tried >= old.Faces().Count, $"{name}: {tried} selectors");
    }

    [Theory]
    [MemberData(nameof(OnePrismCases))]
    public void EverySelectorOfAnOldEdgePicksTheSameEdge(string name)
    {
        var c = Case(name);
        var part = Extrude(c.Profile, c.Amount, c.Options).Value;
        var old = Old(c);
        foreach (var edge in old.Edges())
        {
            foreach (var selector in Selector.For(old, [(Shape)edge], 3, 3))
            {
                var picked = selector.Apply(part);
                Assert.True(picked.IsSuccess, $"{name}: {selector}");
                Assert.Equal(EdgeKey(edge), EdgeKey((Edge)Assert.Single(picked.Value)));
            }
        }
    }

    [Fact]
    public void ARectanglesTopAndBottomAreGroupedAsBefore()
    {
        var part = Extrude(new Rectangle(40, 30), 15, new ModelExtrudeOptions { BothDirections = true }).Value;
        Assert.Equal(15, part.Faces().GroupBy(Axis3D.ZAxis).Last().Single().Center().Z, 1e-12);
        Assert.Equal(-15, part.Faces().GroupBy(Axis3D.ZAxis).First().Single().Center().Z, 1e-12);
        Assert.Equal(2, part.Faces().Where(GeometryKind.Plane).ParallelTo(Axis3D.ZAxis).Count);   // by their normals
        Assert.Equal(4, part.Edges().ParallelTo(Axis3D.ZAxis).Count);
    }
}
