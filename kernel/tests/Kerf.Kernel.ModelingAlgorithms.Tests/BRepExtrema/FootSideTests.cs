// Kerf: tests of which side of a face's boundary a distance's foot lies (decisions 3472, 3473, 3474 and 3475).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The distances here are checked against the surface's own formula and a plain search along the boundary's curves, neither of
/// which uses the kernel's extrema or its classifier.
/// </summary>
public class FootSideTests
{
    // OCCT's CHE900 part at the scale, its third face: part of a cylinder with a straight base edge and an edge cut aslant
    private static Face SlantedFace(double scale)
    {
        (Solid part, _) = OffsetPlacementTests.Placed(scale, 0);
        return (Face)BRepOffset_MakeOffsetTests.SubShapes(part, ShapeKind.Face)[2];
    }

    // The least of f over [a, b]: 4000 samples, and each of the best three refined between its neighbours
    private static double Least(Func<double, double> f, double a, double b)
    {
        const int N = 4000;
        double At(int i) => a + (b - a) * i / N;
        double best = double.PositiveInfinity;
        foreach (int i in Enumerable.Range(0, N + 1).OrderBy(i => f(At(i))).Take(3))
        {
            double lo = At(Math.Max(0, i - 1)), hi = At(Math.Min(N, i + 1));
            for (int k = 0; k < 100; k++)
            {
                double p = lo + (hi - lo) / 3, q = hi - (hi - lo) / 3;
                if (f(p) < f(q)) { hi = q; } else { lo = p; }
            }

            best = Math.Min(best, Math.Min(f(At(i)), f((lo + hi) / 2)));
        }

        return best;
    }

    private static double ToEdges(Face face, Point3D p) => BRepOffset_MakeOffsetTests.SubShapes(face, ShapeKind.Edge).Min(e =>
    {
        var c = Tool.Curve((Edge)e, out double a, out double b)!;
        return Least(t => c.Evaluate(t).DistanceTo(p), a, b);
    });

    private static Surface OnKind(string kind, double size)
    {
        var axes = new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        return kind switch
        {
            "plane" => new PlaneSurface(axes),
            "cylinder" => new CylindricalSurface(axes, 0.3 * size),
            "cone" => new ConicalSurface(axes, Angle.FromRadians(0.3), 0.3 * size),
            "sphere" => new SphericalSurface(axes, 0.3 * size),
            _ => new ToroidalSurface(axes, 0.3 * size, 0.1 * size),
        };
    }

    // The parameters' size on each kind: lengths are up to size, angles up to 1
    private static (double U, double V) Region(string kind, double size) =>
        (kind == "plane" ? size : 1, kind is "sphere" or "torus" ? 1 : size);

    // A face whose boundary is the polygon in the parameters; the side `parted` starts `gap` up from its corner, within the
    // vertex's tolerance, as a file's pcurves may
    private static Face Polygon(Surface surface, (double U, double V)[] corners, double tolerance, int parted = -1, double gap = 0, double vertexTolerance = 1e-7)
    {
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, surface, tolerance);
        Wire wire = new();
        builder.MakeWire(ref wire);
        Vertex[] vertices = [.. corners.Select(c =>
        {
            Vertex v = new();
            builder.MakeVertex(ref v, surface.Evaluate(c.U, c.V), vertexTolerance);
            return v;
        })];
        for (int i = 0; i < corners.Length; i++)
        {
            int j = (i + 1) % corners.Length;
            var from = new Point2D(corners[i].U, corners[i].V + (i == parted ? gap : 0));
            var along = new Vector2D(from, new Point2D(corners[j].U, corners[j].V));
            Edge edge = new();
            builder.MakeEdge(ref edge);
            builder.UpdateEdge(edge, new LineCurve2D(from, new Direction2D(along)), face, vertexTolerance);
            builder.Range(edge, 0, along.Magnitude);
            builder.Add(edge, vertices[i].Oriented(Orientation.Forward));
            builder.Add(edge, vertices[j].Oriented(Orientation.Reversed));
            Kerf.Engine.Construction.Library.BrepLibrary.BuildCurve3d(edge);
            builder.Add(wire, edge);
        }

        wire.Closed(true);
        builder.Add(face, wire);
        return face;
    }

    private static Containment Side(Face face, double u, double v)
    {
        FaceClassifier classifier = FootSide.Classifier();
        classifier.Perform(face, new Point2D(u, v), FootSide.Tolerance(face));
        return classifier.State();
    }

    // The finding: at 1e5 times the size 1.643 was read where 5 is right, 1.4e-6 of the size stated and no warning
    [Theory]
    [InlineData(1)]
    [InlineData(100)]
    [InlineData(1e3)]
    [InlineData(1e5)]
    public void AHollowsVertexIsAsFarAtAnySize(double scale)
    {
        Face face = SlantedFace(scale);
        foreach (double z in new[] { 1.1920928955078125e-07, 0, -1.1920928955078125e-07 })
        {
            var p = new Point3D(180.19070107107405 * scale, -80.44210603122235 * scale, z);
            double truth = ToEdges(face, p);
            Assert.Equal(5, truth / scale, 1e-6);
            DistanceResult d = face.Distance(Vertex.VertexAt(p)).Value;
            Assert.InRange(Math.Abs(d.Value - truth), 0, d.Uncertainty + 1e-9 * scale);
        }
    }

    // Points off the base edge's line past its end are outside, and points over the base edge as far inside are inside: ×100 is
    // where OCCT's rays began to miss the slanted edge's end
    [Theory]
    [InlineData(1)]
    [InlineData(30)]
    [InlineData(100)]
    [InlineData(1e3)]
    [InlineData(1e5)]
    public void PastTheEndOfAnEdgeIsOutside(double scale)
    {
        Face face = SlantedFace(scale);
        var random = new Random(3);
        int inside = 0;
        for (int i = 0; i < 2000; i++)
        {
            double u = 0.14369001 + Math.Pow(10, -4 + 4.3 * random.NextDouble()), off = Math.Pow(10, -16 + 12 * random.NextDouble());
            if (0.14369001 + off * 0.23 <= u)
            {
                Assert.NotEqual(Containment.In, Side(face, u, -off * scale));
            }
        }

        Edge baseEdge = (Edge)BRepOffset_MakeOffsetTests.SubShapes(face, ShapeKind.Edge).First(e =>
            Tool.CurveOnSurface((Edge)e, face, out double a, out double b) is { } c && Math.Abs(c.Evaluate(a).Y) < 1e-6 * scale && Math.Abs(c.Evaluate(b).Y) < 1e-6 * scale);
        var line = Tool.CurveOnSurface(baseEdge, face, out double first, out double last)!;
        double middle = line.Evaluate((first + last) / 2).X;
        double up = Side(face, middle, 1e-3 * scale) == Containment.In ? 1 : -1;
        foreach (double off in new[] { 1e-6, 1e-5, 1e-4, 1e-3 })
        {
            inside += Side(face, middle, up * off * scale) == Containment.In ? 1 : 0;
            Assert.Equal(Containment.Out, Side(face, middle, -up * off * scale));
        }

        Assert.Equal(4, inside);
    }

    // Two pcurves that end apart within their vertex's tolerance: the points level with the gap, in the notch, are outside the
    // face, and 0.1 off the surface there the nearest of the face is its boundary
    [Theory]
    [InlineData("plane")]
    [InlineData("cylinder")]
    [InlineData("cone")]
    [InlineData("sphere")]
    [InlineData("torus")]
    public void AGapAtACornerLetsNoPointIn(string kind)
    {
        (double su, double sv) = Region(kind, 100);
        Surface surface = OnKind(kind, 100);
        (double U, double V)[] notched = [.. new[] { (0.0, 0.0), (0.4, 0.0), (0.4, 0.6), (0.8, 0.6), (0.8, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0) }
            .Select(t => (t.Item1 * su, t.Item2 * sv))];
        var random = new Random(1);
        foreach (double gap in new[] { 0, 1e-7, 2e-5, 1e-3, 1e-2 })
        {
            Face face = Polygon(surface, notched, 1e-7, parted: 1, gap: gap / 100 * sv, vertexTolerance: Math.Max(1e-7, 1.1 * gap));
            for (int i = 0; i < 40; i++)
            {
                double u = su * (0.4 + 0.4 * (0.01 + 0.98 * random.NextDouble())), v = Math.Max(gap, 1e-9) / 100 * sv * random.NextDouble();
                Assert.NotEqual(Containment.In, Side(face, u, v));
                if (i % 10 == 0)
                {
                    Vector3D normal = surface.Derivative(u, v, 1, 0).Cross(surface.Derivative(u, v, 0, 1));
                    Point3D p = surface.Evaluate(u, v).Translated(normal.Multiplied(0.1 / normal.Magnitude));
                    DistanceResult d = face.Distance(Vertex.VertexAt(p)).Value;
                    // an edge that ends short of its vertex is measured to the vertex, longer by up to the gap
                    Assert.InRange(ToEdges(face, p) - d.Value, -d.Uncertainty - 1e-9 - gap, d.Uncertainty + 1e-9);
                }
            }

            // and as near the corner on the face's side, inside
            Assert.Equal(Containment.In, Side(face, 0.39 * su, Math.Max(2 * gap, 1e-3) / 100 * sv));
        }
    }

    // A point of the surface by the face's boundary: on the face its distance is 0, off it the boundary's, whatever tolerance
    // the face carries. OCCT's reading was 0.27 at size 100 on the sphere with the tolerance 0.01
    [Theory]
    [InlineData("plane")]
    [InlineData("cylinder")]
    [InlineData("cone")]
    [InlineData("sphere")]
    [InlineData("torus")]
    public void EitherSideOfTheBoundaryIsWithinWhatIsStated(string kind)
    {
        foreach (double size in new[] { 100.0, 1e4, 1e6 })
        {
            foreach (double tolerance in new[] { 1e-7, 1e-4, 1e-2 })
            {
                (double su, double sv) = Region(kind, size);
                Surface surface = OnKind(kind, size);
                Face face = Polygon(surface, [(0, 0), (su, 0), (su, sv), (0, sv)], tolerance);
                foreach (double off in new[] { 1e-12, 1e-10, 9e-10, 1.1e-9, 1e-8, 1e-6, 1e-4, 1e-3, 5e-3 })
                {
                    foreach (double at in new[] { off, -off })
                    {
                        Point3D p = surface.Evaluate(at * su, 0.437 * sv);
                        double truth = at > 0 ? 0 : ToEdges(face, p);
                        DistanceResult d = face.Distance(Vertex.VertexAt(p)).Value;
                        Assert.InRange(Math.Abs(d.Value - truth), 0, d.Uncertainty + 1e-14 * size);
                    }
                }
            }
        }
    }

    // A face so small for its place that every ray passes a corner within its rounding: the side isn't told, which is ON, never a
    // side nothing showed; the distance is then the boundary's, a warning's `lower` the foot's
    [Fact]
    public void WhereEveryRayPassesACornerTheSideIsNotTold()
    {
        const double At = 1e12;
        Face face = Polygon(new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0))),
            [(At, At), (At + 0.015625, At), (At + 0.015625, At + 0.015625), (At, At + 0.015625)], 1e-7);
        FaceClassifier classifier = FootSide.Classifier();
        classifier.Perform(face, new Point2D(At + 0.0078125, At + 0.0078125), FootSide.Tolerance(face));
        Assert.Equal(Containment.On, classifier.State());
        Assert.True(classifier.IsUndecided);

        Result<DistanceResult> d = face.Distance(Vertex.VertexAt(new Point3D(At + 0.0078125, At + 0.0078125, 1e-3)));
        Diagnostic warning = Assert.Single(d.Diagnostics);
        Assert.Equal(MeasurementDiagnostics.DistanceUnproven, warning.Code);
        Assert.True(warning.TryGetValue("lower", out double lower));
        Assert.InRange(lower, 0, 1.001e-3);
        Assert.InRange(d.Value.Value, 1e-3, 0.03);
    }

    // The same square at the origin is told, and so is a foot truly on the boundary: neither is undecided
    [Fact]
    public void AFaceItsRaysFitInIsTold()
    {
        Face face = Polygon(OnKind("plane", 1), [(0, 0), (0.015625, 0), (0.015625, 0.015625), (0, 0.015625)], 1e-7);
        FaceClassifier classifier = FootSide.Classifier();
        foreach (var (u, side) in new[] { (0.0078125, Containment.In), (0.0625, Containment.Out), (0.015625, Containment.On) })
        {
            classifier.Perform(face, new Point2D(u, 0.0078125), FootSide.Tolerance(face));
            Assert.Equal(side, classifier.State());
            Assert.False(classifier.IsUndecided);
        }
    }

    private static readonly (double, double)[] s_l = [(100, 0), (100, 40), (40, 40), (40, 100), (0, 100), (0, 0)];

    // The review's finding 1: an ordinary L plate, its corners exact. A ray 1e-10 to 2e-5 from a corner was read as crossing the
    // edge past its end, and 1 mm over the plate read 18.028, 12.042, 10.05 and, the outline started elsewhere, 14.345
    [Theory]
    [InlineData(0, 22, 41.475999)]
    [InlineData(0, 28, 40.983999)]
    [InlineData(0, 10, 42.459999)]
    [InlineData(5, 25.689999, 51.999999)]
    public void OverAPlateIsItsHeight(int start, double x, double y)
    {
        Face face = Polygon(OnKind("plane", 100), [.. s_l.Skip(start).Concat(s_l.Take(start))], 1e-7);
        Assert.Equal(1, face.Distance(Vertex.VertexAt(new Point3D(x, y, 1))).Value.Value, 1e-12);
        Shape plate = new Kerf.Engine.Construction.Api.ApiMakePrism(face, new Vector3D(0, 0, 10)).Shape();
        Assert.Equal(1, plate.Distance(Vertex.VertexAt(new Point3D(x, y, 11))).Value.Value, 1e-12);
    }

    // A vertex's tolerance is no reason to put a crossing between its edges' ends: past 0.1 OCCT's check for a gap at a loose
    // vertex took this for outside
    [Theory]
    [InlineData(1e-7)]
    [InlineData(0.2)]
    [InlineData(1)]
    public void AnyOutlineIsToldFromEveryAimedPoint(double vertexTolerance)
    {
        (double X, double Y)[][] outlines =
        [
            s_l,
            [(0, 0), (100, 0), (100, 30), (70, 30), (70, 90), (30, 90), (30, 30), (0, 30)],
            [(0, 0), (100, 0), (100, 80), (70, 80), (70, 30), (30, 30), (30, 80), (0, 80)],
            [(50, 0), (62, 35), (100, 38), (70, 60), (80, 95), (50, 75), (20, 95), (30, 60), (0, 38), (38, 35)],
        ];
        foreach (var outline in outlines)
        {
            AimedPointsAreTold(OnKind("plane", 100), outline, 1, 1, vertexTolerance, _ => (0, 0, 0, 0));
        }
    }

    // Points past each corner on the line from an edge's probed points, 0 to 1e-4 of the size off it, against a count of crossings.
    // The corners' pcurves end where `ends` moves them (of edge i, its start and its end), within the vertices' tolerance
    private static void AimedPointsAreTold(Surface surface, (double X, double Y)[] outline, double scaleU, double scaleV, double vertexTolerance,
                                           Func<int, (double StartU, double StartV, double EndU, double EndV)> ends, double clear = 1e-2)
    {
        Face face = Outline(surface, outline, scaleU, scaleV, vertexTolerance, ends);
        FaceClassifier classifier = FootSide.Classifier();
        double tolerance = FootSide.Tolerance(face);
        int told = 0;
        foreach (var corner in outline)
        {
            for (int e = 0; e < outline.Length; e++)
            {
                var (a, b) = (outline[e], outline[(e + 1) % outline.Length]);
                foreach (double at in new[] { 0.123, 0.3341, 0.5452 })
                {
                    double dx = corner.X - (at * a.X + (1 - at) * b.X), dy = corner.Y - (at * a.Y + (1 - at) * b.Y), length = Math.Sqrt(dx * dx + dy * dy);
                    foreach (double off in new[] { 0, 1e-12, 1e-9, 1e-7, 1e-6, 1e-5, 1e-4, 1e-3, 1e-2 })
                    {
                        foreach (double far in new[] { 0.1, 0.3 })
                        {
                            foreach (int hand in new[] { 1, -1 })
                            {
                                double x = corner.X + far * dx - hand * off * dy / length, y = corner.Y + far * dy + hand * off * dx / length;
                                if (length < 1 || ToOutline(outline, x, y) < clear)
                                {
                                    continue;
                                }

                                classifier.Perform(face, new Point2D(x * scaleU, y * scaleV), tolerance);
                                Assert.True((InOutline(outline, x, y) ? Containment.In : Containment.Out) == classifier.State(), $"({x:R}, {y:R}) is told {classifier.State()}");
                                told++;
                            }
                        }
                    }
                }
            }
        }

        Assert.True(told > 500, $"{told} points");
    }

    private static bool InOutline((double X, double Y)[] p, double x, double y)
    {
        bool inside = false;
        for (int i = 0, j = p.Length - 1; i < p.Length; j = i++)
        {
            if ((p[i].Y > y) != (p[j].Y > y) && x < (p[j].X - p[i].X) * (y - p[i].Y) / (p[j].Y - p[i].Y) + p[i].X)
            {
                inside = !inside;
            }
        }

        return inside;
    }

    private static double ToOutline((double X, double Y)[] p, double x, double y)
    {
        double least = double.PositiveInfinity;
        for (int i = 0, j = p.Length - 1; i < p.Length; j = i++)
        {
            double dx = p[j].X - p[i].X, dy = p[j].Y - p[i].Y, t = Math.Clamp(((x - p[i].X) * dx + (y - p[i].Y) * dy) / (dx * dx + dy * dy), 0, 1);
            least = Math.Min(least, Math.Sqrt(Math.Pow(x - p[i].X - t * dx, 2) + Math.Pow(y - p[i].Y - t * dy, 2)));
        }

        return least;
    }

    // As Polygon, each side a degree-1 spline or, where `perEdge` is more, that many sides in one edge with kinks inside it
    private static Face Outline(Surface surface, (double X, double Y)[] outline, double scaleU, double scaleV, double vertexTolerance,
                                Func<int, (double StartU, double StartV, double EndU, double EndV)> ends, int perEdge = 1)
    {
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, surface, 1e-7);
        Wire wire = new();
        builder.MakeWire(ref wire);
        int n = outline.Length, count = n / perEdge;
        Vertex[] vertices = [.. Enumerable.Range(0, count).Select(i =>
        {
            Vertex v = new();
            builder.MakeVertex(ref v, surface.Evaluate(outline[i * perEdge].X * scaleU, outline[i * perEdge].Y * scaleV), vertexTolerance);
            return v;
        })];
        for (int i = 0; i < count; i++)
        {
            var (su, sv, eu, ev) = ends(i);
            Point2D[] poles = [.. Enumerable.Range(i * perEdge, perEdge + 1).Select(k => (k - i * perEdge) switch
            {
                0 => new Point2D((outline[k % n].X + su) * scaleU, (outline[k % n].Y + sv) * scaleV),
                var last when last == perEdge => new Point2D((outline[k % n].X + eu) * scaleU, (outline[k % n].Y + ev) * scaleV),
                _ => new Point2D(outline[k % n].X * scaleU, outline[k % n].Y * scaleV),
            })];
            Curve2D curve;
            if (perEdge == 1)
            {
                curve = new LineCurve2D(poles[0], new Direction2D(new Vector2D(poles[0], poles[1])));
            }
            else
            {
                int[] multiplicities = [.. Enumerable.Range(0, perEdge + 1).Select(k => k == 0 || k == perEdge ? 2 : 1)];
                curve = new BSplineCurve2D(poles, [.. Enumerable.Range(0, perEdge + 1).Select(k => (double)k)], multiplicities, 1);
            }

            Edge edge = new();
            builder.MakeEdge(ref edge);
            builder.UpdateEdge(edge, curve, face, vertexTolerance);
            builder.Range(edge, 0, perEdge == 1 ? poles[0].DistanceTo(poles[1]) : perEdge);
            builder.Add(edge, vertices[i].Oriented(Orientation.Forward));
            builder.Add(edge, vertices[(i + 1) % count].Oriented(Orientation.Reversed));
            Kerf.Engine.Construction.Library.BrepLibrary.BuildCurve3d(edge);
            builder.Add(wire, edge);
        }

        wire.Closed(true);
        builder.Add(face, wire);
        return face;
    }

    // The review's finding 2: ends that run past one another, not only short, and ends moved any way, within the vertex's
    // tolerance
    [Theory]
    [InlineData("gap")]
    [InlineData("overlap")]
    [InlineData("any")]
    public void EndsThatDoNotMeetLetNoPointThrough(string how)
    {
        (double X, double Y)[] outline = [(0, 0), (60, -10), (100, 20), (55, 35), (95, 80), (40, 60), (10, 90), (25, 40)];
        foreach (double by in new[] { 1e-7, 1e-5, 1e-4, 1e-3, 1e-2 })
        {
            var random = new Random(5);
            AimedPointsAreTold(OnKind("plane", 100), outline, 1, 1, 3 * by, i =>
            {
                var (a, b) = (outline[i], outline[(i + 1) % outline.Length]);
                double dx = b.X - a.X, dy = b.Y - a.Y, l = Math.Sqrt(dx * dx + dy * dy), sign = how == "gap" ? 1 : -1;
                double s = sign * by * random.NextDouble() / l, e = -sign * by * random.NextDouble() / l;
                double R() => by * (2 * random.NextDouble() - 1);
                return how == "any" ? (R(), R(), R(), R()) : (s * dx, s * dy, e * dx, e * dy);
            }, clear: Math.Max(1e-2, 5 * by));
        }
    }

    // Two holes and an outline that meet at one vertex, six ends to it
    [Theory]
    [InlineData(0)]
    [InlineData(1e-5)]
    [InlineData(1e-3)]
    public void ManyEndsAtAVertexLetNoPointThrough(double by)
    {
        var builder = new BrepBuilder();
        Surface surface = OnKind("plane", 100);
        Face face = new();
        builder.MakeFace(ref face, surface, 1e-7);
        (double X, double Y)[][] rings = [[(0, 0), (80, -30), (90, 60)], [(0, 0), (20, 8), (24, 1)], [(0, 0), (30, -6), (24, -7)]];
        Vertex shared = new();
        builder.MakeVertex(ref shared, new Point3D(0, 0, 0), 1e-7 + 3 * by);
        var random = new Random(2);
        double R() => by * (2 * random.NextDouble() - 1);
        foreach (var ring in rings)
        {
            Wire wire = new();
            builder.MakeWire(ref wire);
            Vertex[] vertices = [.. ring.Select((c, i) =>
            {
                Vertex v = new();
                builder.MakeVertex(ref v, new Point3D(c.X, c.Y, 0), 1e-7 + 3 * by);
                return i == 0 ? shared : v;
            })];
            for (int i = 0; i < 3; i++)
            {
                var (from, to) = (new Point2D(ring[i].X + R(), ring[i].Y + R()), new Point2D(ring[(i + 1) % 3].X + R(), ring[(i + 1) % 3].Y + R()));
                Edge edge = new();
                builder.MakeEdge(ref edge);
                builder.UpdateEdge(edge, new LineCurve2D(from, new Direction2D(new Vector2D(from, to))), face, 1e-7 + 3 * by);
                builder.Range(edge, 0, from.DistanceTo(to));
                builder.Add(edge, vertices[i].Oriented(Orientation.Forward));
                builder.Add(edge, vertices[(i + 1) % 3].Oriented(Orientation.Reversed));
                builder.Add(wire, edge);
            }

            wire.Closed(true);
            builder.Add(face, wire);
        }

        FaceClassifier classifier = FootSide.Classifier();
        for (int k = 0; k < 4000; k++)
        {
            // off the vertex on the lines from it to a probed point of an edge, on either side of it, and by it
            var ring = rings[k % 3];
            double at = new[] { 0.123, 0.3341, 0.5452 }[k / 3 % 3], length = 40 * random.NextDouble() * (k % 2 == 0 ? -1 : 0.6), off = Math.Max(by, 1e-9) * (2 * random.NextDouble() - 1);
            double dx = at * ring[1].X + (1 - at) * ring[2].X, dy = at * ring[1].Y + (1 - at) * ring[2].Y, l = Math.Sqrt(dx * dx + dy * dy);
            double x = dx / l * length - dy / l * off, y = dy / l * length + dx / l * off;
            if (rings.Min(r => ToOutline(r, x, y)) < Math.Max(1e-2, 6 * by))
            {
                continue;
            }

            bool inside = rings.Count(r => InOutline(r, x, y)) % 2 == 1;
            classifier.Perform(face, new Point2D(x, y), FootSide.Tolerance(face));
            Assert.True((inside ? Containment.In : Containment.Out) == classifier.State(), $"({x:R}, {y:R}) is told {classifier.State()}");
        }
    }

    // The review's finding 5: parameters that run a million times one another (a spline surface's knots may), so nearly every
    // ray meets an edge at an angle the intersector takes for a touch; and a face 1e-4 to 1e-7 of a parameter wide
    [Theory]
    [InlineData(1e4, 1e-2)]
    [InlineData(1e-8, 1e-2)]
    [InlineData(1e-2, 1e4)]
    [InlineData(1e-6, 1)]
    [InlineData(1e-9, 1e-2)]
    [InlineData(1e-9, 1e-9)]
    [InlineData(1e6, 1e6)]
    public void ParametersOfAnySizeAreTold(double scaleU, double scaleV)
    {
        AimedPointsAreTold(Stretched(scaleU, scaleV), s_l, scaleU, scaleV, 1e-7, _ => (0, 0, 0, 0));
        (double X, double Y)[] slanted = [(0, 0), (60, -10), (100, 20), (55, 35), (95, 80), (40, 60), (10, 90), (25, 40)];
        AimedPointsAreTold(Stretched(scaleU, scaleV), slanted, scaleU, scaleV, 1e-7, _ => (0, 0, 0, 0));
    }

    // A flat bilinear patch, 400 mm square about the origin, whose parameters are the lengths times the scales
    private static BSplineSurface Stretched(double scaleU, double scaleV)
    {
        var poles = new Grid<Point3D>(new Point3D[] { new Point3D(-200, -200, 0), new Point3D(-200, 200, 0), new Point3D(200, -200, 0), new Point3D(200, 200, 0) }, 2, 2);
        return new BSplineSurface(poles, [-200 * scaleU, 200 * scaleU], [-200 * scaleV, 200 * scaleV], [2, 2], [2, 2], 1, 1);
    }

    // Finding 5 also: corners inside one edge, its pcurve a spline with kinks. Three sides to an edge read 285 where 10 is right
    // on a cylinder 10 m across
    [Theory]
    [InlineData(1)]
    [InlineData(1e4)]
    [InlineData(3e5)]
    public void AKinkInsideAnEdgeIsACorner(double size)
    {
        Surface surface = OnKind("cylinder", size);
        int told = 0;
        for (int seed = 0; seed < 30; seed++)
        {
            var random = new Random(seed * 7 + 1);
            (double X, double Y)[] outline = [.. Enumerable.Range(0, 9).Select(i =>
            {
                double angle = 2 * Math.PI * (i + 0.6 * random.NextDouble()) / 9, radius = 0.12 + 0.38 * random.NextDouble();
                return (0.6 + radius * Math.Cos(angle), 0.6 + radius * Math.Sin(angle));
            })];
            Face face = Outline(surface, outline, 1, size, 1e-6, _ => (0, 0, 0, 0), perEdge: 3);
            FaceClassifier classifier = FootSide.Classifier();
            for (int i = 0; i < 100; i++)
            {
                double x = 0.05 + 1.1 * random.NextDouble(), y = 0.05 + 1.1 * random.NextDouble();
                if (ToOutline(outline, x, y) > 1e-3)
                {
                    classifier.Perform(face, new Point2D(x, y * size), FootSide.Tolerance(face));
                    Assert.True((InOutline(outline, x, y) ? Containment.In : Containment.Out) == classifier.State(), $"seed {seed} ({x:R}, {y:R}) is told {classifier.State()}");
                    told++;
                }
            }
        }

        Assert.True(told > 2900);
    }

    // A slit with round ends: arcs, whose own parameter the intersector's end tolerance is, on a face down to 1e-6 of its length wide
    [Theory]
    [InlineData(1)]
    [InlineData(1e-2)]
    [InlineData(1e-4)]
    public void ASlitWithRoundEndsIsTold(double wide)
    {
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, OnKind("plane", 100), 1e-7);
        Wire wire = new();
        builder.MakeWire(ref wire);
        double r = wide / 2;
        Point2D[] corners = [new(0, 0), new(100, 0), new(100, wide), new(0, wide)];
        Vertex[] vertices = [.. corners.Select(c =>
        {
            Vertex v = new();
            builder.MakeVertex(ref v, new Point3D(c.X, c.Y, 0), 1e-7);
            return v;
        })];
        for (int i = 0; i < 4; i++)
        {
            Edge edge = new();
            builder.MakeEdge(ref edge);
            if (i % 2 == 0)
            {
                builder.UpdateEdge(edge, new LineCurve2D(corners[i], new Direction2D(i == 0 ? 1 : -1, 0)), face, 1e-7);
                builder.Range(edge, 0, 100);
            }
            else
            {
                builder.UpdateEdge(edge, new CircleCurve2D(new Axis2D(new Point2D(i == 1 ? 100 : 0, r), new Direction2D(1, 0)), r), face, 1e-7);
                builder.Range(edge, i == 1 ? 1.5 * Math.PI : 0.5 * Math.PI, i == 1 ? 2.5 * Math.PI : 1.5 * Math.PI);
            }

            builder.Add(edge, vertices[i].Oriented(Orientation.Forward));
            builder.Add(edge, vertices[(i + 1) % 4].Oriented(Orientation.Reversed));
            Kerf.Engine.Construction.Library.BrepLibrary.BuildCurve3d(edge);
            builder.Add(wire, edge);
        }

        wire.Closed(true);
        builder.Add(face, wire);
        var random = new Random(4);
        for (int i = 0; i < 2000; i++)
        {
            double x = i % 3 == 0 ? r * (3 * random.NextDouble() - 1.5) : i % 3 == 1 ? 100 + r * (3 * random.NextDouble() - 1.5) : 100 * random.NextDouble(), y = r * (4 * random.NextDouble() - 1);
            double out_ = x < 0 || x > 100 ? Math.Sqrt(Math.Pow(x < 0 ? x : x - 100, 2) + Math.Pow(y - r, 2)) - r : Math.Abs(y - r) - r;
            if (Math.Abs(out_) > 1e-3 * wide + 2e-7)
            {
                DistanceResult d = face.Distance(Vertex.VertexAt(new Point3D(x, y, 1e-3))).Value;
                Assert.InRange(Math.Abs(d.Value - Math.Sqrt(1e-6 + Math.Pow(Math.Max(0, out_), 2))), 0, d.Uncertainty + 1e-12);
            }
        }
    }

    // A half-infinite face, by its bottom corners and up it: told as before, no warning
    [Theory]
    [InlineData("plane", 1)]
    [InlineData("cylinder", 1)]
    [InlineData("cylinder", 1e7)]
    public void AHalfInfiniteFaceIsTold(string kind, double size)
    {
        double wide = kind == "plane" ? size : 0.5, height = 1e-2 * size;
        Surface surface = kind == "plane" ? OnKind(kind, size) : new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), size);
        Face face = new Kerf.Engine.Construction.Api.MakeFace(surface, 0, wide, 0, Kerf.Engine.Foundation.Precision.Infinite(), 1e-7).Face();
        var random = new Random(3);
        for (int i = 0; i < 200; i++)
        {
            double u = wide * (1.6 * random.NextDouble() - 0.3), v = size * (i % 2 == 0 ? Math.Pow(10, -6 * random.NextDouble()) : 100 * random.NextDouble()) * (i % 3 == 0 ? -1 : 1);
            Point3D at = kind == "plane" ? new Point3D(u, v, height) : new Point3D((size + height) * Math.Cos(u), (size + height) * Math.Sin(u), v);
            Result<DistanceResult> d = face.Distance(Vertex.VertexAt(at));
            Assert.Empty(d.Diagnostics);
            Assert.InRange(Math.Abs(d.Value.Value - at.DistanceTo(surface.Evaluate(Math.Clamp(u, 0, wide), Math.Max(0, v)))), 0, d.Value.Uncertainty + 1e-9 * size);
        }
    }

    // Past 1 km across, to 100 km, a curved face is told as at any size, and nothing is warned of (round 1 warned from 1 km)
    [Theory]
    [InlineData("cylinder")]
    [InlineData("cone")]
    [InlineData("sphere")]
    [InlineData("torus")]
    public void AVeryLargeCurvedFaceIsTold(string kind)
    {
        (double X, double Y)[] outline = [(0.1, 0.1), (0.7, 0), (1, 0.3), (0.55, 0.4), (0.95, 0.8), (0.4, 0.6), (0.1, 0.9), (0.25, 0.4)];
        foreach (double size in new[] { 9e5, 1.1e6, 1e7, 1e8 })
        {
            (double su, double sv) = Region(kind, size);
            Surface surface = OnKind(kind, size);
            Face face = Polygon(surface, [.. outline.Select(c => (c.X * su, c.Y * sv))], 1e-7);
            var random = new Random(6);
            for (int i = 0; i < 60; i++)
            {
                double x = random.NextDouble(), y = random.NextDouble();
                if (ToOutline(outline, x, y) < 1e-3)
                {
                    continue;
                }

                Vector3D normal = surface.Derivative(x * su, y * sv, 1, 0).Cross(surface.Derivative(x * su, y * sv, 0, 1));
                Point3D p = surface.Evaluate(x * su, y * sv).Translated(normal.Multiplied(1e-3 * size / normal.Magnitude));
                double truth = InOutline(outline, x, y) ? 1e-3 * size : ToEdges(face, p);
                Result<DistanceResult> d = face.Distance(Vertex.VertexAt(p));
                Assert.Empty(d.Diagnostics);
                Assert.InRange(Math.Abs(d.Value.Value - truth), 0, d.Value.Uncertainty + 1e-9 * size);
            }
        }
    }

    // An offset surface's resolution is its own, not its basis's: a cylinder of 1 offset by 9 runs ten times as far a radian
    [Fact]
    public void AnOffsetFacesBandIsItsOwn()
    {
        var basis = new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 1);
        Face face = Polygon(new OffsetSurface(basis, 9), [(0, 0), (1, 0), (1, 1), (0, 1)], 1e-7);
        Assert.InRange(FootSide.Tolerance(face), 0.5e-8, 1.0001e-8);
    }

    // A foot at the corner of a whole sphere's or torus's parameters, its pole or its seams' crossing, or a little off it: no ray
    // from there keeps off the corner, but it is on the boundary to within what is stated, so the pair stays proved
    [Theory]
    [InlineData(30)]
    [InlineData(1e3)]
    [InlineData(1e6)]
    public void AFootAtAPoleOrASeamsEndIsProved(double size)
    {
        double small = 0.3 * size, gap = 1e-3 * size;
        foreach (double by in new[] { 0, 1e-14, 1e-12, 1e-10, 1e-9, 3e-9, 1e-8, 2e-8, 3e-8, 1e-7, 1e-6 })
        {
            foreach (double angle in new[] { 0, 0.7, Math.PI, 4.5 })
            {
                double x = by * size * Math.Cos(angle), y = by * size * Math.Sin(angle);
                var over = new Point3D(x, y, size + gap + small);
                Check(Primitives.Sphere(size).Value.Shape, over, over.DistanceTo(Point3D.Origin) - size - small);
                var beside = new Point3D(1.25 * size + gap + small, y, x);
                double across = Math.Sqrt(beside.X * beside.X + beside.Y * beside.Y) - size;
                Check(Primitives.Torus(size, 0.25 * size).Value.Shape, beside, Math.Sqrt(across * across + beside.Z * beside.Z) - 0.25 * size - small);
            }
        }

        void Check(Solid solid, Point3D centre, double truth)
        {
            Shape ball = Primitives.Sphere(small).Value.Shape.Transformed(Transform3D.Translation(new Vector3D(centre.X, centre.Y, centre.Z)), copyGeometry: true).Value.Shape;
            Result<DistanceResult> d = solid.Distance(ball);
            Assert.Empty(d.Diagnostics);
            Assert.InRange(Math.Abs(d.Value.Value - truth), 0, d.Value.Uncertainty + 1e-12 * size);
        }
    }

    // An infinite plane is cut to a square 8e-7 across where an edge crosses it, narrower than the 1e-5 the intersection took at
    // an edge's end: the crossing was out of the plane, and the edge's end 0.43 away was the distance
    [Fact]
    public void AnEdgeThroughAnInfinitePlaneIsAtNoDistance()
    {
        var at = new Point3D(3, 5.734312106498663, 0.43133585919848094);
        Face plane = new Kerf.Engine.Construction.Api.MakeFace(new Plane3D(at, new Direction3D(0, 0, 1))).Face();
        Edge edge = new Kerf.Engine.Construction.Api.MakeEdge(new Point3D(0, at.Y, 0), new Point3D(0, at.Y, 4)).Edge();
        Assert.Equal(0, edge.Distance(plane).Value.Value);
    }

    // A face of the plane whose boundary is one closed edge over the pcurve's range
    private static Face OneEdge(Curve2D curve, double first, double last)
    {
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, OnKind("plane", 100), 1e-7);
        Wire wire = new();
        builder.MakeWire(ref wire);
        Point2D at = curve.Evaluate(first);
        Vertex v = new();
        builder.MakeVertex(ref v, new Point3D(at.X, at.Y, 0), 1e-6);
        Edge edge = new();
        builder.MakeEdge(ref edge);
        builder.UpdateEdge(edge, curve, face, 1e-6);
        builder.Range(edge, first, last);
        builder.Add(edge, v.Oriented(Orientation.Forward));
        builder.Add(edge, v.Oriented(Orientation.Reversed));
        Kerf.Engine.Construction.Library.BrepLibrary.BuildCurve3d(edge);
        builder.Add(wire, edge);
        wire.Closed(true);
        builder.Add(face, wire);
        return face;
    }

    private static Point2D[] Star(int seed, int count)
    {
        var random = new Random(seed * 3 + 1);
        return [.. Enumerable.Range(0, count).Select(i =>
        {
            double angle = 2 * Math.PI * (i + 0.6 * random.NextDouble()) / count, radius = 12 + 38 * random.NextDouble();
            return new Point2D(radius * Math.Cos(angle), radius * Math.Sin(angle));
        })];
    }

    // Points past each corner on the lines from where OCCT aims on the edge, on them or a little off, told by a polygon of the curve
    private static void ToldPastCorners(BSplineCurve2D curve, double first, double last, Point2D[] corners, int seed)
    {
        Face face = OneEdge(curve, first, last);
        const int N = 4000;
        (double X, double Y)[] outline = [.. Enumerable.Range(0, N).Select(i => curve.Evaluate(first + (last - first) * i / N)).Select(p => (p.X, p.Y))];
        var random = new Random(seed);
        foreach (Point2D corner in corners)
        {
            foreach (double part in new[] { 0.123, 0.3341, 0.5452 })
            {
                foreach (double off in new[] { 0, 1e-14, 1e-13, -1e-12, -1e-11, 1e-10, 1e-9, -1e-8 })
                {
                    Vector2D along = new(curve.Evaluate(part * first + (1 - part) * last), corner);
                    if (along.Magnitude < 0.1)
                    {
                        continue;
                    }

                    along /= along.Magnitude;
                    double far = 0.3 + 15 * random.NextDouble();
                    double x = corner.X + along.X * far - along.Y * off, y = corner.Y + along.Y * far + along.X * off;
                    if (ToOutline(outline, x, y) > 0.2)
                    {
                        Assert.True((InOutline(outline, x, y) ? Containment.In : Containment.Out) == Side(face, x, y), $"seed {seed} ({x:R}, {y:R}) is told {Side(face, x, y)}");
                    }
                }
            }
        }
    }

    // Round 2's finding 1: a control point repeated degree times at simple knots is a corner where the curve stops, not a knot of
    // full multiplicity
    [Theory]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(5)]
    public void ARepeatedControlPointIsACorner(int degree)
    {
        for (int seed = 0; seed < 8; seed++)
        {
            Point2D[] corners = Star(seed, 8);
            Point2D[] poles = [corners[0], .. corners.Skip(1).SelectMany(c => Enumerable.Repeat(c, degree)), corners[0]];
            int spans = poles.Length - degree;
            double[] knots = [.. Enumerable.Range(0, spans + 1).Select(i => -3.3 + 0.7 * i)];
            int[] multiplicities = [.. knots.Select((_, i) => i == 0 || i == spans ? degree + 1 : 1)];
            ToldPastCorners(new BSplineCurve2D(poles, knots, multiplicities, degree), knots[0], knots[^1], corners, seed);
        }
    }

    // The same finding: the corners of a periodic spline whose edge starts part way round are a period on from its knots
    [Theory]
    [InlineData(0)]
    [InlineData(0.37)]
    [InlineData(-1.63)]
    public void APeriodicSplinesCornersAreFoundRoundItsStart(double start)
    {
        for (int seed = 0; seed < 40; seed++)
        {
            Point2D[] corners = Star(seed, 8);
            Point2D[] poles = [.. corners.SelectMany((c, i) => new[] { c, new Point2D((c.X + corners[(i + 1) % 8].X) / 2, (c.Y + corners[(i + 1) % 8].Y) / 2) })];
            double[] knots = [.. Enumerable.Range(0, 9).Select(i => (double)i)];
            ToldPastCorners(new BSplineCurve2D(poles, knots, [.. knots.Select(_ => 2)], 2, true), 8 * start, 8 * start + 8, corners, seed);
        }
    }

    // Finding 2: a band right round a cylinder with no seam has a vertex on each edge whose two ends are a turn apart. They are not
    // one corner, as wide as the face, which refused every ray
    [Fact]
    public void ABandWithoutASeamIsTold()
    {
        Surface surface = OnKind("cylinder", 100);
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, surface, 1e-7);
        foreach (var (v, way) in new[] { (10.0, 1), (90.0, -1) })
        {
            Wire wire = new();
            builder.MakeWire(ref wire);
            Vertex vertex = new();
            builder.MakeVertex(ref vertex, surface.Evaluate(0, v), 1e-7);
            Edge edge = new();
            builder.MakeEdge(ref edge);
            builder.UpdateEdge(edge, new LineCurve2D(new Point2D(way > 0 ? 0 : 2 * Math.PI, v), new Direction2D(way, 0)), face, 1e-7);
            builder.Range(edge, 0, 2 * Math.PI);
            builder.Add(edge, vertex.Oriented(Orientation.Forward));
            builder.Add(edge, vertex.Oriented(Orientation.Reversed));
            Kerf.Engine.Construction.Library.BrepLibrary.BuildCurve3d(edge);
            builder.Add(wire, edge);
            wire.Closed(true);
            builder.Add(face, wire);
        }

        for (int i = 0; i < 50; i++)
        {
            double u = 0.1257 * i + 0.01;
            Result<DistanceResult> d = face.Distance(Vertex.VertexAt(new Point3D(31 * Math.Cos(u), 31 * Math.Sin(u), 50)));
            Assert.Empty(d.Diagnostics);
            Assert.Equal(1, d.Value.Value, 1e-9);
        }
    }

    // Finding 2 also: OCCT's three points of a uniform polyline of 10,000 spans are its own corners, so every ray to them is
    // refused; the points aimed at after them tell the side
    [Fact]
    public void WhereItsThreePointsAreCornersAnEdgeIsAimedAtElsewhere()
    {
        const int N = 10000;
        Point2D At(int i) => new(50 * Math.Cos(2 * Math.PI * (i % N) / N), 40 * Math.Sin(2 * Math.PI * (i % N) / N));
        double[] knots = [.. Enumerable.Range(0, N + 1).Select(i => (double)i)];
        Face face = OneEdge(new BSplineCurve2D([.. Enumerable.Range(0, N + 1).Select(At)], knots, [.. knots.Select((_, i) => i is 0 or N ? 2 : 1)], 1), 0, N);
        foreach (var (x, y) in new[] { (0.0, 0.0), (3.0, 7.0), (-30.0, 11.0), (12.5, -33.0), (48.0, 35.0), (-60.0, 1.0) })
        {
            Assert.Equal(x * x / 2500 + y * y / 1600 < 1 ? Containment.In : Containment.Out, Side(face, x, y));
        }
    }

    // Finding 3: pcurves run over so great a range that no point of them is aimed at (the speed under 1e-9). The face was taken for
    // one without edges, all inside; now its side isn't told, and a distance outside it is warned of
    [Fact]
    public void AFaceNoPointOfWhichIsAimedAtIsNotAllInside()
    {
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, OnKind("plane", 100), 1e-7);
        Wire wire = new();
        builder.MakeWire(ref wire);
        Point2D[] corners = [new(0, 0), new(100, 0), new(100, 100), new(0, 100)];
        Vertex[] vertices = [.. corners.Select(c =>
        {
            Vertex v = new();
            builder.MakeVertex(ref v, new Point3D(c.X, c.Y, 0), 1e-7);
            return v;
        })];
        for (int i = 0; i < 4; i++)
        {
            Edge edge = new();
            builder.MakeEdge(ref edge);
            builder.UpdateEdge(edge, new BSplineCurve2D([corners[i], corners[(i + 1) % 4]], [0, 1e12], [2, 2], 1), face, 1e-7);
            builder.Range(edge, 0, 1e12);
            builder.Add(edge, vertices[i].Oriented(Orientation.Forward));
            builder.Add(edge, vertices[(i + 1) % 4].Oriented(Orientation.Reversed));
            Kerf.Engine.Construction.Library.BrepLibrary.BuildCurve3d(edge);
            builder.Add(wire, edge);
        }

        wire.Closed(true);
        builder.Add(face, wire);
        FaceClassifier classifier = FootSide.Classifier();
        classifier.Perform(face, new Point2D(130, 50), FootSide.Tolerance(face));
        Assert.Equal(Containment.On, classifier.State());
        Assert.True(classifier.IsUndecided);
        Result<DistanceResult> d = face.Distance(Vertex.VertexAt(new Point3D(130, 50, 0.1)));
        Assert.True(!d.Diagnostics.IsEmpty || Math.Abs(d.Value.Value - Math.Sqrt(900.01)) <= d.Value.Uncertainty);
    }

    // A point at the end of a round cap's one edge, or a rounding off it, is never told out by a ray that misses the corner, and
    // the cap is still named beside the vertex, as before these decisions
    [Theory]
    [InlineData(0)]
    [InlineData(-3.67394039744206e-15)]
    [InlineData(1e-9)]
    public void AnEdgesEndIsNotOutside(double y)
    {
        Face cap = OneEdge(new CircleCurve2D(new Axis2D(new Point2D(0, 0), new Direction2D(1, 0)), 15), 0, 2 * Math.PI);
        Assert.NotEqual(Containment.Out, Side(cap, 15, y));
        Solid cylinder = Primitives.Cylinder(15, 40).Value.Shape;
        Assert.Equal(2, cylinder.Distance(Vertex.VertexAt(new Point3D(15, y, 40))).Value.Solutions.Length);
    }

    // Decision 87408: a face whose seam steps half way round it, as a clean leaves a hole's wall joined from two pieces, is a turn
    // and a half wide in its parameters. Its points half a turn past the first were read as off it, by a vertex and an edge
    [Theory]
    [InlineData("cylinder")]
    [InlineData("cone")]
    public void AFaceWiderThanATurnHoldsItsPointsATurnOn(string kind)
    {
        Surface surface = OnKind(kind, 10);
        const double Pi = Math.PI;
        Face face = Polygon(surface, [(0, 0), (2 * Pi, 0), (2 * Pi, 1), (3 * Pi, 1), (3 * Pi, 2), (Pi, 2), (Pi, 1), (0, 1)], 1e-7);
        Assert.True(FootSide.Turns.Of(face).Any);
        for (int i = 0; i < 24; i++)
        {
            double u = (i + 0.5) * Pi / 12;
            foreach (double v in new[] { 0.25, 0.75, 1.25, 1.75 })
            {
                Point3D at = surface.Evaluate(u, v);
                Vector3D du = surface.Derivative(u, v, 1, 0), dv = surface.Derivative(u, v, 0, 1);
                Vector3D normal = du.Cross(dv) / du.Cross(dv).Magnitude;
                DistanceResult on = face.Distance(Vertex.VertexAt(at)).Value;
                Assert.InRange(on.Value, 0, 1e-9);
                Point3D off = at + 0.05 * normal;
                Assert.Equal(0.05, face.Distance(Vertex.VertexAt(off)).Value.Value, 1e-9);
                // An edge across the axis, nearest at its middle
                Vector3D along = 0.5 * (du / du.Magnitude);
                Assert.Equal(0.05, face.Distance(Edge.Line(off - along, off + along).Value).Value.Value, 1e-6);
            }
        }

        // Nothing else is let in: above and below the face it's as far as its rims
        Assert.False(FootSide.Turns.Of(Polygon(surface, [(0, 0), (2 * Pi, 0), (2 * Pi, 1), (0, 1)], 1e-7)).Any);
        Assert.Equal(1, face.Distance(Vertex.VertexAt(surface.Evaluate(0.5, 3))).Value.Value, 1e-6);
    }
}
