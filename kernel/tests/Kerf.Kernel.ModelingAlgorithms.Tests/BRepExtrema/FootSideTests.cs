// Kerf: tests of which side of a face's boundary a distance's foot lies (decisions 89552 and 89553).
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

    // A face so small for its place that every ray passes a corner within its rounding is told as OCCT tells it, not refused
    [Fact]
    public void WhereEveryRayPassesACornerTheyAreUsed()
    {
        const double At = 1e12;
        Face face = Polygon(new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0))),
            [(At, At), (At + 0.015625, At), (At + 0.015625, At + 0.015625), (At, At + 0.015625)], 1e-7);
        Assert.Equal(Containment.In, Side(face, At + 0.0078125, At + 0.0078125));
        Assert.Equal(Containment.Out, Side(face, At + 0.0625, At + 0.0078125));
    }

    // Past 1 km across a curved face's side isn't always told right, and the distance says so; planes, faces under it, and an
    // ordinary part placed 10 km away don't
    [Theory]
    [InlineData("cylinder", 5e5, 0, false)]
    [InlineData("cylinder", 2e6, 0, true)]
    [InlineData("torus", 5e5, 0, false)]
    [InlineData("torus", 5e6, 0, true)]
    [InlineData("plane", 1e7, 0, false)]
    [InlineData("cylinder", 100, 1e7, false)]
    public void AVeryLargeCurvedFaceIsWarnedOf(string kind, double size, double away, bool warned)
    {
        (double su, double sv) = Region(kind, size);
        Surface surface = OnKind(kind, size);
        Shape face = Polygon(surface, [(0, 0), (su, 0), (su, sv), (0, sv)], 1e-7);
        Point3D p = surface.Evaluate(0.5 * su, 0.4 * sv);
        if (away != 0)
        {
            face = face.Transformed(Transform3D.Translation(new Vector3D(away, away, away)), copyGeometry: true).Value.Shape;
            p = p.Translated(new Vector3D(away, away, away));
        }

        Result<DistanceResult> d = face.Distance(Vertex.VertexAt(p));
        Assert.InRange(d.Value.Value, 0, 1e-7 + 1e-14 * (size + away));
        Assert.Equal(warned, d.Diagnostics.Any(x => x.Code == MeasurementDiagnostics.DistanceUnproven));
        if (warned)
        {
            Assert.True(d.Diagnostics[0].TryGetValue("across", out double across) && across > 1e6 && across < 3 * size);
        }
    }
}
