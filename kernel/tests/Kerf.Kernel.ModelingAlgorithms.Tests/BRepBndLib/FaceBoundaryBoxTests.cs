// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit.Abstractions;
using Tool = Kerf.Engine.Topology.Brep.Tool;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 12505: a face's optimal box holds the face, its surface over the region its pcurves bound, where a side of it
/// is taken from the face's edges. An edge's 3D curve may part from its pcurve on the surface by up to the edge's
/// tolerance, and OCCT's optimal box read the 3D curves alone wherever it took a side from the edges (a face bounded by
/// its edges, or a side cut back to them by AdjustFaceBox), so it fell short of the face wherever a pcurve reaches further:
/// NIST CTC-02 (AP203 with PMI) face 368, 2.3e-5 short in y along a pcurve that dips past its surface's knot. Each case is a
/// face over a rectangle of its surface's parameters whose one side's pcurve bulges out of the rectangle or into it (past
/// the knots, on a spline, where it bulges out across a bound) while that edge's 3D curve stays the straight side's image,
/// its tolerance covering the gap; every box is checked against the surface densely along every pcurve, the edges' 3D
/// curves, and a grid of the face's inside.
/// </summary>
public class FaceBoundaryBoxTests(ITestOutputHelper output)
{
    public enum Kind
    {
        Open,
        Rational,
        PeriodicInU,
        Bezier,
        RationalBezier,
        Plane,
        Cylinder,
    }

    public enum Side
    {
        VLow,
        UHigh,
        VHigh,
        ULow,
    }

    // The bulge as a share of the side's span across it, out of the rectangle (positive) or into it
    public static readonly double[] Bulges = [1e-6, -1e-6, 1e-4, -1e-4, 1e-2, -1e-2];

    public static TheoryData<Kind, Side, double> Cases()
    {
        var data = new TheoryData<Kind, Side, double>();
        foreach (Kind kind in Enum.GetValues<Kind>())
        {
            foreach (Side side in Enum.GetValues<Side>())
            {
                foreach (double bulge in Bulges)
                {
                    data.Add(kind, side, bulge);
                }
            }
        }
        return data;
    }

    private static Surface Make(Kind kind) => kind switch
    {
        Kind.Plane => new PlaneSurface(new CoordinateSystem(new Point3D(1, 2, 3), new Direction3D(0, -0.4, 1), new Direction3D(1, 0, 0))),
        Kind.Cylinder => new CylindricalSurface(new CoordinateSystem(new Point3D(1, 2, 3), new Direction3D(0.2, 0.1, 1), new Direction3D(1, 0, -0.2)), 5),
        _ => KnotOverhangBoxTests.Make((KnotOverhangBoxTests.Kind)Enum.Parse(typeof(KnotOverhangBoxTests.Kind), kind.ToString())),
    };

    // The rectangle of parameters: a spline's whole range (part of a periodic direction's), so a bulge out of it passes the knots
    private static (double U1, double U2, double V1, double V2) Rectangle(Kind kind, Surface surface)
    {
        switch (kind)
        {
            case Kind.Plane:
                return (0, 10, 0, 6);
            case Kind.Cylinder:
                return (0.3, 2.5, 0, 6);
        }
        surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        return surface.IsUPeriodic ? (0.5, 6.5, v1, v2) : (u1, u2, v1, v2);
    }

    // A cubic from a to b across the rectangle's side, parametrised as the side's iso-curve is (by u along a v side, by v
    // along a u side), pushed off the side by `push` in the middle (by three quarters of it at the top), zero at its ends
    private static BSplineCurve2D Bulged(Point2D a, Point2D b, Vector2D push)
    {
        bool alongU = a.Y == b.Y;
        double t1 = alongU ? a.X : a.Y, t2 = alongU ? b.X : b.Y;
        Point2D At(double s, double off) => new(a.X + (b.X - a.X) * s + push.X * off, a.Y + (b.Y - a.Y) * s + push.Y * off);
        return new BSplineCurve2D([At(0, 0), At(1.0 / 3, 1), At(2.0 / 3, 1), At(1, 0)], [t1, t2], [4, 4], 3);
    }

    /// <summary>
    /// The face over the rectangle, bounded by its four sides; the given side's pcurve bulged by the share given, its 3D curve
    /// the straight side's image (the surface's iso-curve), and its tolerance the gap between them, so the face is valid.
    /// </summary>
    internal static Face BulgedFace(Surface surface, (double U1, double U2, double V1, double V2) r, Side bulged, double share)
    {
        var builder = new BrepBuilder();
        Point2D[] corners = [new(r.U1, r.V1), new(r.U2, r.V1), new(r.U2, r.V2), new(r.U1, r.V2)];
        Vertex[] vertices = [.. corners.Select(c => TestShapes.Vertex(surface.Value(c.X, c.Y)))];
        Face face = new();
        builder.MakeFace(ref face, surface, 1e-7);
        Wire wire = new();
        builder.MakeWire(ref wire);
        // Each side runs the way its iso-curve's parameter grows: VLow and VHigh along u, UHigh and ULow along v
        (int From, int To, bool AlongU, Vector2D Out)[] sides =
        [
            (0, 1, true, new Vector2D(0, -(r.V2 - r.V1))), (1, 2, false, new Vector2D(r.U2 - r.U1, 0)),
            (3, 2, true, new Vector2D(0, r.V2 - r.V1)), (0, 3, false, new Vector2D(-(r.U2 - r.U1), 0)),
        ];
        for (int k = 0; k < 4; k++)
        {
            var (from, to, alongU, outward) = sides[k];
            Point2D a = corners[from], b = corners[to];
            Curve3D curve = alongU ? surface.VIso(a.Y) : surface.UIso(a.X);
            double t1 = alongU ? a.X : a.Y, t2 = alongU ? b.X : b.Y;
            Curve2D pcurve = (int)bulged == k
                ? Bulged(a, b, outward * share)
                : new LineCurve2D(new Point2D(alongU ? 0 : a.X, alongU ? a.Y : 0), alongU ? new Direction2D(1, 0) : new Direction2D(0, 1));
            // The gap between the 3D curve and the pcurve on the surface, at the same parameter
            double gap = Enumerable.Range(0, 401).Max(i =>
            {
                double t = t1 + (t2 - t1) * i / 400;
                Point2D q = pcurve.Value(t);
                return curve.Value(t).DistanceTo(surface.Value(q.X, q.Y));
            });
            double tolerance = Math.Max(1e-7, 1.5 * gap);
            Edge edge = TestShapes.Edge(curve, t1, t2, vertices[from], vertices[to]);
            builder.UpdateEdge(edge, pcurve, face, tolerance);
            builder.UpdateVertex(vertices[from], surface.Value(a.X, a.Y), tolerance);
            builder.UpdateVertex(vertices[to], surface.Value(b.X, b.Y), tolerance);
            builder.Add(wire, k < 2 ? edge : edge.Reversed());
        }
        wire.Closed(true);
        builder.Add(face, wire);
        return TestShapes.Frozen(face);
    }

    // Every point the face's box is to hold: the surface densely along each pcurve and over a grid of the face's inside, and
    // the edges' 3D curves
    internal static (BoundingBox Trim, BoundingBox Curves) Reference(Face face)
    {
        Surface surface = Tool.Surface(face, out _)!;
        var trim = new List<Point3D>();
        var curves = new List<Point3D>();
        double u1 = double.MaxValue, u2 = double.MinValue, v1 = double.MaxValue, v2 = double.MinValue;
        foreach (Edge edge in face.AllEdges())
        {
            Curve2D pcurve = Tool.CurveOnSurface(edge, face, out double f, out double l)!;
            Curve3D curve = Tool.Curve(edge, out _, out double cf, out double cl)!;
            for (int i = 0; i <= 2000; i++)
            {
                Point2D q = pcurve.Value(f + (l - f) * i / 2000);
                (u1, u2, v1, v2) = (Math.Min(u1, q.X), Math.Max(u2, q.X), Math.Min(v1, q.Y), Math.Max(v2, q.Y));
                trim.Add(surface.Value(q.X, q.Y));
                curves.Add(curve.Value(cf + (cl - cf) * i / 2000));
            }
        }
        var classifier = new FClass2d(face, 1e-9);
        const int n = 120;
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= n; j++)
            {
                var q = new Point2D(u1 + (u2 - u1) * i / n, v1 + (v2 - v1) * j / n);
                if (classifier.Perform(q) == Containment.In)
                {
                    trim.Add(surface.Value(q.X, q.Y));
                }
            }
        }
        return (BoundingBox.Of([.. trim]), BoundingBox.Of([.. curves]));
    }

    // How far the points reach past the box; 0 or less where it holds them
    internal static double Short(BoundingBox box, BoundingBox points) =>
        new[]
        {
            box.Min.X - points.Min.X, box.Min.Y - points.Min.Y, box.Min.Z - points.Min.Z,
            points.Max.X - box.Max.X, points.Max.Y - box.Max.Y, points.Max.Z - box.Max.Z,
        }.Max();

    // The boxes' own rounding and their curves' numerical search (OCCT's, decision 12406), at coordinates of about 20
    private const double Rounding = 1e-10;

    /// <summary>
    /// The face's optimal box, and that of a compound holding it beside a far vertex, hold the face along its pcurves and
    /// inside, and its edges' 3D curves; so do its loose boxes, which hold them grown by the tolerances.
    /// </summary>
    [Theory]
    [MemberData(nameof(Cases))]
    public void A_faces_box_holds_it_where_a_pcurve_parts_from_its_edge(Kind kind, Side side, double share)
    {
        Surface surface = Make(kind);
        Face face = BulgedFace(surface, Rectangle(kind, surface), side, share);
        var (trim, curves) = Reference(face);
        Shape whole = Compound.Create([face, TestShapes.Vertex(new Point3D(100, 100, 100))]);
        Box cutBox = new();
        Kerf.Engine.Measurement.Bounds.AddOptimal(face, ref cutBox, false, false, out int cuts);
        foreach (var (name, box) in new[]
                 {
                     ("optimal", face.BoundingBox(optimal: true)), ("whole shape's optimal", whole.BoundingBox(optimal: true)),
                     ("loose", face.BoundingBox()), ("whole shape's loose", whole.BoundingBox()),
                 })
        {
            double trimShort = Short(box, trim), curvesShort = Short(box, curves);
            output.WriteLine($"{kind} {side} {share:G3}: {name} box short of the trim by {trimShort:G3}, of the 3D curves by {curvesShort:G3} (cuts {cuts})");
            Assert.True(trimShort <= Rounding, $"The face's {name} box is short of the face by {trimShort:G4}");
            Assert.True(curvesShort <= Rounding, $"The face's {name} box is short of its edges' 3D curves by {curvesShort:G4}");
        }
    }
}
