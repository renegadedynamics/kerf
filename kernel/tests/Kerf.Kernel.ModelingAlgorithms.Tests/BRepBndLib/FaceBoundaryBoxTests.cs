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
/// Decision 12505: a face's optimal box holds the face, its surface over the region its pcurves bound, and its edges' 3D
/// curves, whatever path bounded it. An edge's 3D curve may part from its pcurve on the surface by up to the edge's
/// tolerance; OCCT's optimal box read the 3D curves alone wherever it took a side from the edges (a face bounded by its
/// edges, or a side cut back to them by AdjustFaceBox), read no pcurve of a face it took for a natural restriction, and
/// clamped a face's range to its surface's bounds (a sphere's pole), so it fell short of the face wherever a pcurve reaches
/// further: NIST CTC-02 (AP203 with PMI) face 368, 2.3e-5 short in y. Each case is a face over a rectangle of its surface's
/// parameters whose one side's pcurve bulges out of the rectangle or into it (an arch), or out and back through the side's
/// middle (an S, which the natural-restriction test, reading the middle alone, took for the side), past the knots on a
/// spline where it bulges out across a bound, while that edge's 3D curve stays the straight side's image, its tolerance
/// covering the gap; every box is checked against the surface densely along every pcurve, the edges' 3D curves, and the
/// face's inside (a grid refined about each extreme), and the optimal box also from above.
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
        // A wedge of a sphere whose meridians run 1e-4 past its pole
        SpherePastPole,
    }

    public enum Side
    {
        VLow,
        UHigh,
        VHigh,
        ULow,
    }

    public enum Shape
    {
        // Out of the rectangle or into it, zero at the ends
        Arch,
        // Out and back, through the side at its middle
        S,
        // The pcurve straight, the 3D curve moved off the surface by the share of the side's span, each way along (1, 1, 1)
        Lifted,
    }

    // The bulge as a share of the side's span across it, out of the rectangle (positive) or into it
    public static readonly double[] Bulges = [1e-6, -1e-6, 1e-4, -1e-4, 1e-2, -1e-2];

    public static TheoryData<Kind, Side, Shape, double> Cases()
    {
        var data = new TheoryData<Kind, Side, Shape, double>();
        foreach (Kind kind in Enum.GetValues<Kind>())
        {
            foreach (Side side in Enum.GetValues<Side>())
            {
                foreach (double bulge in kind == Kind.SpherePastPole ? [0, .. Bulges] : Bulges)
                {
                    data.Add(kind, side, Shape.Arch, bulge);
                }
                // An S on a face over a spline's whole range, which the natural-restriction test reads
                if (kind is Kind.Open or Kind.Rational or Kind.Bezier or Kind.RationalBezier)
                {
                    foreach (double bulge in new[] { 1e-5, -1e-5, 1e-3, -1e-3 })
                    {
                        data.Add(kind, side, Shape.S, bulge);
                    }
                }
                // A 3D curve off its surface, past a side no edge cuts back
                foreach (double lift in new[] { 1e-4, -1e-4, 1e-2, -1e-2 })
                {
                    data.Add(kind, side, Shape.Lifted, lift);
                }
            }
        }
        return data;
    }

    private static Surface Make(Kind kind) => kind switch
    {
        Kind.Plane => new PlaneSurface(new CoordinateSystem(new Point3D(1, 2, 3), new Direction3D(0, -0.4, 1), new Direction3D(1, 0, 0))),
        Kind.Cylinder => new CylindricalSurface(new CoordinateSystem(new Point3D(1, 2, 3), new Direction3D(0.2, 0.1, 1), new Direction3D(1, 0, -0.2)), 5),
        Kind.SpherePastPole => new SphericalSurface(new CoordinateSystem(new Point3D(1, 2, 3), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5),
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
            case Kind.SpherePastPole:
                return (0, 0.5, 1, Math.PI / 2 + 1e-4);
        }
        surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        return surface.IsUPeriodic ? (0.5, 6.5, v1, v2) : (u1, u2, v1, v2);
    }

    // A cubic from a to b along the rectangle's side, parametrised as the side's iso-curve is (by u along a v side, by v
    // along a u side), its middle poles pushed off the side by `push`: both one way (an arch, three quarters of it at the
    // top), or one each way (an S, crossing the side at its middle)
    private static BSplineCurve2D Bulged(Point2D a, Point2D b, Vector2D push, Shape shape)
    {
        bool alongU = a.Y == b.Y;
        double t1 = alongU ? a.X : a.Y, t2 = alongU ? b.X : b.Y;
        Point2D At(double s, double off) => new(a.X + (b.X - a.X) * s + push.X * off, a.Y + (b.Y - a.Y) * s + push.Y * off);
        return new BSplineCurve2D([At(0, 0), At(1.0 / 3, 1), At(2.0 / 3, shape == Shape.S ? -1 : 1), At(1, 0)], [t1, t2], [4, 4], 3);
    }

    /// <summary>
    /// The face over the rectangle, bounded by its four sides; the given side's pcurve bulged by the share given, its 3D curve
    /// the straight side's image (the surface's iso-curve), and its tolerance half as much again as the gap between them, so
    /// the face is valid. Returns the largest gap.
    /// </summary>
    internal static Face BulgedFace(Surface surface, (double U1, double U2, double V1, double V2) r, Side bulged, Shape shape, double share, out double gap)
    {
        var builder = new BrepBuilder();
        Point2D[] corners = [new(r.U1, r.V1), new(r.U2, r.V1), new(r.U2, r.V2), new(r.U1, r.V2)];
        Vertex[] vertices = [.. corners.Select(c => TestShapes.Vertex(surface.Value(c.X, c.Y)))];
        Face face = new();
        builder.MakeFace(ref face, surface, 1e-7);
        Wire wire = new();
        builder.MakeWire(ref wire);
        gap = 0;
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
            if ((int)bulged == k && shape == Shape.Lifted)
            {
                double d = share * Math.Sqrt(outward.SquareMagnitude) / Math.Sqrt(3);
                curve = (Curve3D)curve.Translated(new Vector3D(d, d, d));
            }
            Curve2D pcurve = (int)bulged == k && share != 0 && shape != Shape.Lifted
                ? Bulged(a, b, outward * share, shape)
                : new LineCurve2D(new Point2D(alongU ? 0 : a.X, alongU ? a.Y : 0), alongU ? new Direction2D(1, 0) : new Direction2D(0, 1));
            // The gap between the 3D curve and the pcurve on the surface, at the same parameter
            double edgeGap = Enumerable.Range(0, 401).Max(i =>
            {
                double t = t1 + (t2 - t1) * i / 400;
                Point2D q = pcurve.Value(t);
                return curve.Value(t).DistanceTo(surface.Value(q.X, q.Y));
            });
            gap = Math.Max(gap, edgeGap);
            double tolerance = Math.Max(1e-7, 1.5 * edgeGap);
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

    // Every point the face's box is to hold: the surface densely along each pcurve, and over the face's inside (a grid by
    // the face classifier, refined about the grid's extreme each way, so an extreme inside the face is found to rounding);
    // and the edges' 3D curves
    internal static (BoundingBox Trim, BoundingBox Curves, (double U1, double U2, double V1, double V2) Range) Reference(Face face)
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
        double du = (u2 - u1) / n, dv = (v2 - v1) / n;
        var best = new (double Value, Point2D At)[6];
        for (int k = 0; k < 6; k++)
        {
            best[k] = (double.NegativeInfinity, default);
        }
        void Visit(Point2D q)
        {
            if (classifier.Perform(q) != Containment.In)
            {
                return;
            }
            Point3D p = surface.Value(q.X, q.Y);
            trim.Add(p);
            double[] signed = [-p.X, -p.Y, -p.Z, p.X, p.Y, p.Z];
            for (int k = 0; k < 6; k++)
            {
                if (signed[k] > best[k].Value)
                {
                    best[k] = (signed[k], q);
                }
            }
        }
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= n; j++)
            {
                Visit(new Point2D(u1 + du * i, v1 + dv * j));
            }
        }
        // Each extreme refined: a finer grid over two cells about it, five times over
        for (int k = 0; k < 6; k++)
        {
            double cu = du, cv = dv;
            for (int level = 0; level < 5 && !double.IsNegativeInfinity(best[k].Value); level++)
            {
                Point2D at = best[k].At;
                for (int i = -10; i <= 10; i++)
                {
                    for (int j = -10; j <= 10; j++)
                    {
                        Visit(new Point2D(at.X + cu * i / 5, at.Y + cv * j / 5));
                    }
                }
                (cu, cv) = (cu / 5, cv / 5);
            }
        }
        return (BoundingBox.Of([.. trim]), BoundingBox.Of([.. curves]), (u1, u2, v1, v2));
    }

    // How far the points reach past the box; 0 or less where it holds them
    internal static double Short(BoundingBox box, BoundingBox points) =>
        new[]
        {
            box.Min.X - points.Min.X, box.Min.Y - points.Min.Y, box.Min.Z - points.Min.Z,
            points.Max.X - box.Max.X, points.Max.Y - box.Max.Y, points.Max.Z - box.Max.Z,
        }.Max();

    private static BoundingBox Bounding(in Box box)
    {
        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        return new BoundingBox(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1));
    }

    // How far the box reaches past the points: its looseness
    private static double Over(BoundingBox box, BoundingBox points) =>
        new[]
        {
            points.Min.X - box.Min.X, points.Min.Y - box.Min.Y, points.Min.Z - box.Min.Z,
            box.Max.X - points.Max.X, box.Max.Y - points.Max.Y, box.Max.Z - points.Max.Z,
        }.Max();

    // The boxes' own rounding and their curves' numerical search (OCCT's, decision 12406), at coordinates of about 20
    private const double Rounding = 1e-10;

    /// <summary>
    /// The face's optimal box, and that of a compound holding it beside a far vertex, hold the face along its pcurves and
    /// inside, and its edges' 3D curves; so do its loose boxes, the 3D curves within the edges' tolerance. The face's optimal
    /// box is no larger than the face, its 3D curves and (for a curved face) its surface over the rectangle of parameters its
    /// pcurves reach, as OCCT bounds it, by more than the gap between its edges' readings and their tolerance (as far as a
    /// sampled reference shows: refined, it finds the face's extremes inside to about 1e-9).
    /// </summary>
    [Theory]
    [MemberData(nameof(Cases))]
    public void A_faces_box_holds_it_where_a_pcurve_parts_from_its_edge(Kind kind, Side side, Shape shape, double share)
    {
        Surface surface = Make(kind);
        Face face = BulgedFace(surface, Rectangle(kind, surface), side, shape, share, out double gap);
        var (trim, curves, range) = Reference(face);
        Kerf.Topology.Shape whole = Compound.Create([face, TestShapes.Vertex(new Point3D(100, 100, 100))]);
        Box cutBox = new();
        Kerf.Engine.Measurement.Bounds.AddOptimal(face, ref cutBox, false, false, out int cuts);
        BoundingBox optimal = face.BoundingBox(optimal: true);
        foreach (var (name, box) in new[]
                 {
                     ("optimal", optimal), ("whole shape's optimal", whole.BoundingBox(optimal: true)),
                     ("loose", face.BoundingBox()), ("whole shape's loose", whole.BoundingBox()),
                 })
        {
            double trimShort = Short(box, trim), curvesShort = Short(box, curves);
            output.WriteLine($"{kind} {side} {shape} {share:G3}: {name} box short of the trim by {trimShort:G3}, of the 3D curves by {curvesShort:G3} (cuts {cuts})");
            Assert.True(trimShort <= Rounding, $"The face's {name} box is short of the face by {trimShort:G4}");
            // A loose box is the surface grown by the face's tolerance, and holds a 3D curve off the surface only within the
            // edge's (OCCT's; decision 12505 is the optimal box's)
            double curvesAllowed = name.Contains("loose", StringComparison.Ordinal) ? 1.5 * gap + Rounding : Rounding;
            Assert.True(curvesShort <= curvesAllowed, $"The face's {name} box is short of its edges' 3D curves by {curvesShort:G4}");
        }
        // A face whose pcurves reach out of a rectangle is bounded by its surface over the rectangle they reach, as OCCT
        // bounds every curved face: its corners past the face are OCCT's looseness, not the boundary's
        BoundingBox own = Bounding(new Kerf.Engine.Geometry.Bounds.Computation.SurfaceBounds(surface).BoxOptimal(range.U1, range.U2, range.V1, range.V2, 0));
        BoundingBox reference = BoundingBox.Of([trim.Min, trim.Max, curves.Min, curves.Max, .. kind is Kind.Plane or Kind.Cylinder ? Array.Empty<Point3D>() : [own.Min, own.Max]]);
        double over = Over(optimal, reference), allowed = 2.5 * gap + 1e-9;
        output.WriteLine($"{kind} {side} {shape} {share:G3}: optimal box over the face and its curves by {over:G3}, gap {gap:G3}");
        Assert.True(over <= allowed, $"The face's optimal box is larger than the face and its curves by {over:G4}, past the gap and tolerance {allowed:G4}");
    }
}
