// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Classification;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Library;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;
using Xunit.Abstractions;
using static Kerf.Kernel.ModelingAlgorithms.Tests.FaceBoundaryBoxTests;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 2748: an edge with no pcurve on a face that isn't a plane (a damaged shape's) bounds the face by its 3D curve
/// alone, and the face's range read from its other pcurves fell short of it, so its boxes did, without a word: the loose box
/// by up to 19 on a spline, 2.6 on a sphere, 4.5 on a cone; the optimal box by up to 0.17 (a revolution) and 0.094 (a
/// sphere). Each case is a face over a rectangle of its surface's parameters, one side arched out of it by a share of the
/// span across it, that side's 3D curve the arch's image on the surface; its valid twin keeps the arch's pcurve and is the
/// reference (the surface along every pcurve and over the inside, and the 3D curves), the damaged face has none on that side,
/// or none on any.
/// </summary>
public class MissingPcurveBoxTests(ITestOutputHelper output)
{
    public enum Kind
    {
        Sphere,
        TiltedTorus,
        Cylinder,
        Cone,
        Open,
        Bezier,
        Revolution,
        Extrusion,
        OffsetOpen,
        OffsetSphere,
    }

    // A spline in the xz plane: a revolution's meridian and an extrusion's section
    private static BSplineCurve3D Meridian() =>
        new([new Point3D(4, 0, 0), new Point3D(6, 0, 2), new Point3D(3, 0, 4), new Point3D(5, 0, 7)], [0, 1], [4, 4], 3);

    internal static Surface Make(Kind kind)
    {
        var frame = new CoordinateSystem(new Point3D(1, 2, 3), new Direction3D(0.2, 0.1, 1), new Direction3D(1, 0, -0.2));
        return kind switch
        {
            Kind.Sphere => new SphericalSurface(frame, 5),
            Kind.OffsetSphere => new OffsetSurface(new SphericalSurface(frame, 5), 0.5),
            Kind.TiltedTorus => TiltedTorus(),
            Kind.Cylinder => new CylindricalSurface(frame, 5),
            Kind.Cone => new ConicalSurface(frame, Angle.FromRadians(0.3), 5),
            Kind.Open => KnotOverhangBoxTests.Make(KnotOverhangBoxTests.Kind.Open),
            Kind.Bezier => KnotOverhangBoxTests.Make(KnotOverhangBoxTests.Kind.Bezier),
            Kind.Revolution => new RevolutionSurface(Meridian(), new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))),
            Kind.Extrusion => new ExtrusionSurface(Meridian(), new Direction3D(0.3, 1, 0.2)),
            Kind.OffsetOpen => new OffsetSurface(KnotOverhangBoxTests.Make(KnotOverhangBoxTests.Kind.Open), 0.5),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
    }

    // Inside a spline's knots, so an arch of up to the span stays within them
    internal static (double U1, double U2, double V1, double V2) Rectangle(Kind kind) => kind switch
    {
        Kind.Sphere or Kind.OffsetSphere => (-1, -0.2, -0.5, 0.5),
        Kind.TiltedTorus => (0.2, 2.0, 0.1, 2.0),
        Kind.Cylinder or Kind.Cone => (0.3, 1.5, 0, 6),
        Kind.Open or Kind.OffsetOpen => (0.6, 2.2, 0.6, 2.2),
        Kind.Bezier => (0.25, 0.7, 0.25, 0.7),
        Kind.Revolution => (0.3, 1.5, 0.1, 0.9),
        Kind.Extrusion => (0.1, 0.8, 0, 5),
        _ => throw new ArgumentOutOfRangeException(nameof(kind)),
    };

    /// <summary>
    /// The face over the rectangle, the side given arched out of it by the share of the span across it, its 3D curve the
    /// arch's image (interpolated through 201 points, its tolerance half as much again as its distance from the image). With
    /// <paramref name="damaged"/> that side has no pcurve; with <paramref name="none"/> no side has. With
    /// <paramref name="hole"/>, a square hole about the rectangle's middle, a fifth of it across, its edges' pcurves all
    /// there, is the face's first wire: a classifier OCCT builds stops at the missing pcurve, so it knows the hole alone.
    /// With <paramref name="curveOn"/>, the arch's 3D curve is its image on that surface instead, at a tolerance of 1e-7
    /// (a damaged shape whose 3D curve is off its face).
    /// </summary>
    internal static Face ArchedFace(Surface surface, (double U1, double U2, double V1, double V2) r, Side arched, double share, bool damaged, bool none = false,
                                    bool hole = false, Surface? curveOn = null)
    {
        var builder = new BrepBuilder();
        Point2D[] corners = [new(r.U1, r.V1), new(r.U2, r.V1), new(r.U2, r.V2), new(r.U1, r.V2)];
        Vertex[] vertices = [.. corners.Select(c => TestShapes.Vertex(surface.Value(c.X, c.Y)))];
        Face face = new();
        builder.MakeFace(ref face, surface, 1e-7);
        if (hole)
        {
            double cu = 0.5 * (r.U1 + r.U2), cv = 0.5 * (r.V1 + r.V2), du = 0.1 * (r.U2 - r.U1), dv = 0.1 * (r.V2 - r.V1);
            Point2D[] square = [new(cu - du, cv - dv), new(cu + du, cv - dv), new(cu + du, cv + dv), new(cu - du, cv + dv)];
            Vertex[] corner = [.. square.Select(c => TestShapes.Vertex(surface.Value(c.X, c.Y)))];
            Wire inner = new();
            builder.MakeWire(ref inner);
            (int From, int To, bool AlongU)[] around = [(0, 1, true), (1, 2, false), (3, 2, true), (0, 3, false)];
            for (int k = 0; k < 4; k++)
            {
                var (from, to, alongU) = around[k];
                Point2D a = square[from], b = square[to];
                Curve3D curve = alongU ? surface.VIsoCurve(a.Y) : surface.UIsoCurve(a.X);
                Curve2D line = new LineCurve2D(new Point2D(alongU ? 0 : a.X, alongU ? a.Y : 0), alongU ? new Direction2D(1, 0) : new Direction2D(0, 1));
                Edge edge = TestShapes.Edge(curve, alongU ? a.X : a.Y, alongU ? b.X : b.Y, corner[from], corner[to]);
                builder.UpdateEdge(edge, line, face, 1e-7);
                builder.Add(inner, k < 2 ? edge : edge.Reversed());
            }
            inner.Closed(true);
            builder.Add(face, inner.Reversed());
        }
        Wire wire = new();
        builder.MakeWire(ref wire);
        (int From, int To, bool AlongU, Vector2D Out)[] sides =
        [
            (0, 1, true, new Vector2D(0, -(r.V2 - r.V1))), (1, 2, false, new Vector2D(r.U2 - r.U1, 0)),
            (3, 2, true, new Vector2D(0, r.V2 - r.V1)), (0, 3, false, new Vector2D(-(r.U2 - r.U1), 0)),
        ];
        for (int k = 0; k < 4; k++)
        {
            var (from, to, alongU, outward) = sides[k];
            Point2D a = corners[from], b = corners[to];
            double t1 = alongU ? a.X : a.Y, t2 = alongU ? b.X : b.Y;
            Curve3D curve = alongU ? surface.VIsoCurve(a.Y) : surface.UIsoCurve(a.X);
            Curve2D pcurve = new LineCurve2D(new Point2D(alongU ? 0 : a.X, alongU ? a.Y : 0), alongU ? new Direction2D(1, 0) : new Direction2D(0, 1));
            double tolerance;
            if ((int)arched == k)
            {
                Point2D At(double s, double off) => new(a.X + (b.X - a.X) * s + outward.X * share * off, a.Y + (b.Y - a.Y) * s + outward.Y * share * off);
                pcurve = new BSplineCurve2D([At(0, 0), At(1.0 / 3, 1), At(2.0 / 3, 1), At(1, 0)], [t1, t2], [4, 4], 3);
                const int n = 201;
                var points = new NCollection_Array1<Point3D>(1, n);
                var parameters = new NCollection_Array1<double>(1, n);
                for (int i = 1; i <= n; i++)
                {
                    parameters[i] = t1 + (t2 - t1) * (i - 1) / (n - 1);
                    Point2D q = pcurve.Value(parameters[i]);
                    points[i] = (curveOn ?? surface).Value(q.X, q.Y);
                }
                curve = new Interpolate(3, n, points, parameters).Curve()!;
            }
            // Every side's tolerance half as much again as its 3D curve's distance from its pcurve's image (an offset
            // surface's iso-curves are approximated), but a 3D curve put off the surface on purpose
            double gap = Enumerable.Range(0, 2001).Max(i =>
            {
                double t = t1 + (t2 - t1) * i / 2000;
                Point2D q = pcurve.Value(t);
                return curve.Value(t).DistanceTo(surface.Value(q.X, q.Y));
            });
            tolerance = curveOn is not null && (int)arched == k ? 1e-7 : Math.Max(1e-7, 1.5 * gap);
            Edge edge = TestShapes.Edge(curve, t1, t2, vertices[from], vertices[to]);
            if (none || (damaged && (int)arched == k))
            {
                builder.UpdateEdge(edge, tolerance);
            }
            else
            {
                builder.UpdateEdge(edge, pcurve, face, tolerance);
            }
            builder.UpdateVertex(vertices[from], surface.Value(a.X, a.Y), tolerance);
            builder.UpdateVertex(vertices[to], surface.Value(b.X, b.Y), tolerance);
            builder.Add(wire, k < 2 ? edge : edge.Reversed());
        }
        wire.Closed(true);
        builder.Add(face, wire);
        return TestShapes.Frozen(face);
    }

    // The valid twin's points: the surface along every pcurve and over the inside, and the edges' 3D curves
    private static BoundingBox Truth(Face valid)
    {
        var (trim, curves, _) = Reference(valid);
        return BoundingBox.Of([trim.Minimum, trim.Maximum, curves.Minimum, curves.Maximum]);
    }

    public static TheoryData<Kind, Side, double, bool, bool> Cases()
    {
        var data = new TheoryData<Kind, Side, double, bool, bool>();
        foreach (Kind kind in Enum.GetValues<Kind>())
        {
            foreach (Side side in Enum.GetValues<Side>())
            {
                foreach (double share in new[] { 0.3, 1.0 })
                {
                    data.Add(kind, side, share, false, false);
                }
            }
            // No pcurve on any side; and a hole the classifier reads alone
            data.Add(kind, Side.UHigh, 1.0, true, false);
            data.Add(kind, Side.UHigh, 1.0, false, true);
        }
        return data;
    }

    /// <summary>
    /// The damaged face's optimal and loose boxes, and those of a compound holding it beside a far vertex, hold its valid
    /// twin: the surface over the region the arch bounds, and every 3D curve. None is opened to infinity: a surface bounded by
    /// its edges (a cylinder, a cone, an extrusion) is bounded by its edges' 3D curves, any other by its whole range, which
    /// for these is finite.
    /// </summary>
    [Theory]
    [MemberData(nameof(Cases))]
    public void A_faces_boxes_hold_it_where_an_edge_has_no_pcurve(Kind kind, Side side, double share, bool none, bool hole)
    {
        Surface surface = Make(kind);
        var r = Rectangle(kind);
        Face damaged = ArchedFace(surface, r, side, share, damaged: true, none, hole);
        Face valid = ArchedFace(surface, r, side, share, damaged: false, hole: hole);
        Assert.True(BrepTools.HasUnreadEdge(damaged));
        Assert.False(BrepTools.HasUnreadEdge(valid));
        BoundingBox truth = Truth(valid);
        Kerf.Topology.Shape whole = Compound.Create([damaged, TestShapes.Vertex(new Point3D(100, 100, 100))]);
        foreach (var (name, box) in new[]
                 {
                     ("optimal", damaged.BoundsOrThrow(optimal: true)), ("whole shape's optimal", whole.BoundsOrThrow(optimal: true)),
                     ("loose", damaged.BoundsOrThrow(optimal: false)), ("whole shape's loose", whole.BoundsOrThrow(optimal: false)),
                 })
        {
            double shortBy = Short(box, truth);
            output.WriteLine($"{kind} {side} {share} {(none ? "none" : "one")}{(hole ? " with a hole" : "")}: {name} box short by {shortBy:G3}, size {box.Size}");
            Assert.True(shortBy <= 1e-9, $"The damaged face's {name} box is short of the face by {shortBy:G4}");
            Assert.False(box.IsInfinite, $"The damaged face's {name} box is infinite");
        }
    }

    /// <summary>
    /// The offset size check takes a face's box as proved. A spline face with an edge that has no pcurve may reach the
    /// surface continued past its knots where that edge bounds it (decision 2683), which nothing holds without the pcurve,
    /// so the check refuses it outright, even against a limit outside its own loose box; its valid twin passes such a limit.
    /// Here the arch runs past the knots, where the optimal box of the damaged face was seen 1.9e-7 short of the face.
    /// </summary>
    [Theory]
    [InlineData(Kind.Open)]
    [InlineData(Kind.Bezier)]
    public void The_size_check_refuses_a_spline_face_with_an_edge_that_has_no_pcurve(Kind kind)
    {
        Surface surface = Make(kind);
        surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        Face valid = ArchedFace(surface, (u1, u2, v1, v2), Side.UHigh, 0.1, damaged: false);
        Face damaged = ArchedFace(surface, (u1, u2, v1, v2), Side.UHigh, 0.1, damaged: true);
        BoundingBox validLimit = valid.BoundsOrThrow(optimal: false).Enlarged(1e-6), damagedLimit = damaged.BoundsOrThrow(optimal: false).Enlarged(1e-6);
        Assert.True(ProvedBoxes.Within(ProvedBoxes.Enclosing(valid, validLimit), validLimit), "The valid face is refused");
        Assert.False(ProvedBoxes.Within(ProvedBoxes.Enclosing(damaged, damagedLimit), damagedLimit), "The damaged face passed the size check");
    }

    /// <summary>The ray proof's patches are refused for a face with an edge that has no pcurve, and given for its twin.</summary>
    [Fact]
    public void The_ray_proof_refuses_a_face_with_an_edge_that_has_no_pcurve()
    {
        Surface surface = Make(Kind.Open);
        var r = Rectangle(Kind.Open);
        Assert.NotNull(SplinePatches.Of(ArchedFace(surface, r, Side.VLow, 0.3, damaged: false)));
        Assert.Null(SplinePatches.Of(ArchedFace(surface, r, Side.VLow, 0.3, damaged: true)));
    }

    // The review's spline (decision 2748): degree 2 by 2, polynomial, on [0, 1]², its poles (0.5 i, 0.5 j, g_i h_j), g the
    // Bernstein form of 1 − 10 (u − 1.15)², whose peak lies past the knots, h's poles (0.9, 1, 0.9): its greatest z is 0.95,
    // at (1.15, 0.5), on the surface continued
    internal static BSplineSurface PeakPastTheKnots()
    {
        double G(double u) => 1 - 10 * (u - 1.15) * (u - 1.15);
        double[] g = [G(0), G(0) + 0.5 * 20 * 1.15, G(1)], h = [0.9, 1, 0.9];
        var poles = new Point3D[9];
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                poles[i * 3 + j] = new Point3D(0.5 * i, 0.5 * j, g[i] * h[j]);
            }
        }
        return new BSplineSurface(new Grid<Point3D>(poles, 3, 3), [0, 1], [0, 1], [3, 3], [3, 3], 2, 2);
    }

    /// <summary>
    /// The review's case: a spline face whose unread arch reaches past the knots, where the surface continued peaks (z 0.95
    /// at (1.15, 0.5)); with the face's range from its other pcurves and the knots both boxes stopped at 0.9258. The unread
    /// edge projected on the continued surface gives its reach, so both boxes hold the face; the size check still refuses it.
    /// </summary>
    [Fact]
    public void A_spline_faces_boxes_hold_it_where_its_unread_edge_reaches_past_the_knots()
    {
        Surface surface = PeakPastTheKnots();
        Face valid = ArchedFace(surface, (0, 1, 0, 1), Side.UHigh, 0.4, damaged: false);
        Face damaged = ArchedFace(surface, (0, 1, 0, 1), Side.UHigh, 0.4, damaged: true);
        BoundingBox truth = Truth(valid);
        Assert.True(truth.Maximum.Z >= 0.9499, $"The reference misses the peak: {truth.Maximum.Z}");
        foreach (var (name, box) in new[] { ("optimal", damaged.BoundsOrThrow(optimal: true)), ("loose", damaged.BoundsOrThrow(optimal: false)) })
        {
            output.WriteLine($"{name}: max z {box.Maximum.Z:R}, short by {Short(box, truth):G3}");
            Assert.True(Short(box, truth) <= 1e-9, $"The damaged face's {name} box is short of it by {Short(box, truth):G4}");
            Assert.False(box.IsInfinite, $"The damaged face's {name} box is infinite");
        }
        BoundingBox limit = damaged.BoundsOrThrow(optimal: false).Enlarged(1e-6);
        Assert.False(ProvedBoxes.Within(ProvedBoxes.Enclosing(damaged, limit), limit), "The damaged face passed the size check");
    }

    /// <summary>
    /// Where an unread edge's 3D curve doesn't lie on the continued spline within its tolerance (here 0.1 off, at 1e-7), its
    /// projection doesn't verify and the face's reach is unknown: both boxes are the whole space.
    /// </summary>
    [Fact]
    public void A_spline_faces_boxes_are_whole_where_its_unread_edge_does_not_project()
    {
        Surface surface = Make(Kind.Open);
        Face damaged = ArchedFace(surface, Rectangle(Kind.Open), Side.UHigh, 0.3, damaged: true, curveOn: new OffsetSurface(surface, 0.1));
        Assert.True(damaged.BoundsOrThrow(optimal: false).IsInfinite, "The loose box is finite");
        // The public box of a shape no finite box holds is a failure saying so (decision 60006)
        Assert.Equal(MeasurementDiagnostics.BoxUnknown, damaged.Bounds(optimal: false).Error!.Code);
        Assert.True(damaged.BoundsOrThrow(optimal: true).IsInfinite, "The optimal box is finite");
        // The public box of a shape no finite box holds is a failure saying so (decision 60006)
        Assert.Equal(MeasurementDiagnostics.BoxUnknown, damaged.Bounds(optimal: true).Error!.Code);
    }

    // The review's trimmed surfaces: a sphere of radius 5 trimmed to u in [0, 1], v in [-0.5, 0.5], and a revolution about z
    // of a circle of radius 3 centred 10 out, trimmed to [0.3, 1]; each evaluated on past its trim, as a face may run
    internal static Surface Trimmed(bool revolution) => revolution
        ? new RevolutionSurface(new TrimmedCurve3D(new CircleCurve3D(new Frame3D(new Point3D(10, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 3), 0.3, 1),
                                new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)))
        : new TrimmedSurface(new SphericalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5), 0, 1, -0.5, 0.5);

    /// <summary>
    /// A trimmed surface's range is its trim, but it runs on past it into its basis, as a face's arch may (the trimmed sphere's
    /// to u = 1.7, holding y = 5, where the boxes stopped at 4.9624; the revolution's back below its meridian's trim to
    /// v = -0.27, holding x = 13 at (0, 0) inside it, not on the arch): the boxes take the basis's whole range, and the size
    /// check, which accepts a face it can't read only by kind, refuses both, and an offset of the sphere.
    /// </summary>
    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    public void A_trimmed_surfaces_face_is_bounded_past_its_trim(bool revolution, bool offset)
    {
        Surface surface = Trimmed(revolution);
        if (offset)
        {
            surface = new OffsetSurface(surface, 0.5);
        }
        var r = revolution ? (-0.4, 0.4, 0.35, 0.9) : (0.2, 0.8, -0.4, 0.4);
        Side side = revolution ? Side.VLow : Side.UHigh;
        double share = revolution ? 1.5 : 2.0;
        BoundingBox truth = Truth(ArchedFace(surface, r, side, share, damaged: false));
        Face damaged = ArchedFace(surface, r, side, share, damaged: true);
        foreach (var (name, box) in new[] { ("optimal", damaged.BoundsOrThrow(optimal: true)), ("loose", damaged.BoundsOrThrow(optimal: false)) })
        {
            output.WriteLine($"{name}: short by {Short(box, truth):G3}");
            Assert.True(Short(box, truth) <= 1e-9, $"The damaged face's {name} box is short of it by {Short(box, truth):G4}");
        }
        BoundingBox limit = damaged.BoundsOrThrow(optimal: false).Enlarged(1e-6);
        Assert.False(ProvedBoxes.Within(ProvedBoxes.Enclosing(damaged, limit), limit), "The damaged face passed the size check");
    }

    /// <summary>
    /// The review's third case: a revolution about z of a degree-2 spline meridian on [0, 1] (poles (6.775, 0, 0),
    /// (18.275, 0, 2), (19.775, 0, 4), so x = 20 − 10 (v − 1.15)², greatest past the knots) trimmed to [0.1, 0.9]. Its face's
    /// arch runs past the meridian's knots, where x reaches 20; the continuation was looked for through a trimmed surface and
    /// an offset but not through a swept surface's trimmed curve, so the range stopped at the knots and both boxes at 19.8195.
    /// The one reading beneath every trim (BrepTools.Beneath) finds the meridian continued, so the arch is projected; the
    /// size check refuses the face.
    /// </summary>
    [Fact]
    public void A_revolution_of_a_trimmed_spline_meridian_is_bounded_where_it_continues()
    {
        var meridian = new BSplineCurve3D([new Point3D(6.775, 0, 0), new Point3D(18.275, 0, 2), new Point3D(19.775, 0, 4)], [0, 1], [3, 3], 2);
        Surface surface = new RevolutionSurface(new TrimmedCurve3D(meridian, 0.1, 0.9), new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        var r = (-0.3, 0.3, 0.2, 0.8);
        BoundingBox truth = Truth(ArchedFace(surface, r, Side.VHigh, 1.1, damaged: false));
        Assert.True(truth.Maximum.X >= 19.9999, $"The reference misses the peak: {truth.Maximum.X}");
        Face damaged = ArchedFace(surface, r, Side.VHigh, 1.1, damaged: true);
        foreach (var (name, box) in new[] { ("optimal", damaged.BoundsOrThrow(optimal: true)), ("loose", damaged.BoundsOrThrow(optimal: false)) })
        {
            output.WriteLine($"{name}: max x {box.Maximum.X:R}, short by {Short(box, truth):G3}");
            Assert.True(Short(box, truth) <= 1e-9, $"The damaged face's {name} box is short of it by {Short(box, truth):G4}");
            Assert.False(box.IsInfinite, $"The damaged face's {name} box is infinite");
        }
        BoundingBox limit = damaged.BoundsOrThrow(optimal: false).Enlarged(1e-6);
        Assert.False(ProvedBoxes.Within(ProvedBoxes.Enclosing(damaged, limit), limit), "The damaged face passed the size check");
    }

    // The review's meridian of round 3: degree 2 on [0, 1], x = 20 − 10 (v − 1.15)², greatest past its knots
    private static BSplineCurve3D PeakedMeridian() =>
        new([new Point3D(6.775, 0, 0), new Point3D(18.275, 0, 2), new Point3D(19.775, 0, 4)], [0, 1], [3, 3], 2);

    private static Surface Turned(Curve3D meridian) => new RevolutionSurface(meridian, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));

    /// <summary>
    /// The review's fourth case: the same meridian offset by 0.5 in its plane (an offset curve, plain or trimmed), and a
    /// nesting of trims and offsets three deep, turned about z. The face's arch runs past the knots, where the offset reaches
    /// x = 19.5; a list of the kinds that continue didn't know an offset curve, and the optimal box stopped at 19.3857. A
    /// sweep of anything but an analytic curve is now taken to continue, so the arch is projected.
    /// </summary>
    [Theory]
    [InlineData("offset")]
    [InlineData("trimmed offset")]
    [InlineData("nested")]
    public void A_revolution_of_a_wrapped_spline_meridian_is_bounded_where_it_continues(string wrapping)
    {
        var direction = new Direction3D(0, 1, 0);
        Curve3D meridian = wrapping switch
        {
            "offset" => new OffsetCurve3D(PeakedMeridian(), 0.5, direction),
            "trimmed offset" => new TrimmedCurve3D(new OffsetCurve3D(PeakedMeridian(), 0.5, direction), 0.1, 0.9),
            _ => new TrimmedCurve3D(new OffsetCurve3D(new TrimmedCurve3D(new OffsetCurve3D(PeakedMeridian(), 0.25, direction), 0.05, 0.95), 0.25, direction), 0.1, 0.9),
        };
        Surface surface = Turned(meridian);
        var r = (-0.3, 0.3, 0.2, 0.8);
        BoundingBox truth = Truth(ArchedFace(surface, r, Side.VHigh, 1.1, damaged: false));
        Assert.True(truth.Maximum.X >= 19.4999, $"The reference misses the peak: {truth.Maximum.X}");
        Face damaged = ArchedFace(surface, r, Side.VHigh, 1.1, damaged: true);
        foreach (var (name, box) in new[] { ("optimal", damaged.BoundsOrThrow(optimal: true)), ("loose", damaged.BoundsOrThrow(optimal: false)) })
        {
            output.WriteLine($"{wrapping} {name}: max x {box.Maximum.X:R}, short by {Short(box, truth):G3}");
            Assert.True(Short(box, truth) <= 1e-9, $"The damaged face's {name} box is short of it by {Short(box, truth):G4}");
            Assert.False(box.IsInfinite, $"The damaged face's {name} box is infinite");
        }
    }

    /// <summary>
    /// Which kinds are taken not to reach past their range is a list (BrepTools.Beneath); any other is projected. Shown by an
    /// arch whose 3D curve is off the surface (0.1, at a tolerance of 1e-7), which no projection verifies: on a kind not on
    /// the list (a turned offset spline) both boxes are the whole space; on one on it (a sphere, whose whole range holds any
    /// face of it) they are finite and hold that curve.
    /// </summary>
    [Fact]
    public void A_kind_not_listed_as_bounded_by_its_range_is_projected()
    {
        Surface unlisted = Turned(new OffsetCurve3D(PeakedMeridian(), 0.5, new Direction3D(0, 1, 0)));
        Face off = ArchedFace(unlisted, (-0.3, 0.3, 0.2, 0.8), Side.VHigh, 0.3, damaged: true, curveOn: new OffsetSurface(unlisted, 0.1));
        Assert.True(off.BoundsOrThrow(optimal: false).IsInfinite, "The unlisted kind's loose box is finite: its edge wasn't projected");
        // The public box of a shape no finite box holds is a failure saying so (decision 60006)
        Assert.Equal(MeasurementDiagnostics.BoxUnknown, off.Bounds(optimal: false).Error!.Code);
        Assert.True(off.BoundsOrThrow(optimal: true).IsInfinite, "The unlisted kind's optimal box is finite: its edge wasn't projected");
        // The public box of a shape no finite box holds is a failure saying so (decision 60006)
        Assert.Equal(MeasurementDiagnostics.BoxUnknown, off.Bounds(optimal: true).Error!.Code);
        Surface sphere = Make(Kind.Sphere);
        Face listed = ArchedFace(sphere, Rectangle(Kind.Sphere), Side.UHigh, 0.3, damaged: true, curveOn: new OffsetSurface(sphere, 0.1));
        var (_, curves, _) = Reference(ArchedFace(sphere, Rectangle(Kind.Sphere), Side.UHigh, 0.3, damaged: false, curveOn: new OffsetSurface(sphere, 0.1)));
        foreach (BoundingBox box in new[] { listed.BoundsOrThrow(optimal: false), listed.BoundsOrThrow(optimal: true) })
        {
            Assert.False(box.IsInfinite, "The sphere's box is infinite");
            Assert.True(Short(box, curves) <= 1e-9, "The sphere's box is short of its 3D curves");
        }
    }

    /// <summary>
    /// A valid face whose pcurves overshoot its surface's trimmed meridian, as STEP files' often do: the revolution of a circle
    /// trimmed to [0.3, 1], its face out to v = 0.25. A revolution's box clamped its range to the trim, as OCCT's does, and
    /// fell short of the face there; it now boxes the curve beneath the trim (decision 2748).
    /// </summary>
    [Fact]
    public void A_valid_face_past_its_meridians_trim_is_bounded_there()
    {
        Surface surface = Trimmed(revolution: true);
        Face valid = ArchedFace(surface, (-0.4, 0.4, 0.25, 0.9), Side.VLow, 0, damaged: false);
        Assert.False(BrepTools.HasUnreadEdge(valid));
        BoundingBox truth = Truth(valid);
        foreach (var (name, box) in new[] { ("optimal", valid.BoundsOrThrow(optimal: true)), ("loose", valid.BoundsOrThrow(optimal: false)) })
        {
            output.WriteLine($"{name}: short by {Short(box, truth):G3}");
            Assert.True(Short(box, truth) <= 1e-9, $"The valid face's {name} box is short of it by {Short(box, truth):G4}");
        }
    }

    /// <summary>
    /// An unbounded surface the edges don't bound (a parabola turned about an axis): the damaged face's boxes are the
    /// surface's whole range, open along the parabola, never finite and short, never NaN.
    /// </summary>
    [Fact]
    public void An_unbounded_surfaces_face_is_bounded_by_an_open_box()
    {
        var parabola = new ParabolaCurve3D(new Frame3D(new Point3D(3, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 1);
        Surface surface = new RevolutionSurface(parabola, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        Face damaged = ArchedFace(surface, (0.3, 1.5, -1, 1), Side.UHigh, 1.0, damaged: true);
        BoundingBox truth = Truth(ArchedFace(surface, (0.3, 1.5, -1, 1), Side.UHigh, 1.0, damaged: false));
        foreach (var (name, box) in new[] { ("optimal", damaged.BoundsOrThrow(optimal: true)), ("loose", damaged.BoundsOrThrow(optimal: false)) })
        {
            output.WriteLine($"{name}: {box}");
            Assert.False(double.IsNaN(box.Minimum.X + box.Minimum.Y + box.Minimum.Z + box.Maximum.X + box.Maximum.Y + box.Maximum.Z), $"The {name} box has NaN");
            Assert.True(box.IsInfinite, $"The {name} box is finite");
            Assert.True(Short(box, truth) <= 1e-9, $"The {name} box is short by {Short(box, truth):G4}");
        }
    }

    /// <summary>
    /// A damaged shape's 3D curves are trusted to lie within their tolerance of the face's true boundary (decision 2748), as
    /// the boxes read them everywhere: a cylinder face (radius 10) whose arch's 3D curve is drawn at radius 9 with a tolerance
    /// of 1e-7 has boxes that hold that curve and fall short of the face its pcurve would bound. This pins that trust, so a
    /// change to it is seen.
    /// </summary>
    [Fact]
    public void A_damaged_faces_3D_curves_are_trusted_to_lie_within_their_tolerance_of_it()
    {
        var frame = new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        Surface surface = new CylindricalSurface(frame, 10);
        var r = (0.3, 1.5, 0.0, 6.0);
        BoundingBox face = Truth(ArchedFace(surface, r, Side.UHigh, 1.0, damaged: false));
        Face damaged = ArchedFace(surface, r, Side.UHigh, 1.0, damaged: true, curveOn: new CylindricalSurface(frame, 9));
        var (_, curves, _) = Reference(ArchedFace(surface, r, Side.UHigh, 1.0, damaged: false, curveOn: new CylindricalSurface(frame, 9)));
        foreach (var (name, box) in new[] { ("optimal", damaged.BoundsOrThrow(optimal: true)), ("loose", damaged.BoundsOrThrow(optimal: false)) })
        {
            output.WriteLine($"{name}: short of the face by {Short(box, face):G3}, of the 3D curves by {Short(box, curves):G3}");
            Assert.True(Short(box, curves) <= 1e-9, $"The {name} box is short of the 3D curves");
            Assert.True(Short(box, face) > 0.5, $"The {name} box holds the face its 3D curve is off: the trust has changed");
        }
    }

    /// <summary>
    /// A seam stored with one pcurve where it needs two (met both ways round on a closed surface, not closed on it) is an edge
    /// the face can't read; with its two it is read. The band starts at u = 0, 1 or √2, its seam there (a seam is at an end
    /// of the period-wide span the face's pcurves reach, wherever it starts); its circles are whole, or cut into 20 arcs.
    /// Decision 2977: the arcs' pcurves may carry STEP's noise, the last ending 1e-7 short of the period or past it (by 1e-7
    /// or 1e-4), and the seam's own pcurve 1e-7 off an iso-line; the seam was missed by OCCT's exact test of the span against
    /// the period (to 1e-9 of it), so a face with one pcurve on its seam was read. The noise is found as far as the edges'
    /// tolerance admits it, and here it does: a file whose edges claim less than their noise is read as a slit, a limit the
    /// decision states.
    /// </summary>
    [Theory]
    [InlineData(1, 0.0, 0.0)]
    [InlineData(20, 0.0, 0.0)]
    [InlineData(1, 1.0, 0.0)]
    [InlineData(20, 1.0, 0.0)]
    [InlineData(1, 1.4142135623730951, 0.0)]
    [InlineData(20, 1.4142135623730951, 0.0)]
    [InlineData(20, 0.0, -1e-7)]
    [InlineData(20, 1.0, -1e-7)]
    [InlineData(20, 0.0, 1e-7)]
    [InlineData(20, 1.4142135623730951, 1e-7)]
    [InlineData(20, 0.0, 1e-4)]
    [InlineData(1, 1.0, 1e-4)]
    public void A_seam_with_one_pcurve_is_an_edge_that_cant_be_read(int pieces, double start, double noise)
    {
        Face Band(bool two)
        {
            var cylinder = new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5);
            var builder = new BrepBuilder();
            // The noise is within the edges' tolerance, as a file's is
            double tol = noise == 0 ? 1e-7 : 1e-6 + 10 * 5 * Math.Abs(noise);
            Face face = new();
            builder.MakeFace(ref face, cylinder, 1e-7);
            // The last arc's end carries the noise
            double U(int k) => start + 2 * Math.PI * k / pieces + (k == pieces ? noise : 0);
            Vertex[] low = [.. Enumerable.Range(0, pieces).Select(k => TestShapes.Vertex(cylinder.Value(U(k), 0)))];
            Vertex[] high = [.. Enumerable.Range(0, pieces).Select(k => TestShapes.Vertex(cylinder.Value(U(k), 6)))];
            Edge[] Circle(double v, Vertex[] at) => [.. Enumerable.Range(0, pieces).Select(k =>
            {
                Edge arc = TestShapes.Edge(cylinder.VIsoCurve(v), U(k), U(k + 1), at[k], at[(k + 1) % pieces]);
                builder.UpdateEdge(arc, new LineCurve2D(new Point2D(0, v), new Direction2D(1, 0)), face, tol);
                return arc;
            })];
            Edge[] bottom = Circle(0, low), top = Circle(6, high);
            Edge seam = TestShapes.Edge(cylinder.UIsoCurve(start), 0, 6, low[0], high[0]);
            // With noise, the seam's pcurve leans by 1e-7 over its length: an iso-line only to that noise
            Direction2D up = noise == 0 ? new Direction2D(0, 1) : new Direction2D(1e-7 / 6, 1);
            Curve2D right = new LineCurve2D(new Point2D(start + 2 * Math.PI, 0), up), left = new LineCurve2D(new Point2D(start, 0), up);
            if (two)
            {
                builder.UpdateEdge(seam, right, left, face, tol);
            }
            else
            {
                builder.UpdateEdge(seam, left, face, tol);
            }
            Wire wire = new();
            builder.MakeWire(ref wire);
            foreach (Edge arc in bottom)
            {
                builder.Add(wire, arc);
            }
            builder.Add(wire, seam);
            foreach (Edge arc in top.Reverse())
            {
                builder.Add(wire, arc.Reversed());
            }
            builder.Add(wire, seam.Reversed());
            wire.Closed(true);
            builder.Add(face, wire);
            return TestShapes.Frozen(face);
        }
        Assert.True(BrepTools.HasUnreadEdge(Band(two: false)));
        Assert.False(BrepTools.HasUnreadEdge(Band(two: true)));
    }

    /// <summary>
    /// A slit (an edge met both ways round with its one pcurve, away from the period's bound) is valid, and is read: a cylinder
    /// face over u in [0.5, 2.5] cut by a slit along u = 1.5 from its bottom halfway up; and one reaching further than a period,
    /// over u in [0, 2π + 1], cut by a slit along u = 0.5, which lies within a period of the span's end but whose span isn't a
    /// period, so it has no seam there (decision 2977's one seam tolerance).
    /// </summary>
    [Theory]
    [InlineData(0.5, 1.5, 2.5)]
    [InlineData(0.0, 0.5, 2 * Math.PI + 1)]
    public void A_slit_is_read(double from, double at, double to)
    {
        var cylinder = new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5);
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, cylinder, 1e-7);
        Vertex V(double u, double v) => TestShapes.Vertex(cylinder.Value(u, v));
        Vertex a = V(from, 0), m = V(at, 0), b = V(to, 0), c = V(to, 6), d = V(from, 6), tip = V(at, 3);
        Edge Along(double v, double u1, double u2, Vertex start, Vertex end)
        {
            Edge e = TestShapes.Edge(cylinder.VIsoCurve(v), u1, u2, start, end);
            builder.UpdateEdge(e, new LineCurve2D(new Point2D(0, v), new Direction2D(1, 0)), face, 1e-7);
            return e;
        }
        Edge Up(double u, double v1, double v2, Vertex start, Vertex end)
        {
            Edge e = TestShapes.Edge(cylinder.UIsoCurve(u), v1, v2, start, end);
            builder.UpdateEdge(e, new LineCurve2D(new Point2D(u, 0), new Direction2D(0, 1)), face, 1e-7);
            return e;
        }
        Edge left = Along(0, from, at, a, m), right = Along(0, at, to, m, b), side = Up(to, 0, 6, b, c), top = Along(6, from, to, d, c);
        Edge back = Up(from, 0, 6, a, d), slit = Up(at, 0, 3, m, tip);
        Wire wire = new();
        builder.MakeWire(ref wire);
        foreach (Edge e in new[] { left, slit, slit.Reversed(), right, side, top.Reversed(), back.Reversed() })
        {
            builder.Add(wire, e);
        }
        wire.Closed(true);
        builder.Add(face, wire);
        Assert.False(BrepTools.HasUnreadEdge(TestShapes.Frozen(face)));
    }

    /// <summary>
    /// The helicoids' least-distance proof over a cylinder face coaxial with a screw is refused for a face with an edge
    /// that has no pcurve, and given for its twin.
    /// </summary>
    [Fact]
    public void The_helicoid_proof_refuses_a_face_with_an_edge_that_has_no_pcurve()
    {
        var cylinder = new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5);
        var screw = new Kerf.Engine.Measurement.Distance.Helicoids.Screw(new Point3D(0, 0, 0), new Vector3D(0, 0, 1), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0), 0.2);
        var r = Rectangle(Kind.Cylinder);
        Assert.NotNull(Kerf.Engine.Measurement.Distance.Helicoids.CylinderOf(ArchedFace(cylinder, r, Side.VHigh, 0.3, damaged: false), screw));
        Assert.Null(Kerf.Engine.Measurement.Distance.Helicoids.CylinderOf(ArchedFace(cylinder, r, Side.VHigh, 0.3, damaged: true), screw));
    }

    /// <summary>
    /// A face bounded by its edges (<c>Bounds.EdgesBound</c>, OCCT's <c>CanUseEdges</c> made exact, decision 2977) is so
    /// bounded because its surface is ruled by straight lines along one of its parameters: a coordinate is then monotone along
    /// each ruling (affine in the position along it, its parameter's map to that position monotone, a rational ruled
    /// spline's too), so its extreme over any region lies on the region's boundary, which the edges are. Every kind of
    /// surface is tried, cones and a turned line across their apex among them, and wherever the predicate takes one (for any
    /// face of it), its points three apart along one direction must be in line everywhere: so a kind taken without being
    /// ruled fails here. Offsets of those are tried too: an offset cone, a turned line meeting its axis, is taken only for a
    /// face proved off its apex (decision 2977), so not here, where no face is given; an offset of a turned line meeting its axis is two pieces moved opposite ways across the apex, breaking its
    /// rulings, and an offset of a turned skew line (a hyperboloid) isn't ruled at all: neither is taken, and each is shown
    /// not ruled. An offset of an extrusion whose section has a cusp or runs along the extrusion is torn across its rulings,
    /// each still a whole line: it is taken, and shown ruled and torn.
    /// </summary>
    [Fact]
    public void Every_surface_bounded_by_its_edges_is_ruled()
    {
        var frame = new CoordinateSystem(new Point3D(1, 2, 3), new Direction3D(0.2, 0.1, 1), new Direction3D(1, 0, -0.2));
        var slanted = new LineCurve3D(new Axis3D(new Point3D(4, 0, 0), new Direction3D(0.3, 0, 1)));
        // Their apexes within the sampled range of v, [-3, 3]: at v = -1.69 and -1.74
        var sharp = new ConicalSurface(frame, Angle.FromRadians(0.3), 0.5);
        var crossing = new RevolutionSurface(new LineCurve3D(new Axis3D(new Point3D(0.5, 0, 0), new Direction3D(0.3, 0, 1))),
                                             new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        BSplineSurface ruled = new(new Grid<Point3D>(new Point3D[] { new(0, 0, 0), new(0, 4, 1), new(2, 0, 3), new(2, 5, 0), new(5, 1, 1), new(4, 4, 4) }, 3, 2),
                                   [0, 1], [0, 1], [3, 3], [2, 2], 2, 1,
                                   weights: new Grid<double>(new double[] { 1, 2, 0.5, 1, 3, 0.7 }, 3, 2));
        BezierSurface ruledBezier = new(new Grid<Point3D>(new Point3D[] { new(0, 0, 0), new(0, 4, 1), new(2, 0, 3), new(2, 5, 0) }, 2, 2));
        Surface[] surfaces =
        [
            new PlaneSurface(frame), new CylindricalSurface(frame, 5), new ConicalSurface(frame, Angle.FromRadians(0.3), 5), new SphericalSurface(frame, 5),
            TiltedTorus(), Make(Kind.Open), Make(Kind.Bezier), ruled, ruledBezier, Make(Kind.Revolution), Make(Kind.Extrusion),
            new RevolutionSurface(slanted, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))),
            new OffsetSurface(new CylindricalSurface(frame, 5), 0.5), new OffsetSurface(new ConicalSurface(frame, Angle.FromRadians(0.3), 5), 0.5),
            new OffsetSurface(Make(Kind.Extrusion), 0.5), Make(Kind.OffsetOpen), new OffsetSurface(ruled, 0.5), sharp, crossing,
            new OffsetSurface(sharp, 0.2), new OffsetSurface(crossing, 0.2),
            new OffsetSurface(new RevolutionSurface(new LineCurve3D(new Axis3D(new Point3D(4, 0, 0), new Direction3D(0, 0, 1))),
                                                    new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 0.2),
        ];
        // Offsets the predicate must not take: a turned line's across the axis, torn along its rulings at the apex; a cone's
        // reversed, which is evaluated by its normal (its equivalent cone's representation dropped, as OCCT drops it) and so
        // torn at the apex the same way (as made, it is evaluated as that cone, ruled through the apex, and is above); and a
        // turned skew line's (a hyperboloid's): none ruled (shown below)
        Surface[] unruled =
        [
            new OffsetSurface(crossing, 0.2), new OffsetSurface(sharp, 0.2).UReversed(),
            new OffsetSurface(new RevolutionSurface(new LineCurve3D(new Axis3D(new Point3D(4, 0, 0), new Direction3D(0.3, 1, 1))),
                                                    new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 0.5),
        ];
        // Offsets of extrusions torn across their rulings (a section with a cusp at u = 1/2, a circle in the extrusion's plane
        // whose tangent runs along it at u = π/2): taken, as each ruling stays a whole line (shown below), though the surface
        // jumps across the tear
        (Surface Surface, double TornAt)[] torn =
        [
            (new OffsetSurface(new ExtrusionSurface(new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(1, 0, 1), new Point3D(0, 0, 1), new Point3D(1, 0, 0)]),
                                                    new Direction3D(0, 1, 0)), 0.1), 0.5),
            (new OffsetSurface(new ExtrusionSurface(new CircleCurve3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 2),
                                                    new Direction3D(1, 0, 0)), 0.1), Math.PI / 2),
        ];
        var kinds = new HashSet<SurfaceKind>();
        int bounded = 0;
        foreach (Surface surface in surfaces)
        {
            var adaptor = new SurfaceAdaptor(surface);
            kinds.Add(adaptor.GetType());
            if (!Kerf.Engine.Measurement.Bounds.EdgesBound(surface))
            {
                continue;
            }
            bounded++;
            Assert.True(InLine(surface, true) || InLine(surface, false), $"{surface.GetType().Name} ({adaptor.GetType()}) is bounded by its edges but isn't ruled by straight lines along either parameter");
        }
        foreach (Surface surface in unruled)
        {
            Assert.False(Kerf.Engine.Measurement.Bounds.EdgesBound(surface), $"{surface.GetType().Name} was taken as bounded by its edges");
            Assert.False(InLine(surface, true) || InLine(surface, false), $"{surface.GetType().Name}, not taken, is ruled after all");
        }
        foreach (var (surface, tornAt) in torn)
        {
            Assert.True(Kerf.Engine.Measurement.Bounds.EdgesBound(surface), "An offset extrusion torn across its rulings wasn't taken");
            Assert.True(InLine(surface, false), "An offset extrusion's rulings aren't straight");
            double jump = surface.Value(tornAt - 1e-6, 0).DistanceTo(surface.Value(tornAt + 1e-6, 0));
            Assert.True(jump > 0.1, $"The offset extrusion isn't torn at u = {tornAt}: {jump}");
        }
        output.WriteLine($"{bounded} of {surfaces.Length} surfaces bounded by their edges, all ruled; {unruled.Length} offsets not taken, none ruled; {torn.Length} torn ones taken");
        Assert.Equal(Enum.GetValues<SurfaceKind>().Length - 1, kinds.Count(k => k != SurfaceKind.OtherSurface));
    }

    // Whether the surface's points three apart along one direction are in line, at 64 random places over its range clipped
    // to [-3, 3] (a point where the surface can't be evaluated, an offset's apex, is passed over)
    private static bool InLine(Surface surface, bool alongU)
    {
        surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        (u1, u2) = (Math.Max(u1, -3), Math.Min(u2, 3));
        (v1, v2) = (Math.Max(v1, -3), Math.Min(v2, 3));
        var rng = new Random(12602);
        for (int i = 0; i < 64; i++)
        {
            double u = u1 + (u2 - u1) * rng.NextDouble(), v = v1 + (v2 - v1) * rng.NextDouble();
            double h = 0.25 * (alongU ? u2 - u1 : v2 - v1) * rng.NextDouble();
            double a = Math.Max(alongU ? u1 : v1, (alongU ? u : v) - h), c = Math.Min(alongU ? u2 : v2, (alongU ? u : v) + h);
            Point3D pa, pb, pc;
            try
            {
                pa = alongU ? surface.Value(a, v) : surface.Value(u, a);
                pb = surface.Value(u, v);
                pc = alongU ? surface.Value(c, v) : surface.Value(u, c);
            }
            catch (InvalidOperationException)
            {
                continue;
            }
            Vector3D ab = new(pa, pb), ac = new(pa, pc);
            if (ab.Cross(ac).Magnitude > 1e-9 * Math.Max(1e-300, ab.Magnitude * ac.Magnitude) + 1e-12)
            {
                return false;
            }
        }
        return true;
    }
}
