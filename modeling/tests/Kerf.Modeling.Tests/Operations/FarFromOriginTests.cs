// Lane SCL (0.13.0): operations that failed, or lost accuracy, only because the part was far from the origin (lane MEA's
// measurements, offline/mea-report.md). Each case is built near the origin and moved (the geometry itself, not a
// placement) by (o, o/2, o/3) for o of 1e3, 1e6 and 1e8, and its result must agree with the origin's moved, within the
// operation's tolerance, or refuse loudly naming the numeric floor (50 times the double precision of the largest
// coordinate: 1.1e-6 at 1e8). Decisions 97901 (quadrics in a local system), 97902 (the section's measure floored at the
// coordinates' rounding), 97903 (fillets and sweeps worked near the origin) and 97904 (a sweep's grown tolerance said).
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Offsets;
using Kerf.Healing;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class FarFromOriginTests
{
    private static readonly Direction3D Z = new(0, 0, 1), X = new(1, 0, 0);

    public static TheoryData<double> Offsets => [0, 1e3, 1e6, 1e8];

    private static Transform3D Move(double o) => Transform3D.Translation(new Vector3D(o, 0.5 * o, o / 3));

    private static Point3D M(double o, double x, double y, double z) => new(x + o, y + 0.5 * o, z + o / 3);

    private static double Floor(double o) => 50 * 2.220446049250313e-16 * Math.Max(1, o + 20);

    // A sphere of radius 5 united with a cylinder of radius 2 and length 20, 2 off its centre: two B-spline seams where
    // they meet (MEA's fillet and hollow body), built at the origin and moved
    private static Shape Body(double o)
    {
        Part body = new Sphere(5) + new Cylinder(2, 20, placement: Placement.Translation(2, 0, 0));
        return o == 0 ? body.Shape : body.Shape.Transformed(Move(o), copyGeometry: true).Value.Shape;
    }

    private static double Volume(Shape s) => s.SubShapes<Solid>().Sum(v => v.IntegrateVolume().Value);

    [Theory]
    [MemberData(nameof(Offsets))]
    public void HollowFarAwayIsTheOriginsMoved(double o)
    {
        // Was offset.face-left-out at 3e6 and 1e8: the wall check's rays met the sphere through global quadric coefficients
        var solid = Body(o).SubShapes<Solid>().First();
        var top = solid.SubShapes<Face>().Where(f => f.TryGetSurface(out var s) && s is PlaneSurface).OrderByDescending(f => f.Center().Z).First();
        var made = solid.Hollow([top], -0.5, options: null, cancellationToken: default);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Shape.AsShape().Validate().IsValid);
        // 200.709463 at the origin (lane MEA); the integration's own accuracy is about 1e-9 of it
        Assert.Equal(200.7094633, made.Value.Shape.IntegrateVolume().Value, 1e-6);
    }

    [Theory]
    [MemberData(nameof(Offsets))]
    public void FilletFarAwayIsTheOriginsMoved(double o)
    {
        // Was fillet.failed on every edge at 1e8, at every tolerance
        var body = new Part(Body(o));
        var edges = body.Edges().Where(e => e.ToCurve().Kind is not (CurveKind.Line or CurveKind.Circle)).ToList();
        var made = Kerf.Modeling.Operations.Fillet(body, edges, 0.5);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        // 666.643845 at the origin; 1e-6 is well inside the fit's 1e-5 over the blends' area
        Assert.Equal(666.6438446, made.Value.Volume, 1e-6);
        // Where the part is: its box moved with it, to the coordinates' rounding
        var box = made.Value.Shape.BoundsOrThrow(optimal: true);
        Assert.True(box.Minimum.DistanceTo(M(o, -5, -5, -10)) < 1e-3, $"{box.Minimum}");
    }

    [Theory]
    [MemberData(nameof(Offsets))]
    public void FilletFarAwaysHistoryIsTheOrigins(double o)
    {
        // The kernel's history runs from the given shape's faces and edges to the result's, through the copy worked on: the
        // same images, in the same places, as the origin's history gives (translation keeps the sub-shapes' order)
        static (List<int> Generated, List<int> Modified, int Faces) Read(Shape body)
        {
            var edges = body.SubShapes<Kerf.Topology.Edge>().Where(e => e.TryGetCurve(out var c, out _) && c is BSplineCurve3D).ToList();
            var made = Kerf.Fillets.FilletOperations.Fillet(body, edges, 0.5);
            Assert.True(made.IsSuccess, made.Error?.Message);
            var resultFaces = made.Value.Shape.SubShapes<Kerf.Topology.Face>().ToList();
            var generated = new List<int>();
            var modified = new List<int>();
            foreach (var edge in body.SubShapes<Kerf.Topology.Edge>())
            {
                var images = made.Value.History.Generated(edge);
                Assert.All(images, g => Assert.Contains(resultFaces, f => f.AsShape().IsSame(g)));
                generated.Add(images.Count);
            }
            foreach (var face in body.SubShapes<Kerf.Topology.Face>())
            {
                var images = made.Value.History.Modified(face);
                Assert.All(images, g => Assert.Contains(resultFaces, f => f.AsShape().IsSame(g)));
                modified.Add(images.Count + (resultFaces.Any(f => f.AsShape().IsSame(face)) ? 100 : 0));
            }
            return (generated, modified, resultFaces.Count);
        }
        var origin = Read(Body(0));
        var far = Read(Body(o));
        Assert.Equal(origin.Generated, far.Generated);
        Assert.Equal(origin.Faces, far.Faces);
        // A face kept as it was at the origin is a moved copy far away (a new face, its image), so compare whether each has one
        Assert.Equal(origin.Modified.Select(m => m > 0), far.Modified.Select(m => m > 0));
    }

    [Theory]
    [MemberData(nameof(Offsets))]
    public void SectionFarAwayKeepsItsAccuracy(double o)
    {
        // Cylinder r 4, axis 3 off the centre of a hemisphere r 10: 6e-8 from the true curve at the origin, 4.3e-5 1e6 away
        // before, and "intersection-tangent" at 1e-7 from 3e6 on
        Face hemisphere = Face.FromSurface(new SphericalSurface(new CoordinateSystem(M(o, 0, 0, 0), Z, X), 10),
                                           (new Interval(0, 2 * Math.PI), new Interval(0, Math.PI / 2))).Value;
        Face cylinder = Face.FromSurface(new CylindricalSurface(new CoordinateSystem(M(o, 3, 0, 0), Z, X), 4),
                                         (new Interval(0, 2 * Math.PI), new Interval(0, 20))).Value;
        var made = SectionCurve.Make(cylinder, hemisphere, new SectionCurveOptions { Tolerance = 1e-6 });
        if (Floor(o) > 1e-6)
        {
            // 1e8 away no point is placed finer than 1.1e-6: refused, naming the floor
            Assert.False(made.IsSuccess);
            Assert.Equal(ModelingDiagnostics.CurveInexact, made.Error!.Code);
            Assert.Contains("coordinates' rounding", made.Error.Message);
            var loose = SectionCurve.Make(cylinder, hemisphere, new SectionCurveOptions { Tolerance = 1e-5 });
            Assert.True(loose.IsSuccess, loose.Error?.Message);
            Assert.True(loose.Value.Report.Deviation.Value >= Floor(o) * 0.9);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Report.Deviation.Value < 1e-7, $"{made.Value.Report.Deviation.Value:G3}");
        var tight = SectionCurve.Make(cylinder, hemisphere, new SectionCurveOptions { Tolerance = 1e-7 });
        Assert.True(tight.IsSuccess, tight.Error?.Message);
    }

    [Theory]
    [MemberData(nameof(Offsets))]
    public void ProjectionFarAwayKeepsItsAccuracy(double o)
    {
        // A spline above a hemisphere r 10, projected down: refused at every tolerance 1e6 away before
        Face hemisphere = Face.FromSurface(new SphericalSurface(new CoordinateSystem(M(o, 0, 0, 0), Z, X), 10),
                                           (new Interval(0, 2 * Math.PI), new Interval(0, Math.PI / 2))).Value;
        var curve = new Spline([M(o, -6, -3, 20), M(o, -2, 4, 20), M(o, 3, -2, 20), M(o, 7, 3, 20)]).Edges()[0];
        var made = ProjectedCurve.Make(curve, [hemisphere], new ProjectionOptions { Direction = new Vector3D(0, 0, -1), Tolerance = 1e-6 });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Report.Deviation.Value <= 1e-6);
        // Independently: points of the result lie on the sphere
        var edge = made.Value.Edges()[0];
        for (int k = 0; k <= 32; k++)
        {
            Assert.True(Math.Abs(edge.PositionAt(k / 32.0).DistanceTo(M(o, 0, 0, 0)) - 10) <= 1e-6 + Floor(o));
        }
    }

    [Theory]
    [MemberData(nameof(Offsets))]
    public void SweepFarAwayIsTheOriginsMovedOrSaysItsTolerance(double o)
    {
        // A circle r 1 along a 45-long spline, made at the origin and moved: at 1e8 asked 1e-7 its faces stated 4.8e-7 and
        // nothing was said. (A spline interpolated through points 1e8 away is itself 1e-8 off the origin's moved: its
        // input, not the sweep, differs there)
        var origin = new Spline([M(0, 0, 0, 0), M(0, 10, 5, 3), M(0, 20, -3, 8), M(0, 30, 4, 2), M(0, 40, 0, 10)]);
        var section0 = (origin.PlacementAt(0) * new Circle(1)).Faces()[0];
        var path = new Curve(o == 0 ? origin.Shape : origin.Shape.Transformed(Move(o), copyGeometry: true).Value.Shape);
        var section = o == 0 ? section0 : new Sketch(section0.AsShape().Transformed(Move(o), copyGeometry: true).Value.Shape).Faces()[0];
        // 1e-7 asked: built within it, or its faces' tolerance said, or refused (1e8 away 1e-7 is below the numeric floor)
        var tight = Kerf.Modeling.Operations.Sweep(section, path, new ModelSweepOptions { Tolerance = 1e-7 });
        if (tight.IsSuccess)
        {
            double largest = tight.Value.Shape.Faces().Max(f => f.Tolerance);
            bool said = tight.Diagnostics.Any(d => d.Code == GeometryDiagnostics.ConversionInexact);
            Assert.True(largest <= 1.01e-7 || said, $"o {o}: faces at {largest:G3}, asked 1e-7, and nothing said");
        }
        else
        {
            Assert.True(Floor(o) > 1e-7, $"o {o}: {tight.Error?.Message}");
        }
        // At no finer than the floor, the origin's sweep moved: the same volume to the integration's accuracy
        double tolerance = Math.Max(1e-7, Floor(o));
        var made = Kerf.Modeling.Operations.Sweep(section, path, new ModelSweepOptions { Tolerance = tolerance });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var atOrigin = Kerf.Modeling.Operations.Sweep(section0, new Curve(origin.Shape), new ModelSweepOptions { Tolerance = tolerance });
        Assert.Equal(atOrigin.Value.Shape.Volume, made.Value.Shape.Volume, 1e-6 * atOrigin.Value.Shape.Volume);
    }
}
