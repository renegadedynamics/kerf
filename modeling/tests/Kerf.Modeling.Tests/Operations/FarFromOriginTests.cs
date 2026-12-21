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
        static (List<int> Generated, List<int> Modified, int Faces, List<Point3D> Places) Read(Shape body, double o)
        {
            var places = new List<Point3D>();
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
                // Where each image is, moved back to the origin's place: the same faces, not just as many
                foreach (var g in images)
                {
                    var c = ((Kerf.Topology.Face)g).Center();
                    places.Add(new Point3D(c.X - o, c.Y - 0.5 * o, c.Z - o / 3));
                }
            }
            foreach (var face in body.SubShapes<Kerf.Topology.Face>())
            {
                var images = made.Value.History.Modified(face);
                Assert.All(images, g => Assert.Contains(resultFaces, f => f.AsShape().IsSame(g)));
                modified.Add(images.Count + (resultFaces.Any(f => f.AsShape().IsSame(face)) ? 100 : 0));
            }
            return (generated, modified, resultFaces.Count, places);
        }
        var origin = Read(Body(0), 0);
        var far = Read(Body(o), o);
        Assert.Equal(origin.Generated, far.Generated);
        Assert.True(origin.Generated.Sum() > 0);
        for (int i = 0; i < origin.Places.Count; i++)
        {
            // Within the fit's 1e-5 (1e3 away the fillet runs in place, its blends fitted a little otherwise: 1.1e-6)
            Assert.True(origin.Places[i].DistanceTo(far.Places[i]) <= 1e-5 + Floor(o), $"image {i}: {origin.Places[i]} at the origin, {far.Places[i]} moved back");
        }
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
            // 1e8 away no point is placed finer than 1.1e-6: asked finer, it is given as close as it reaches, within the rule's
            // default, with a warning naming the floor (MEA Q6: state, don't refuse; decision 97804)
            Assert.True(made.IsSuccess, made.Error?.Message);
            var unmet = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.CurveToleranceUnmet);
            Assert.Contains("coordinates' rounding", unmet.Message);
            Assert.True(made.Value.Report.Deviation.Value >= Floor(o) * 0.9);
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
        // Within the tolerance, or past it by no more than its rounding allowance where that is as large (1e8 from the origin:
        // 7e-7), said (decision 98704)
        Assert.True(made.Value.Report.Deviation.Value <= 1e-6 + Figure.RoundingAllowance(1e-6, Math.Abs(o) + 30), $"{made.Value.Report.Deviation}");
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
            // Said as a fit past its tolerance, or (worked out near the origin and moved back) as tolerances raised to the floor
            bool said = tight.Diagnostics.Any(d => d.Code == GeometryDiagnostics.ConversionInexact || d.Code == ConstructionDiagnostics.ToleranceGrown);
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

    // A helix (pitch 5, height 20, radius 5) and a circle r 0.5 across its start, both moved: the review of 97903 found the
    // wires left out of the copy (its history names no wires), the sweep run where they were and moved back as far again,
    // 2e6 from the path at 1e6 with an empty history
    private static (Wire Profile, Wire Path) Tube(double o)
    {
        var helix = new Helix(5, 20, 5);
        var circle = helix.PlacementAt(0) * new Circle(0.5);
        static Wire Of(Shape s) => s.SubShapes<Kerf.Topology.Wire>().FirstOrDefault() is { IsDefault: false } w
            ? w : Kerf.Topology.Wire.FromEdges(s.SubShapes<Kerf.Topology.Edge>()).Value;
        return (Of(o == 0 ? circle.Shape : circle.Shape.Transformed(Move(o), copyGeometry: true).Value.Shape),
                Of(o == 0 ? helix.Shape : helix.Shape.Transformed(Move(o), copyGeometry: true).Value.Shape));
    }

    [Theory]
    [MemberData(nameof(Offsets))]
    public void SweptFarAwayIsWhereItsPathIsWithItsHistory(double o)
    {
        var (profile0, path0) = Tube(0);
        var (profile, path) = Tube(o);
        var atOrigin = Sweeps.Sweep(profile0, path0, new SweepOptions { Tolerance = 1e-6 });
        var made = Sweeps.Sweep(profile, path, new SweepOptions { Tolerance = 1e-6 });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Shape.Validate().IsValid);
        // Where it is: its box the origin's moved, to the floor (the box itself is found to 1e-7)
        var box0 = atOrigin.Value.Shape.BoundsOrThrow(optimal: true);
        var box = made.Value.Shape.BoundsOrThrow(optimal: true);
        Assert.True(box.Minimum.DistanceTo(M(o, box0.Minimum.X, box0.Minimum.Y, box0.Minimum.Z)) <= 1e-6 + 10 * Floor(o), $"o {o}: {box.Minimum}");
        Assert.True(box.Maximum.DistanceTo(M(o, box0.Maximum.X, box0.Maximum.Y, box0.Maximum.Z)) <= 1e-6 + 10 * Floor(o), $"o {o}: {box.Maximum}");
        // And its history: each given edge's faces, as many as at the origin, in the same places
        static List<(int Count, List<Point3D> Places)> Generated(Result<ShapeWithHistory<Shape>> r, Wire profile, Wire path, double o) =>
            [.. profile.AsShape().SubShapes<Kerf.Topology.Edge>().Concat(path.AsShape().SubShapes<Kerf.Topology.Edge>()).Select(e =>
            {
                // Faces from the path's and the profile's edges, and an edge (the seam) from the profile's: each a sub-shape of the result
                var images = r.Value.History.Generated(e);
                Assert.All(images, g => Assert.True(r.Value.Shape.SubShapes<Kerf.Topology.Face>().Any(f => f.AsShape().IsSame(g))
                                                    || r.Value.Shape.SubShapes<Kerf.Topology.Edge>().Any(f => f.AsShape().IsSame(g))));
                return (images.Count, images.Select(g => g.Type == Kerf.Topology.ShapeKind.Face ? ((Kerf.Topology.Face)g).Center() : ((Kerf.Topology.Edge)g).Center())
                                            .Select(c => new Point3D(c.X - o, c.Y - 0.5 * o, c.Z - o / 3)).ToList());
            })];
        var expected = Generated(atOrigin, profile0, path0, 0);
        var found = Generated(made, profile, path, o);
        Assert.True(expected.Sum(g => g.Count) > 0);
        Assert.Equal(expected.Select(g => g.Count), found.Select(g => g.Count));
        for (int i = 0; i < expected.Count; i++)
        {
            for (int j = 0; j < expected[i].Places.Count; j++)
            {
                // A face's centre, within ten times the sweep's 1e-6 (1e3 away it runs in place and is fitted a little otherwise)
                Assert.True(expected[i].Places[j].DistanceTo(found[i].Places[j]) <= 1e-5 + 10 * Floor(o), $"o {o}: edge {i} face {j}");
            }
        }
        // Valid where it is: as built, or with its tolerances raised to the floor and said (1e8 away: not valid at the
        // origin's 1e-7 once moved back)
        if (made.Diagnostics.FirstOrDefault(d => d.Code == ConstructionDiagnostics.ToleranceGrown) is { } grown)
        {
            Assert.True(o >= 1e6, $"o {o}: {grown.Message}");
            Assert.Contains("50 times the double precision", grown.Message);
        }
        // Modelling's sweep the same
        var modelled = Kerf.Modeling.Operations.Sweep(new Curve(profile.AsShape()), new Curve(path.AsShape()), new ModelSweepOptions { Tolerance = 1e-6 });
        Assert.True(modelled.IsSuccess, modelled.Error?.Message);
        Assert.True(modelled.Value.Shape.Shape.BoundsOrThrow(optimal: true).Minimum.DistanceTo(box.Minimum) <= 1e-6 + 10 * Floor(o));
    }

    [Theory]
    [MemberData(nameof(Offsets))]
    public void FilletTooLargeFarAwayIsRefusedAsAtTheOrigin(double o)
    {
        // A refusal of principle (the radius past what the faces hold) is the copy's answer far away too, never replaced by a
        // try where the part is (the review of 97903)
        Shape box = Primitives.Box(10, 10, 10).Value.Shape;
        Shape far = o == 0 ? box : box.Transformed(Move(o), copyGeometry: true).Value.Shape;
        // Every edge of a 10 box rounded 6, past the 5 that fits (FilletLimitsTests): fillet.too-large at the origin
        var made = Kerf.Fillets.FilletOperations.Fillet(far, far.SubShapes<Kerf.Topology.Edge>().ToList(), 6);
        var atOrigin = Kerf.Fillets.FilletOperations.Fillet(box, box.SubShapes<Kerf.Topology.Edge>().ToList(), 6);
        Assert.False(atOrigin.IsSuccess);
        Assert.Equal(Kerf.Fillets.FilletDiagnostics.TooLarge, atOrigin.Error!.Code);
        Assert.False(made.IsSuccess);
        Assert.Equal(atOrigin.Error!.Code, made.Error!.Code);
        Assert.Equal(atOrigin.Error.Shapes.Length, made.Error.Shapes.Length);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1e3)]
    [InlineData(1e6)]
    [InlineData(1e7)]
    public void SectionTangentOrExactFarAwayIsNeitherRefusedNorWarned(double o)
    {
        // Held to the part's size's rounding alone, a plane tangent to a cylinder along a line was refused as tangent 1e6 and
        // 1e7 away, and an exact ellipse warned approximate, their deviation the floor (the review of 97902)
        Face cylinder = Face.FromSurface(new CylindricalSurface(new CoordinateSystem(M(o, 0, 0, 0), Z, X), 4),
                                         (new Interval(0, 2 * Math.PI), new Interval(0, 20))).Value;
        Face tangent = Face.FromSurface(new PlaneSurface(new CoordinateSystem(M(o, 4, 0, 0), X, new Direction3D(0, 1, 0))),
                                        (new Interval(-10, 10), new Interval(-1, 25))).Value;
        Face oblique = Face.FromSurface(new PlaneSurface(new CoordinateSystem(M(o, 0, 0, 10), new Direction3D(0, 0.5, 1), X)),
                                        (new Interval(-10, 10), new Interval(-10, 10))).Value;
        foreach (Face plane in new[] { tangent, oblique })
        {
            var made = SectionCurve.Make(cylinder, plane, new SectionCurveOptions { Tolerance = 1e-6 });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.CurveApproximate);
            Assert.True(made.Value.Report.Exact);
            Assert.True(made.Value.Report.Deviation.Value <= Math.Max(1e-9, Floor(o)));
        }
        // Asked finer than the floor: given as close as it reaches (within the rule's default), with a warning naming the
        // floor (MEA Q6: state, don't refuse; decision 97804)
        if (Floor(o) > 1e-8)
        {
            var fine = SectionCurve.Make(cylinder, oblique, new SectionCurveOptions { Tolerance = 0.5 * Floor(o) });
            Assert.True(fine.IsSuccess, fine.Error?.Message);
            var unmet = Assert.Single(fine.Diagnostics, d => d.Code == ModelingDiagnostics.CurveToleranceUnmet);
            Assert.Contains("coordinates' rounding", unmet.Message);
        }
    }
}
