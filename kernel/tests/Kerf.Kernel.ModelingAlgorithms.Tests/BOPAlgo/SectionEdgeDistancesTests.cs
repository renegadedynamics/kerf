// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Approximation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 98302: Booleans whose section edges are fitted curves (curved faces meeting) have those edges' distances
/// from their faces proved within their tolerances, checked independently by SameParameter's dense measure (decision
/// 97001), which must never exceed a proved figure; no edge's tolerance is refuted.
/// </summary>
public class SectionEdgeDistancesTests(ITestOutputHelper output)
{
    private static Shape Of(Result<ShapeWithHistory<Solid>> made) => made.Value.Shape;

    private static Frame3D At(double x, double y, double z, double dx, double dy, double dz) =>
        new(new Point3D(x, y, z), new Direction3D(dx, dy, dz));

    public static TheoryData<string> Cases() => ["cylinders", "sphere-cylinder", "torus-cylinder", "cone-cylinder", "cylinders-far", "sphere-cone"];

    private static (Shape A, Shape B, bool Fuse) Make(string name, double far = 0) => name switch
    {
        "cylinders" => (Of(Solid.Cylinder(5, 20, At(0, 0, -10, 0, 0, 1))), Of(Solid.Cylinder(3, 20, At(1.3, -10, 0.4, 0, 1, 0))), true),
        "cylinders-far" => (Of(Solid.Cylinder(5, 20, At(1e4, 1e4, -10, 0, 0, 1))), Of(Solid.Cylinder(3, 20, At(1e4 + 1.3, 1e4 - 10, 0.4, 0, 1, 0))), true),
        "sphere-cylinder" => (Of(Solid.Sphere(6, At(0, 0, 0, 0, 0, 1))), Of(Solid.Cylinder(2.5, 20, At(2.1, 0.7, -10, 0.1, 0, 1))), false),
        "torus-cylinder" => (Of(Solid.Torus(8, 2.5, At(0, 0, 0, 0, 0, 1))), Of(Solid.Cylinder(1.5, 20, At(8.2, 0.3, -10, 0, 0.05, 1))), false),
        "cone-cylinder" => (Of(Solid.Cone(6, 2, 10, At(0, 0, 0, 0, 0, 1))), Of(Solid.Cylinder(2, 20, At(-10, 0.5, 4.2, 1, 0, 0))), true),
        _ => (Of(Solid.Sphere(6, At(0, 0, 0, 0, 0, 1))), Of(Solid.Cone(3, 1, 12, At(4.1, 1.2, -6, 0.2, 0.1, 1))), true),
    };

    [Theory]
    [MemberData(nameof(Cases))]
    public void Fitted_section_edges_are_proved_within_their_tolerances(string name)
    {
        (Shape a, Shape b, bool fuse) = Make(name);
        var clock = Stopwatch.StartNew();
        Shape result = (fuse ? BooleanOperations.Fuse([a], [b]) : BooleanOperations.Cut([a], [b])).Value.Shape;
        double boolean = clock.Elapsed.TotalMilliseconds;
        clock.Restart();
        IReadOnlyList<EdgeDistance> distances = SectionEdgeDistances.Of(result, [a, b]);
        double proof = clock.Elapsed.TotalMilliseconds;
        int fitted = 0, fittedProved = 0;
        foreach (EdgeDistance distance in distances)
        {
            Curve3D curve = Tool.Curve(distance.Edge, out double first, out double last)!;
            bool isFitted = curve is BSplineCurve3D || (curve is TrimmedCurve3D t && t.BasisCurve is BSplineCurve3D);
            fitted += isFitted ? 1 : 0;
            fittedProved += isFitted && distance.Distance.Basis == FigureBasis.Proved ? 1 : 0;
            output.WriteLine($"{curve.GetType().Name}: tol {distance.Tolerance:G6} -> {distance.Distance} {distance.Verdict} " +
                             $"curves on faces {distance.CurvesOnFaces} pieces {distance.Pieces} witness {distance.Witness:G9} {distance.Reason}");
            Assert.NotEqual(CurveOnSurfaceVerdict.Refuted, distance.Verdict);
            if (distance.Distance.Basis == FigureBasis.Proved)
            {
                Assert.True(distance.Distance.Value <= distance.Tolerance);
                // The independent dense measure never exceeds the proved figure
                foreach (Face face in result.SubShapes<Face>())
                {
                    if (!face.SubShapes<Edge>().Any(e => e.IsSame(distance.Edge)))
                    {
                        continue;
                    }

                    Curve2D onFace = Tool.CurveOnSurface(distance.Edge, face, out _, out _)!;
                    Surface surface = Tool.Surface(face, out Placement placement)!;
                    Assert.True(placement.IsIdentity);
                    double measured = SameParameterDeviation.Of(new CurveAdaptor(curve, first, last), new CurveAdaptor2D(onFace, first, last),
                                                                new SurfaceAdaptor(surface), first, last);
                    Assert.True(measured <= distance.Distance.Value, $"measured {measured:R} over the proved {distance.Distance.Value:R}");
                }
            }
        }

        output.WriteLine($"{name}: {distances.Count} new edges, {fitted} fitted, {fittedProved} proved; Boolean {boolean:F1} ms, proof {proof:F1} ms");
        Assert.True(fitted > 0, "no fitted section edge: the case doesn't test what it says");
        Assert.Equal(fitted, fittedProved);
    }
    // A plane parallel to a cone's axis cuts it in a hyperbola (decision 98301: modelled by cosh and sinh)
    [Fact]
    public void A_hyperbola_section_is_proved()
    {
        Shape cone = Of(Solid.Cone(6, 1, 10, At(0, 0, 0, 0, 0, 1)));
        Shape box = Of(Solid.Box(new Point3D(1.5, -10, -1), new Point3D(10, 10, 12)));
        Shape result = BooleanOperations.Cut([cone], [box]).Value.Shape;
        IReadOnlyList<EdgeDistance> distances = SectionEdgeDistances.Of(result, [cone, box]);
        int hyperbolas = 0;
        foreach (EdgeDistance distance in distances)
        {
            Curve3D curve = Tool.Curve(distance.Edge, out _, out _)!;
            output.WriteLine($"{curve.GetType().Name} {(curve as TrimmedCurve3D)?.BasisCurve.GetType().Name}: {distance.Distance} {distance.Verdict} {distance.Reason}");
            if (curve is HyperbolaCurve3D || (curve is TrimmedCurve3D t && t.BasisCurve is HyperbolaCurve3D))
            {
                hyperbolas++;
                Assert.Equal(FigureBasis.Proved, distance.Distance.Basis);
            }
        }

        Assert.True(hyperbolas > 0, "no hyperbola: the case doesn't test what it says");
    }
}
