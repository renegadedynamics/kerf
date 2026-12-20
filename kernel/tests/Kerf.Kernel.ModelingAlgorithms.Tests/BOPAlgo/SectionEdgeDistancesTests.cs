// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Approximation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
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

    // OCCT's bcut_complex/Q1 and bcommon_complex/C7 (buc60290): section edges on surfaces of revolution, Unsupported
    // before BPE2 (decision 98901), now proved within their tolerances; checked by SameParameter's dense measure
    [Theory]
    [InlineData("cut")]
    [InlineData("common")]
    public void Section_edges_on_surfaces_of_revolution_are_proved(string operation)
    {
        Shape? a = Dataset("buc60290a.rle"), b = Dataset("buc60290b.rle");
        if (a is not { } sol1 || b is not { } sol2)
        {
            output.WriteLine("OCCT's test data isn't here (tools/get-occt-testdata.ps1)");
            return;
        }

        Shape result = (operation == "cut" ? BooleanOperations.Cut([sol2], [sol1]) : BooleanOperations.Intersect([sol2], [sol1])).Value.Shape;
        IReadOnlyList<EdgeDistance> distances = SectionEdgeDistances.Of(result, [sol1, sol2]);
        int onRevolution = 0, unprovedAtRounding = 0;
        foreach (EdgeDistance distance in distances)
        {
            List<Face> faces = [.. result.SubShapes<Face>().Where(f => f.SubShapes<Edge>().Any(e => e.IsSame(distance.Edge)))];
            bool revolution = faces.Any(f => Tool.Surface(f, out _) is RevolutionSurface);
            Curve3D c3 = Tool.Curve(distance.Edge, out double f0, out double f1)!;
            Point3D mid = c3.Value(0.5 * (f0 + f1));
            string bases = string.Join(", ", faces.Select(f => Tool.Surface(f, out _) is RevolutionSurface r
                ? $"revolution of {r.BasisCurve.GetType().Name} ({(r.BasisCurve as TrimmedCurve3D)?.BasisCurve.GetType().Name})"
                : Tool.Surface(f, out _)!.GetType().Name));
            output.WriteLine($"{(revolution ? "revolution" : "other")}: {c3.GetType().Name} on {bases} near ({mid.X:G4}, {mid.Y:G4}, {mid.Z:G4}): tol {distance.Tolerance:R} -> " +
                             $"{distance.Distance} {distance.Verdict} pieces {distance.Pieces} witness {distance.Witness:R} {distance.Reason}");
            Assert.NotEqual(CurveOnSurfaceVerdict.Refuted, distance.Verdict);
            Assert.NotEqual(CurveOnSurfaceVerdict.Unsupported, distance.Verdict);
            if (!revolution)
            {
                continue;
            }

            onRevolution++;
            if (distance.Distance.Basis != FigureBasis.Proved)
            {
                // Unproved only at rounding: the tolerance's margin over the proved witness under the models' rounding at
                // a point for geometry of this size (decision 98901: about 2e-14 of the size; 1e-12 of it allowed)
                double size = Math.Max(1, Math.Max(Math.Abs(mid.X), Math.Max(Math.Abs(mid.Y), Math.Abs(mid.Z))));
                Assert.Equal(CurveOnSurfaceVerdict.Unproved, distance.Verdict);
                Assert.True(distance.Tolerance - distance.Witness < 1e-12 * size, $"unproved with a margin of {distance.Tolerance - distance.Witness:G3}");
                unprovedAtRounding++;
                continue;
            }

            Curve3D curve = Tool.Curve(distance.Edge, out double first, out double last)!;
            foreach (Face face in faces)
            {
                Curve2D onFace = Tool.CurveOnSurface(distance.Edge, face, out _, out _)!;
                Surface surface = Tool.Surface(face, out Placement placement)!;
                Assert.True(placement.IsIdentity);
                double measured = SameParameterDeviation.Of(new CurveAdaptor(curve, first, last), new CurveAdaptor2D(onFace, first, last),
                                                            new SurfaceAdaptor(surface), first, last);
                Assert.True(measured <= distance.Distance.Value, $"measured {measured:R} over the proved {distance.Distance.Value:R}");
            }
        }

        output.WriteLine($"{operation}: {distances.Count} new edges, {onRevolution} on surfaces of revolution, {unprovedAtRounding} unproved at rounding");
        Assert.True(onRevolution > 0, "no edge on a surface of revolution: the case doesn't test what it says");
    }

    // OCCT's lowalgos/intss/bug32701 (a section near a surface of revolution's degenerated edge, its pole): the proof
    // finds one section edge's tolerance understated (Refuted, AtLeast); checked independently by evaluating the curves
    // in doubles at the proof's witness and by SameParameter's dense measure, both beyond the tolerance
    [Theory]
    [InlineData("cut")]
    [InlineData("common")]
    public void An_understated_tolerance_near_a_pole_is_refuted(string operation)
    {
        Shape? a = Dataset("bug32701s.brep"), b = Dataset("bug32701t.brep");
        if (a is not { } s || b is not { } t)
        {
            output.WriteLine("OCCT's test data isn't here (tools/get-occt-testdata.ps1)");
            return;
        }

        // as Draw's bcommon and bcut run it (BOPTest's BSmt: the Boolean itself, no fuzzy value, no glue), not
        // BooleanOperations, whose extra steps leave this edge a tolerance the proof can't settle (Unproved at rounding)
        var bop = new Kerf.Engine.Booleans.Bop();
        bop.AddArgument(s);
        bop.AddTool(t);
        bop.SetOperation(operation == "cut" ? Kerf.Engine.Booleans.Operation.Cut : Kerf.Engine.Booleans.Operation.Common);
        bop.SetNonDestructive(true);
        bop.SetRunParallel(false);
        bop.Perform();
        Assert.False(bop.HasErrors);
        Shape result = bop.Shape();
        IReadOnlyList<EdgeDistance> distances = SectionEdgeDistances.Of(result, [s, t]);
        int refuted = 0;
        foreach (EdgeDistance distance in distances)
        {
            List<Face> faces = [.. result.SubShapes<Face>().Where(f => f.SubShapes<Edge>().Any(e => e.IsSame(distance.Edge)))];
            output.WriteLine($"tol {distance.Tolerance:R} -> {distance.Distance} {distance.Verdict} witness {distance.Witness:R} {distance.Reason}");
            if (distance.Verdict != CurveOnSurfaceVerdict.Refuted)
            {
                continue;
            }

            refuted++;
            Assert.Equal(FigureBasis.AtLeast, distance.Distance.Basis);
            Assert.True(distance.Witness > distance.Tolerance);
            Curve3D curve = Tool.Curve(distance.Edge, out double first, out double last)!;
            double largestMeasured = 0, atWitness = 0;
            foreach (Face face in faces)
            {
                Surface surface = Tool.Surface(face, out Placement placement)!;
                Assert.True(placement.IsIdentity);
                foreach (Edge side in Tool.IsClosed(distance.Edge, face) ? [distance.Edge, distance.Edge.Reversed()] : new[] { distance.Edge })
                {
                    Curve2D onFace = Tool.CurveOnSurface(side, face, out _, out _)!;
                    CurveOnSurfaceBound bound = CurveOnSurfaceProof.Of(curve, Placement.Identity, onFace, surface, Placement.Identity, first, last, distance.Tolerance);
                    Point2D uv = onFace.Value(bound.At);
                    double there = curve.Value(bound.At).DistanceTo(surface.Value(uv.X, uv.Y));
                    double measured = SameParameterDeviation.Of(new CurveAdaptor(curve, first, last), new CurveAdaptor2D(onFace, first, last),
                                                                new SurfaceAdaptor(surface), first, last);
                    output.WriteLine($"  on {surface.GetType().Name}: {bound.Verdict} witness {bound.Witness:R} at t = {bound.At:R}; in doubles there {there:R}; " +
                                     $"SameParameter's dense measure {measured:R}");
                    if (bound.Verdict == CurveOnSurfaceVerdict.Refuted)
                    {
                        atWitness = Math.Max(atWitness, there);
                        // the witness is a lower bound: the evaluator's own point there is no nearer, to its rounding
                        Assert.True(there >= bound.Witness * (1 - 1e-9), $"in doubles {there:R} under the proved witness {bound.Witness:R}");
                    }

                    largestMeasured = Math.Max(largestMeasured, measured);
                }
            }

            Assert.True(atWitness > distance.Tolerance, "the evaluator's point at the witness is within the tolerance");
            Assert.True(largestMeasured > distance.Tolerance, "the dense measure finds the tolerance holds");
        }

        output.WriteLine($"{operation}: {distances.Count} new edges, {refuted} refuted");
        Assert.True(refuted > 0, "no tolerance refuted: the case doesn't test what it says");

        // The same through BooleanOperations: wherever SameParameter's dense measure passes an edge's tolerance, the
        // proof must say so (Refuted), never Proved nor Unproved (decision 98906: a piece stuck at rounding no longer
        // ends the search)
        Shape viaApi = (operation == "cut" ? BooleanOperations.Cut([s], [t]) : BooleanOperations.Intersect([s], [t])).Value.Shape;
        foreach (EdgeDistance distance in SectionEdgeDistances.Of(viaApi, [s, t]))
        {
            Curve3D curve = Tool.Curve(distance.Edge, out double first, out double last)!;
            double measured = 0;
            foreach (Face face in viaApi.SubShapes<Face>().Where(f => f.SubShapes<Edge>().Any(e => e.IsSame(distance.Edge))))
            {
                Surface surface = Tool.Surface(face, out _)!;
                foreach (Edge side in Tool.IsClosed(distance.Edge, face) ? [distance.Edge, distance.Edge.Reversed()] : new[] { distance.Edge })
                {
                    Curve2D onFace = Tool.CurveOnSurface(side, face, out _, out _)!;
                    measured = Math.Max(measured, SameParameterDeviation.Of(new CurveAdaptor(curve, first, last), new CurveAdaptor2D(onFace, first, last),
                                                                            new SurfaceAdaptor(surface), first, last));
                }
            }

            output.WriteLine($"BooleanOperations: tol {distance.Tolerance:R} -> {distance.Distance} {distance.Verdict}; dense {measured:R} {distance.Reason}");
            if (measured > distance.Tolerance * (1 + 1e-9))
            {
                Assert.Equal(CurveOnSurfaceVerdict.Refuted, distance.Verdict);
            }

            if (distance.Verdict == CurveOnSurfaceVerdict.Proved)
            {
                // the dense measure evaluates in doubles: allow its own rounding, a few ulps of the coordinates (an edge
                // proved at 7e-20 measures 2e-16)
                Point3D mid = curve.Value(0.5 * (first + last));
                double rounding = 16 * ProofRoundingUlp(Math.Max(Math.Abs(mid.X), Math.Max(Math.Abs(mid.Y), Math.Abs(mid.Z))));
                Assert.True(measured <= distance.Distance.Value + rounding, $"dense {measured:R} over the proved {distance.Distance.Value:R}");
            }
        }
    }

    private static double ProofRoundingUlp(double x) => Math.BitIncrement(Math.Max(x, 1)) - Math.Max(x, 1);

    private static Shape? Dataset(string file)
    {
        string? directory = typeof(SectionEdgeDistancesTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout();
        string path = Path.Combine(directory ?? "", "brep", file);
        return File.Exists(path) && BrepTools.Read(out Shape shape, path) ? shape : null;
    }
}
