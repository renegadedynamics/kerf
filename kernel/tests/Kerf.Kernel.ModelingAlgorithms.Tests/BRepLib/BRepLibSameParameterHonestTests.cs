// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Library;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 97001: an edge BRepLib.SameParameter flags SameParameter has a tolerance at least the distance between its
/// 3D curve and each of its curves on faces at the same parameter, measured here independently (every knot of both
/// curves with 4,000 points a span between them, and 200,000 even points).
/// </summary>
public class BRepLibSameParameterHonestTests
{
    private static NCollection_Array1<T> A<T>(params T[] values) => NCollection_Array1<T>.From(values);

    private static double Dense(in Edge edge, in Face face)
    {
        Curve3D curve = Tool.Curve(edge, out double first, out double last)!;
        Curve2D onFace = Tool.CurveOnSurface(edge, face, out double pf, out double pl)!;
        Surface surface = Tool.Surface(face)!;
        var ts = new List<double> { first, last };
        foreach (object c in new object[] { curve, onFace })
        {
            IEnumerable<double> knots = c switch { BSplineCurve3D b => b.Knots, BSplineCurve2D b => b.Knots, _ => [] };
            ts.AddRange(knots.Where(k => k > first && k < last));
        }
        ts.Sort();
        var all = new List<double>();
        for (int s = 0; s + 1 < ts.Count; s++)
        {
            for (int i = 0; i <= 4000; i++)
            {
                all.Add(ts[s] + (ts[s + 1] - ts[s]) * i / 4000);
            }
        }
        for (int i = 0; i <= 200_000; i++)
        {
            all.Add(first + (last - first) * i / 200_000);
        }
        double worst = 0;
        foreach (double t in all)
        {
            Point2D uv = onFace.Value(Math.Clamp(t, Math.Min(pf, pl), Math.Max(pf, pl)));
            worst = Math.Max(worst, curve.Value(t).DistanceTo(surface.Value(uv.X, uv.Y)));
        }
        return worst;
    }

    // An edge on the plane z = 0 whose 3D curve and curve on the face are both straight along x over [0, 2], the curve
    // on the face at one speed and the 3D curve at one speed to the kink and three times as fast after it
    private static (Edge Edge, Face Face) KinkedEdge(double kink)
    {
        double after = 3.0 * (2.0 - kink), length = kink + after;
        var curve = new BSplineCurve3D(A(new Point3D(0, 0, 0), new Point3D(kink / 2, 0, 0), new Point3D(kink, 0, 0),
                                         new Point3D(kink + after / 2, 0, 0), new Point3D(length, 0, 0)),
                                       A(0.0, kink, 2.0), A(3, 2, 3), 2);
        var onFace = new BSplineCurve2D(A(new Point2D(0, 0), new Point2D(length, 0)), A(0.0, 2.0), A(2, 2), 1);
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 1e-7);
        Edge edge = new();
        builder.MakeEdge(ref edge, curve, 1e-7);
        Vertex start = new(), end = new();
        builder.MakeVertex(ref start, new Point3D(0, 0, 0), 1e-7);
        builder.MakeVertex(ref end, new Point3D(length, 0, 0), 1e-7);
        builder.Add(edge, start.Oriented(Orientation.Forward));
        builder.Add(edge, end.Oriented(Orientation.Reversed));
        builder.UpdateEdge(edge, onFace, face, 1e-7);
        builder.Range(edge, 0, 2);
        builder.SameParameter(edge, false);
        return (edge, face);
    }

    [Theory]
    [InlineData(0.97)]
    [InlineData(1.33)]
    [InlineData(0.013)]
    [InlineData(1.9871)]
    public void A_kinked_edge_states_its_distance_or_is_left_unflagged(double kink)
    {
        (Edge edge, Face face) = KinkedEdge(kink);
        BrepLibrary.SameParameter(edge, 1e-7);
        double dense = Dense(edge, face);
        Assert.True(!Tool.SameParameter(edge) || Tool.Tolerance(edge) >= dense,
                    $"kink at {kink}: tolerance {Tool.Tolerance(edge):G6}, its curve on the face {dense:G6} from it");
        Exploration.Vertices(edge, out Vertex v1, out Vertex v2);
        Assert.True(!Tool.SameParameter(edge) || Tool.Tolerance(v1) >= Tool.Tolerance(edge) && Tool.Tolerance(v2) >= Tool.Tolerance(edge));
    }

    // An edge 1e-6 long on a ring periodic in u with the count of knot lines given, its curve on the ring running the
    // turns given round it, at the tolerance and flag given
    private static (Edge Edge, Face Face) Turning(int lines, double turns, double tol, bool sameParameter)
    {
        var random = new Random(5);
        double[] knots = [.. Enumerable.Range(0, lines + 1).Select(i => (double)i / lines)];
        var poles = new NCollection_Array2<Point3D>(1, lines, 1, 2);
        for (int i = 1; i <= lines; i++)
        {
            for (int j = 1; j <= 2; j++)
            {
                poles[i, j] = new Point3D(0, j - 1.0, 0.01 * random.NextDouble());
            }
        }
        var ring = new BSplineSurface(poles, A(knots), A(0.0, 1.0), A([.. knots.Select(_ => 1)]), A(2, 2), 1, 1, true, false);
        var line = new BSplineCurve3D(A(new Point3D(0, 0.5, 0), new Point3D(1e-6, 0.5, 0)), A(0.0, 1.0), A(2, 2), 1);
        var onRing = new BSplineCurve2D(A(new Point2D(0.1, 0.5), new Point2D(0.1 + turns, 0.5)), A(0.0, 1.0), A(2, 2), 1);
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, ring, 1e-7);
        Edge edge = new();
        builder.MakeEdge(ref edge, line, tol);
        builder.UpdateEdge(edge, onRing, face, tol);
        builder.Range(edge, 0, 1);
        Vertex v1 = new(), v2 = new();
        builder.MakeVertex(ref v1, new Point3D(0, 0.5, 0), tol);
        builder.MakeVertex(ref v2, new Point3D(1e-6, 0.5, 0), tol);
        builder.Add(edge, v1.Oriented(Orientation.Forward));
        builder.Add(edge, v2.Oriented(Orientation.Reversed));
        builder.SameRange(edge, true);
        builder.SameParameter(edge, sameParameter);
        return (edge, face);
    }

    // Review of HMV round 3 (decision 99801): a curve on a face that crosses more knot lines than are measured (1,000
    // lines, 20,000 turns) has no measured distance (the infinite one). At an edge tolerance of 0.02, Approx's
    // SameParameter is done all the same, and BRepLib stored the infinite distance as the tolerance of the edge and of
    // its vertices, flagged SameParameter. Such an edge is left not SameParameter with its tolerances as they were
    [Theory]
    [InlineData(20_000.0)]
    [InlineData(20_000.37)]
    public void An_edge_whose_distance_isnt_measured_is_left_not_SameParameter_at_its_own_tolerances(double turns)
    {
        (Edge edge, Face face) = Turning(1000, turns, 0.02, sameParameter: false);
        BrepLibrary.SameParameter(edge, 0.02);
        Assert.False(Tool.SameParameter(edge));
        Assert.Equal(0.02, Tool.Tolerance(edge));
        Exploration.Vertices(edge, out Vertex first, out Vertex last);
        Assert.Equal(0.02, Tool.Tolerance(first));
        Assert.Equal(0.02, Tool.Tolerance(last));
        // and its figure says why it has none
        (Edge flagged, Face on) = Turning(1000, turns, 0.02, sameParameter: true);
        Kerf.Measurement.EdgeFigure figure = Kerf.Measurement.EdgeFigures.Of(flagged, [on]).Value;
        Assert.False(figure.Distance.IsStated);
        Assert.Equal("a curve on a face crosses more knot lines of the surface, or has more kinks, than are measured", figure.Reason);
        _ = face;
    }

    // The other side: within the bound (100 turns) the same edge is measured, flagged and stated by its measure
    [Fact]
    public void An_edge_within_the_measures_bound_is_stated_by_its_measure()
    {
        (Edge edge, Face face) = Turning(1000, 100, 0.02, sameParameter: false);
        BrepLibrary.SameParameter(edge, 0.02);
        Assert.True(Tool.SameParameter(edge));
        double dense = Dense(edge, face);
        Assert.InRange(Tool.Tolerance(edge), dense, 0.02);
    }

    // The fillets' use of the same statement (ChFi3d_SameParameter): an unmeasured distance isn't given as the tolerance
    // reached; the curve is left as given with the 45-point figure, as where the approximation fails
    [Theory]
    [InlineData(20_000.0, false)]
    [InlineData(100.0, true)]
    public void The_fillets_take_no_unmeasured_distance_for_a_tolerance(double turns, bool measured)
    {
        (Edge edge, Face face) = Turning(1000, turns, 0.02, sameParameter: false);
        var curve = new Kerf.Engine.Geometry.Adaptors.CurveAdaptor(Tool.Curve(edge, out double first, out double last)!, first, last);
        Curve2D onFace = Tool.CurveOnSurface(edge, face, out _, out _)!;
        var surface = new Kerf.Engine.Geometry.Adaptors.SurfaceAdaptor(Tool.Surface(face)!);
        // A tolerance just under the 45-point figure, so that the fillets' own check fails and the approximation is asked
        Kerf.Engine.Fillets.Builder_0.ChFi3d_CheckSameParameter(curve, onFace, surface, 1.0, out double twice);
        double tol = 0.999 * twice / 2;
        var stated = new Kerf.Engine.Approximation.SameParameter(curve, onFace, surface, tol);
        Assert.True(stated.IsDone || stated.IsSameParameter);
        Assert.Equal(measured, stated.TolReached() < 1.0);
        Curve2D given = onFace;
        bool done = Kerf.Engine.Fillets.Builder_0.ChFi3d_SameParameter(curve, ref onFace, surface, tol, out double reached);
        Assert.Equal(measured, done);
        Assert.InRange(reached, 0.005, 0.05);
        Assert.True(double.IsFinite(reached));
        if (!measured)
        {
            Assert.Same(given, onFace);
        }
    }
}
