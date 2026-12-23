// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Topology;
using EdgeCurve = Kerf.Fillets.ChamferMeet.EdgeCurve;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// The feet of a chamfer's contacts on its edges, found without asking edges that are plainly further (decision 82501), are
/// to the bit those found by asking every edge at every point, as decision 96902's check did (<see cref="EveryEdge"/>, kept here).
/// </summary>
public class ChamferContactFeetTests
{
    // As it was before decision 82501
    private static (double Distance, double Tolerance, int Edge, double Foot)? EveryEdge(Point3D p, EdgeCurve[] edges, double[] hints, double distance, double near)
    {
        (double Distance, double Tolerance, int Edge, double Foot)? best = null;
        bool followed = true;
        for (int i = 0; i < edges.Length; i++)
        {
            if (double.IsNaN(hints[i]) || ChamferMeet.FootAlong(edges[i], p, hints[i]) is not { } t)
            {
                followed = false;
                continue;
            }
            hints[i] = t;
            double d = p.DistanceTo(edges[i].Curve.EvalD0(t));
            if (best is not { } known || d < known.Distance)
            {
                best = (d, edges[i].Tolerance, i, t);
            }
        }
        if (followed && best is { } found && Math.Abs(found.Distance - distance) <= near)
        {
            return best;
        }
        best = null;
        for (int i = 0; i < edges.Length; i++)
        {
            EdgeCurve edge = edges[i];
            hints[i] = double.NaN;
            double nearest = double.MaxValue;
            var projection = new ProjectPointOnCurve(p, edge.Curve, edge.First, edge.Last);
            double margin = 1e-3 * (edge.Last - edge.First);
            for (int k = 1; k <= projection.NbPoints(); k++)
            {
                double t = projection.Parameter(k);
                if (!edge.Closed && (t - edge.First <= margin || edge.Last - t <= margin))
                {
                    continue; // past the edge's end, at a corner
                }
                double d = projection.Distance(k);
                if (d < nearest)
                {
                    (nearest, hints[i]) = (d, t);
                }
            }
            if (edge.Closed)
            {
                // A closed edge's seam: its ends are points of it like any other
                foreach (double t in new[] { edge.First, edge.Last })
                {
                    double d = p.DistanceTo(edge.Curve.EvalD0(t));
                    if (d < nearest)
                    {
                        (nearest, hints[i]) = (d, t);
                    }
                }
            }
            if (nearest < double.MaxValue && (best is not { } known || nearest < known.Distance))
            {
                best = (nearest, edge.Tolerance, i, hints[i]);
            }
        }

        // Nearer an end of an edge that isn't closed than any foot inside: past the edges' ends, at a corner, not looked at
        // (another edge's foot further off isn't this point's)
        foreach (EdgeCurve edge in edges.Where(static e => !e.Closed))
        {
            foreach (double t in new[] { edge.First, edge.Last })
            {
                if (best is not { } known || p.DistanceTo(edge.Curve.EvalD0(t)) < known.Distance - Precision.Confusion())
                {
                    return null;
                }
            }
        }
        return best;
    }

    private static EdgeCurve Line(Point3D a, Point3D b, double from = 0)
    {
        var direction = new Direction3D(new Vector3D(a, b));
        return new EdgeCurve(new LineCurve3D(new Line3D(a.Translated(-from * new Vector3D(direction)), direction)), from, from + a.DistanceTo(b), false, 1e-7, [], null!);
    }

    private static EdgeCurve Arc(Frame3D frame, double radius, double first, double last, bool closed = false) =>
        new(new CircleCurve3D(new Circle3D(frame, radius)), first, last, closed, 2e-7, [], null!);

    // As EdgeCurve.Of gives it: the basis is the curve's own, some of the curves trimmed ones
    private static EdgeCurve[] Finished(IEnumerable<EdgeCurve> edges, bool trimmed) =>
        [.. edges.Select((e, i) => e with { Basis = e.Curve, Curve = trimmed && i % 2 == 0 ? new TrimmedCurve3D(e.Curve, e.First, e.Last) : e.Curve })];

    // A rounded rectangle's sides and corners, in a frame, in an order of its own
    private static List<EdgeCurve> RoundedRim(Random random, Frame3D frame, double w, double h, double r)
    {
        Vector3D x = new(frame.XDirection), y = new(frame.YDirection);
        Point3D At(double u, double v) => frame.Origin.Translated((u * x) + (v * y));
        double shift = 10 * random.NextDouble() - 5;
        var edges = new List<EdgeCurve>
        {
            Line(At(r, 0), At(w - r, 0), shift), Line(At(w, r), At(w, h - r)), Line(At(w - r, h), At(r, h), -shift), Line(At(0, h - r), At(0, r)),
        };
        (double U, double V, double From)[] corners = [(w - r, r, 1.5), (w - r, h - r, 0), (r, h - r, 0.5), (r, r, 1)];
        foreach ((double u, double v, double from) in corners)
        {
            edges.Add(Arc(new Frame3D(At(u, v), frame.ZDirection, frame.XDirection), r, from * Math.PI, (from + 0.5) * Math.PI));
        }
        return [.. edges.OrderBy(_ => random.Next())];
    }

    private static BSplineCurve3D Spline(Random random, Point3D from, double size) =>
        new(NCollection_Array1<Point3D>.From([.. Enumerable.Range(0, 7).Select(i => from.Translated(new Vector3D(i * size / 6, size * random.NextDouble() / 3, size * random.NextDouble() / 3)))]),
            NCollection_Array1<double>.From([0.0, 1, 2, 3, 4]), NCollection_Array1<int>.From([4, 1, 1, 1, 4]), 3);

    private static bool Same(double a, double b) => BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);

    [Fact]
    public void The_feet_are_to_the_bit_those_of_asking_every_edge()
    {
        int asked = 0, found = 0, followed = 0;
        for (int seed = 0; seed < 600; seed++)
        {
            var random = new Random(seed);
            double scale = Math.Pow(10, random.Next(-2, 4)), away = random.Next(4) == 0 ? 1e5 * scale : 10 * scale;
            double U() => (2 * random.NextDouble()) - 1;
            var normal = random.Next(2) == 0 ? new Direction3D(0, 0, 1) : new Direction3D(U(), U(), U() + 1.5);
            var frame = new Frame3D(new Point3D(away * U(), away * U(), away * U()), normal);
            Vector3D x = new(frame.XDirection), y = new(frame.YDirection), z = new(normal);
            double w = scale * (2 + (8 * random.NextDouble())), h = scale * (2 + (4 * random.NextDouble())), r = scale * (0.05 + (0.9 * random.NextDouble()));
            double d = scale * (0.02 + (0.9 * random.NextDouble()));
            List<EdgeCurve> chain = RoundedRim(random, frame, w, h, r);
            switch (seed % 6)
            {
                case 1: // two sides alone: every edge has a foot inside, and is followed, one of them far off
                    chain = [.. chain.Where(static e => e.Curve is LineCurve3D).OrderBy(e => Math.Abs(new Vector3D(((LineCurve3D)e.Curve).Line.Direction).Dot(x))).Skip(2)];
                    break;
                case 2: // two whole rounds, one inside the other, or one and an arc of more than half a round
                    chain = [Arc(frame, w, 0, 2 * Math.PI, true), Arc(frame, w + (3 * d), 0.3, 0.3 + (random.Next(2) == 0 ? 4.5 : 2 * Math.PI), false)];
                    break;
                case 3: // with a spline
                    chain.Insert(random.Next(chain.Count), new EdgeCurve(Spline(random, frame.Origin, w), 0, 4, false, 1e-7, [1, 2, 3], null!));
                    break;
                case 4: // open: a corner left out
                    chain.RemoveAt(random.Next(chain.Count));
                    break;
            }
            EdgeCurve[] edges = Finished(chain, random.Next(2) == 0);
            var feet = new ChamferMeet.EdgeFeet(edges);
            for (int contact = 0; contact < 3; contact++)
            {
                feet.Restart();
                double[] hints = [.. edges.Select(static _ => double.NaN)];
                double near = random.Next(3) == 0 ? 1e-9 * d : random.Next(2) == 0 ? 2e-3 * d : 100 * w;

                // Along the rim, the distance inside it or below it; or along one side; with a jump now and then, as where a peak is refined
                double start = random.NextDouble(), run = random.Next(2) == 0 ? 1 : 0.1;
                bool below = random.Next(2) == 0;
                for (int i = 0; i < 65; i++)
                {
                    double s = random.Next(12) == 0 ? random.NextDouble() : (start + (run * i / 64)) % 1;
                    double angle = 2 * Math.PI * s;
                    double inset = below ? 0 : d, u, v;
                    if (seed % 6 == 2)
                    {
                        (u, v) = ((w - inset) * Math.Cos(angle), (w - inset) * Math.Sin(angle));
                    }
                    else
                    {
                        double along = 4 * s, t = along % 1;
                        (u, v) = (int)along switch { 0 => (w * t, inset), 1 => (w - inset, h * t), 2 => (w * (1 - t), h - inset), _ => (inset, h * (1 - t)) };
                    }
                    double wobble = random.Next(5) == 0 ? 1e-2 * d * U() : 0;
                    Point3D p = frame.Origin.Translated((u * x) + (v * y) + (((below ? -d : 0) + wobble) * z));
                    bool wasFollowed = hints.All(static t => !double.IsNaN(t));
                    var expected = EveryEdge(p, edges, hints, d, near);
                    var actual = feet.Nearest(p, d, near);
                    asked++;
                    Assert.Equal(expected is null, actual is null);
                    if (expected is { } e && actual is { } a)
                    {
                        found++;
                        followed += wasFollowed ? 1 : 0;
                        Assert.True(Same(e.Distance, a.Distance) && Same(e.Foot, a.Foot) && Same(e.Tolerance, a.Tolerance) && e.Edge == a.Edge,
                                    $"seed {seed}, contact {contact}, point {i}: {e} by every edge, {a}");
                    }
                }
            }
        }
        Assert.True(found > asked / 3 && followed > 5000, $"{found} feet of {asked} points, {followed} where every edge could be followed");
    }

    // A point nearly on an arc's axis, out of its plane, with a line further than the arc by less than two parts in a billion:
    // taken as a difference of squares, its distance from the axis put the arc past the line
    [Theory]
    [InlineData(1.0)]
    [InlineData(50.0)]
    [InlineData(1000.0)]
    public void The_feet_beside_an_arcs_axis_are_those_of_asking_every_edge(double radius)
    {
        var origin = new Point3D(0, 0, 0);
        int found = 0;
        for (int seed = 0; seed < 5000; seed++)
        {
            var random = new Random(seed);
            double U() => (2 * random.NextDouble()) - 1;
            var axis = new Direction3D(U(), U(), U() + 1.2);
            var frame = new Frame3D(origin, axis);
            Vector3D x = new(frame.XDirection), y = new(frame.YDirection), z = new(axis);
            double height = radius * (0.3 + (3 * random.NextDouble()));
            double off = 1.1e-7 + (height * 1.6e-8 * random.NextDouble() * (random.Next(3) + 1)), angle = 1 + (4 * random.NextDouble());
            Point3D p = origin.Translated((off * Math.Cos(angle) * x) + (off * Math.Sin(angle) * y) + (height * z));
            double nearest = Math.Sqrt(((radius - off) * (radius - off)) + (height * height));
            Point3D q = p.Translated(nearest * (1 + (2e-9 * random.NextDouble())) * z);
            EdgeCurve[] edges = Finished([Line(q.Translated(-radius * x), q.Translated(radius * x)), Arc(frame, radius, angle - 1, angle + 1)], false);
            var feet = new ChamferMeet.EdgeFeet(edges);
            feet.Restart();
            double[] hints = [double.NaN, double.NaN];
            for (int i = 0; i < 2; i++)
            {
                var expected = EveryEdge(p, edges, hints, nearest, 1e-3 * radius);
                var actual = feet.Nearest(p, nearest, 1e-3 * radius);
                Assert.Equal(expected is null, actual is null);
                if (expected is { } e && actual is { } a)
                {
                    found++;
                    Assert.True(Same(e.Distance, a.Distance) && Same(e.Foot, a.Foot) && Same(e.Tolerance, a.Tolerance) && e.Edge == a.Edge,
                                $"seed {seed}, point {i}: {e} by every edge, {a}");
                }
            }
        }
        Assert.True(found > 9000, $"{found} feet of 10000 points");
    }

    [Fact]
    public void Measuring_the_contacts_round_a_rim_asks_little_memory()
    {
        // A box's top round its filleted corners: one chain of eight edges, sixteen contacts. Asking every edge at every point
        // took 8.0 MB
        Shape box = Solid.Box(40, 30, 30).Value.Shape;
        box = box.Fillet([.. box.AllEdges().Where(static e => e.AllVertices() is { Length: 2 } v && Math.Abs(v[0].Point.Z - v[1].Point.Z) > 1)], 1.7).Value.Shape;
        Edge[] rim = [.. box.AllEdges().Where(static e => e.AllVertices().All(static v => v.Point.Z > 29.9))];
        Assert.Equal(8, rim.Length);
        EdgeChamfer[] specs = [.. rim.Select(static e => EdgeChamfer.Symmetric(e, 1.4))];
        var chamfer = new MakeChamfer(box);
        foreach (Edge edge in rim)
        {
            chamfer.Add(1.4, edge);
        }
        chamfer.Build();
        Assert.True(ChamferMeet.ContactsOff(chamfer, specs, new Face[specs.Length], out _) <= 0);
        long before = GC.GetAllocatedBytesForCurrentThread();
        ChamferMeet.ContactsOff(chamfer, specs, new Face[specs.Length], out double worst);
        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.True(worst < 1e-9, $"{worst}");
        Assert.True(bytes < 1_000_000, $"{bytes} bytes");
    }
}
