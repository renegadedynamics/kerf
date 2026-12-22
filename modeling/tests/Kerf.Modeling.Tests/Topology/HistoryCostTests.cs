// What a part keeps for its history (decision 2756): who made each sub-shape is shared between the sub-shapes credited
// alike, and where a sub-shape came from is held weakly, so a part doesn't keep the geometry its steps rebuilt, while
// Trace, asked with a maker that holds it, answers as before.
using System.Runtime.CompilerServices;
using Kerf.Geometry;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class HistoryCostTests
{
    private static bool Near(double a, double b) => Math.Abs(a - b) < 1e-6;

    // A plate drilled and its hole's rim rounded, three times: the plate's top is rebuilt by every step
    private static Part Drilled(Part plate)
    {
        Part p = plate;
        for (int i = 0; i < 3; i++)
        {
            double x = -20 + 20 * i;
            p -= Placement.Translation(x, 0, 0) * new Cylinder(2, 12);
            var rim = p.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && Near(e.Center().Z, 5) && Math.Abs(e.Center().X - x) < 2.5).ToList();
            p = Ops.Fillet(p, rim, 0.5).Value;
        }
        return p;
    }

    // The final part, and the plate's top face held weakly; the plate and every step between are let go
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (Part Final, WeakReference Top) DrilledAndLetGo()
    {
        var plate = new Box(60, 40, 10);
        var top = plate.Faces().Single(f => Near(f.Center().Z, 5));
        return (Drilled(plate), new WeakReference(top.AsShape().TShape()));
    }

    private static void Collect()
    {
        for (int i = 0; i < 3; i++)
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
        }
    }

    [Fact]
    public void APartDoesntKeepTheFacesItsStepsRebuilt()
    {
        var (final, top) = DrilledAndLetGo();
        Collect();
        // The plate's top was rebuilt by each cut and fillet: only where it came from named it, and that holds it weakly
        Assert.False(top.IsAlive);
        // Still the plate's: who made it is kept whole
        var credit = final.Lineage!.CreditOf(final.Faces().Single(f => Near(f.Center().Z, 5)));
        Assert.Equal("Box", Assert.Single(credit.Makers).Name);
        Assert.True(credit.IsKnown);
        Assert.Empty(credit.Origins);   // the face it came from has gone, so no maker anyone holds can have it
        GC.KeepAlive(final);
    }

    [Fact]
    public void TraceFindsWhatTheMakerStillHolds()
    {
        var plate = new Box(60, 40, 10);
        var final = Drilled(plate);
        Collect();
        // Everything between has gone; the plate, held, still has its top, so the trace finds it
        var top = final.Faces().Single(f => Near(f.Center().Z, 5));
        var traced = final.Trace(top, plate);
        Assert.True(traced.IsSuccess, traced.Error?.Message);
        Assert.True(Assert.Single(traced.Value).IsSame(plate.Faces().Single(f => Near(f.Center().Z, 5))));
        // And each of the plate's top edges, rebuilt by none of the steps, is itself
        foreach (var edge in final.Edges().Where(e => e.GeometryKind == GeometryKind.Line && Near(e.Center().Z, 5)))
            Assert.True(Assert.Single(final.Trace(edge, plate).Value).IsSame(edge));
    }

    [Fact]
    public void SubShapesCreditedAlikeShareOneCredit()
    {
        var plate = new Box(60, 40, 10);
        var final = Drilled(plate);
        // The plate's twelve edges are all the plate's, and kept as one credit
        var read = final.Lineage!.Reader();
        var edges = final.Edges().Where(e => e.Center() is var c && (Near(Math.Abs(c.X), 30) || Near(Math.Abs(c.Y), 20))).ToList();
        Assert.Equal(12, edges.Count);
        var sets = edges.Select(e => read(e).Set).Distinct().ToList();
        Assert.Same(plate.Lineage!.Step.Own, Assert.Single(sets));
    }

    // A plate with a hundred holes, their rims rounded: a part of some three thousand tracked sub-shapes, and its maker
    private static (Part Plate, Part Rounded) Holed()
    {
        Part p = new Box(110, 110, 10);
        var holes = new GridPlacements(10, 10, 10, 10) * new Cylinder(2, 12);
        Part tool = holes[0];
        for (int k = 1; k < holes.Count; k++)
            tool += holes[k];
        p -= tool;
        var rims = p.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && Near(e.Center().Z, 5)).ToList();
        return (p, Ops.Fillet(p, rims, 0.5).Value);
    }

    [Fact]
    public void AQueryCostsALookupASubShapeNotAnIndexOfTheWholePart()
    {
        // The review's case (decision 2756): each query had indexed every sub-shape of the part again, about seven times
        // what it cost when the lineage held a dictionary. Now each kind is indexed once, kept weakly, and made-by makes
        // nothing a sub-shape whose maker is known. The bounds are about twice what the base allocated
        var (plate, rounded) = Holed();
        var faces = rounded.Faces();
        int subs = rounded.Faces().Count + rounded.Edges().Count + rounded.Vertices().Count;
        _ = rounded.FacesMadeBy(plate);
        _ = rounded.Trace(faces[0], plate);
        long a0 = GC.GetAllocatedBytesForCurrentThread();
        for (int q = 0; q < 10; q++)
            Assert.True(rounded.FacesMadeBy(plate).IsSuccess);
        long a1 = GC.GetAllocatedBytesForCurrentThread();
        for (int q = 0; q < 10; q++)
            Assert.True(rounded.Trace(faces[q], plate).IsSuccess);
        long a2 = GC.GetAllocatedBytesForCurrentThread();
        Assert.InRange((a1 - a0) / 10, 0, 1024L * faces.Count);
        Assert.InRange((a2 - a1) / 10, 0, 160L * subs);
    }
}
