// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A weak shape gives its shape back while something else holds the shape's data, and nothing once nothing does
/// (decision 2756: Kerf.Modeling holds where a part's sub-shapes came from so).
/// </summary>
public class WeakShapeTests
{
    [Fact]
    public void WhileTheShapeIsHeldItIsGivenBackAsItWasNamed()
    {
        Shape box = Solid.Box(10, 10, 10).Value.Shape;
        var face = box.AllFaces()[0].AsShape()
            .Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(5, 0, 0)))).Reversed();
        var weak = new WeakShape(face);
        Assert.True(weak.TryGetShape(out var back));
        Assert.True(back.IsSameAndOriented(face));   // the same data, placement and orientation
        GC.KeepAlive(box);
    }

    // A weak shape of a box no one else holds
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static WeakShape OfALostBox() => new(Solid.Box(10, 10, 10).Value.Shape);

    [Fact]
    public void OnceNothingHoldsItNothingIsGiven()
    {
        var weak = OfALostBox();
        for (int i = 0; i < 3; i++)
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
        }
        Assert.False(weak.TryGetShape(out var shape));
        Assert.True(shape.IsDefault);
    }

    [Fact]
    public void ANullShapeNamesNothing()
    {
        Assert.False(new WeakShape(new Shape()).TryGetShape(out var shape));
        Assert.True(shape.IsDefault);
        Assert.False(default(WeakShape).TryGetShape(out _));
    }
}
