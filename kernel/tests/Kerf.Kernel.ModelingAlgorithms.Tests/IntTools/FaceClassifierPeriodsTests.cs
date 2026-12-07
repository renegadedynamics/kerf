// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine;
using Kerf.Geometry;
using Kerf.Topology;
using EngineFuse = Kerf.Engine.Booleans.Api.Fuse;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The face classifier tries a point at no more than 64 periods of a periodic surface (decision 5905): a hemisphere of radius
/// 100 fused with its copy moved 1e-4 along (1, 1, 0), its crossings held apart (decision 2276), made a face whose curves
/// spanned 1.7e9 turns of its sphere, and the classifier stepped a point through each, for hours, past any cancellation (on
/// the base too; review 1 of lane U5).
/// </summary>
public class FaceClassifierPeriodsTests
{
    [Fact]
    public async Task A_face_spanning_billions_of_turns_is_classified_in_bounded_time()
    {
        Shape sphere = Solid.Sphere(100).Value.Shape;
        Shape hemisphere = BooleanOperations.Cut([sphere], [Solid.Box(new Point3D(0, -200, -200), new Point3D(200, 200, 200)).Value.Shape]).Value.Shape;
        Shape moved = hemisphere.Transformed(Transform3D.Translation(new Vector3D(1e-4, 1e-4, 0) / Math.Sqrt(2))).Value.Shape;
        var fuse = new EngineFuse();
        var arguments = new NCollection_List<Shape>();
        arguments.Append(hemisphere);
        var tools = new NCollection_List<Shape>();
        tools.Append(moved);
        fuse.SetArguments(arguments);
        fuse.SetTools(tools);
        fuse.SetNonDestructive(true);
        fuse.SetCrossingsApart(10, true, false);
        Task build = Task.Run(() => fuse.Build());
        Assert.Same(build, await Task.WhenAny(build, Task.Delay(TimeSpan.FromSeconds(120))));
    }
}
