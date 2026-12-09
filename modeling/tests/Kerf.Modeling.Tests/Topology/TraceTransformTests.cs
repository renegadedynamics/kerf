// What a step made is traced in that step's object after a transformation that keeps the step and builds new geometry
// (a mirror, a scale, a turn with transform, a clean; decision 2757): Trace had answered none there, though "made by"
// said the object made it.
using Kerf.Geometry;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class TraceTransformTests
{
    private static bool Near(double a, double b) => Math.Abs(a - b) < 1e-6;

    private static Part Rounded()
    {
        Part box = new Box(40, 30, 10);
        return Ops.Fillet(box, box.Edges().Where(e => Near(e.Center().Z, 5)).ToList(), 1).Value;
    }

    public static TheoryData<string> Transforms => ["mirror", "scale", "rotate", "clean"];

    private static Part Transform(Part p, string how) => how switch
    {
        "mirror" => p.Mirrored(Frame3D.XY.Offset(20)),
        "scale" => p.Scaled(1.5),
        "rotate" => p.Rotated(Axis3D.ZAxis, Angle.FromDegrees(30), transformGeometry: true),
        "clean" => p.Clean(),
        _ => throw new ArgumentOutOfRangeException(nameof(how)),
    };

    // Every vertex, edge and face the object's step made alone traces to itself in that object, and to what it was in the
    // object before the transformation
    private static void TracesInItsOwnObject(Part before, Part after)
    {
        var faces = after.FacesMadeBy(after).Value;
        Assert.NotEmpty(faces);
        foreach (var f in faces)
            Assert.True(Assert.Single(after.Trace(f, after).Value).IsSame(f));
        foreach (var e in after.EdgesMadeBy(after).Value)
            Assert.True(Assert.Single(after.Trace(e, after).Value).IsSame(e));
        foreach (var v in after.VerticesMadeBy(after).Value)
            Assert.True(Assert.Single(after.Trace(v, after).Value).IsSame(v));
        // The object before is the same step: what it made is still found there, as it was
        var beforeFaces = before.Faces();
        foreach (var f in faces)
            Assert.Contains(after.Trace(f, before).Value, g => beforeFaces.Any(b => b.IsSame(g)));
    }

    [Theory]
    [MemberData(nameof(Transforms))]
    public void WhatTheStepMadeIsTracedAfterATransformation(string how)
    {
        var rounded = Rounded();
        TracesInItsOwnObject(rounded, Transform(rounded, how));
    }

    [Fact]
    public void TheReviewsRepro()
    {
        Part mirrored = Rounded().Mirrored(Frame3D.XY.Offset(20));
        var f = mirrored.FacesMadeBy(mirrored).Value[0];
        Assert.True(Assert.Single(mirrored.Trace(f, mirrored).Value).IsSame(f));
    }

    [Fact]
    public void AChainOfTransformationsTracesAtEveryStep()
    {
        var rounded = Rounded();
        var mirrored = rounded.Mirrored(Frame3D.XY.Offset(20));
        var scaled = mirrored.Scaled(1.5);
        var turned = scaled.Rotated(Axis3D.ZAxis, Angle.FromDegrees(30), transformGeometry: true);
        var cleaned = turned.Clean();
        Part[] chain = [rounded, mirrored, scaled, turned, cleaned];
        for (int i = 1; i < chain.Length; i++)
            TracesInItsOwnObject(chain[i - 1], chain[i]);
        // The last traces back to every object of the step on the way
        foreach (var f in cleaned.FacesMadeBy(cleaned).Value)
            foreach (var earlier in chain)
                Assert.Single(cleaned.Trace(f, earlier).Value);
        // What the box made is still the box's, traced to the box
        Part box = new Box(40, 30, 10);
        var fromBox = Ops.Fillet(box, box.Edges().Where(e => Near(e.Center().Z, 5)).ToList(), 1).Value.Mirrored(Frame3D.XY.Offset(20));
        foreach (var f in fromBox.FacesMadeBy(box).Value)
            Assert.Single(fromBox.Trace(f, box).Value);
    }

    [Fact]
    public void AJoinAfterATransformationTracesInTheTransformedObject()
    {
        var mirrored = Rounded().Mirrored(Frame3D.XY.Offset(20));
        Part joined = mirrored + Placement.Translation(0, 0, 40) * new Box(10, 10, 10);
        var rounds = joined.FacesMadeBy(mirrored).Value;
        Assert.NotEmpty(rounds);
        var mirroredFaces = mirrored.Faces();
        foreach (var f in rounds)
            Assert.Contains(joined.Trace(f, mirrored).Value, g => mirroredFaces.Any(m => m.IsSame(g)));
    }
}
