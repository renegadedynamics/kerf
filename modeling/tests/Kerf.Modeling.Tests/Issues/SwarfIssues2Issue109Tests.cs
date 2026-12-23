// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Primitives = Kerf.Construction.Primitives;
using ShapeFactory = Kerf.Construction.ShapeFactory;

namespace Kerf.Modeling.Tests.Issues;

/// <summary>GitHub issue 109: solids whose openings face each other (decision 82903).</summary>
public class SwarfIssues2Issue109Tests
{
    [Fact]
    public void A_cylinder_without_a_face_has_no_volume()
    {
        var cylinder = Primitives.Cylinder(4, 10).Value.Shape;
        var said = new List<string>();
        foreach (var missing in cylinder.Faces())
        {
            var open = (Shape)Solid.Create([Shell.Create(cylinder.Faces().Where(f => !f.IsSame(missing)).ToArray())]);
            var volume = MeasureOperations.IntegrateVolume(open, null);
            said.Add(volume.IsSuccess ? $"volume {volume.Value}" : volume.Error!.Code.ToString());
        }
        Assert.All(said, s => Assert.Equal("measurement.accuracy-unconfirmed", s));
    }

    private static Shape Open(Shape solid, Func<Face, bool> kept) => Solid.Create([Shell.Create(solid.Faces().Where(kept).ToArray())]);

    private static string Volume(Shape shape)
    {
        var volume = MeasureOperations.IntegrateVolume(shape, null);
        var mass = shape.Measure(Dimension.Volume);
        Assert.Equal(volume.IsSuccess, mass.IsSuccess);
        return volume.IsSuccess ? volume.Value.ToString("F6", System.Globalization.CultureInfo.InvariantCulture) : volume.Error!.Code.ToString();
    }

    // Openings that face each other cancel in the figure's dependence on the point it is taken about
    [Fact]
    public void Solids_open_at_two_ends_that_face_each_other_have_no_volume()
    {
        const string Unknown = "measurement.accuracy-unconfirmed";
        Shape box = Primitives.Box(10, 20, 30).Value.Shape, cylinder = Primitives.Cylinder(4, 10).Value.Shape;
        var faces = box.Faces();
        for (int i = 0; i < faces.Count; i++)
            for (int j = i + 1; j < faces.Count; j++)
                Assert.Equal(Unknown, Volume(Open(box, f => !f.IsSame(faces[i]) && !f.IsSame(faces[j]))));
        // Only two opposite sides left, and a pipe without its ends
        foreach (var kept in faces)
            Assert.Equal(Unknown, Volume(Open(box, f => Math.Abs(f.NormalAt().Dot(kept.NormalAt())) > 0.9)));
        Assert.Equal(Unknown, Volume(Open(cylinder, f => f.Area > 100)));
        // A thin plate, small and large, without its edge
        foreach (double size in new[] { 1e-2, 1, 1e3 })
        {
            Shape plate = Primitives.Cylinder(size, 1e-2 * size).Value.Shape;
            Assert.Equal(Unknown, Volume(Open(plate, f => f.Area > size * size)));
        }
        // A dome whose one edge has one vertex; the disc it stood on, flat, holds nothing
        foreach (double size in new[] { 1e-2, 1, 1e3 })
            foreach (var turn in new[] { Placement.Identity, Placement.Translation(3 * size, 4 * size, 5 * size) * Placement.Rotation(Angle.FromDegrees(20), Angle.FromDegrees(30), Angle.FromDegrees(40)) })
            {
                Shape cap = (new Sphere(5 * size) & Placement.Translation(-8 * size, 0, 0) * new Box(10 * size, 20 * size, 20 * size)).Moved(turn).Shape;
                Assert.Equal(2, cap.Faces().Count);
                Face dome = cap.Faces().MaxBy(f => f.Area), disc = cap.Faces().MinBy(f => f.Area);
                Assert.Single(dome.Vertices());
                Assert.Equal(Unknown, Volume(Open(cap, f => f.IsSame(dome))));
                Assert.Equal(0, MeasureOperations.IntegrateVolume(Open(cap, f => f.IsSame(disc)), null).Value / (size * size * size), 1e-9);
            }
        // A sound solid beside two faces that face each other
        var loose = Open(cylinder, f => f.Area < 100).Faces().Select(f => (Shape)f.Moved(Placement.Translation(50, 0, 0)));
        Assert.Equal(Unknown, Volume(Compound.Create([box, .. loose])));
    }

    // Faces that meet without sharing their edges do close
    [Fact]
    public void Solids_whose_faces_meet_unshared_keep_their_volume()
    {
        foreach (double size in new[] { 1e-2, 1, 1e3 })
        {
            Shape box = Primitives.Box(size, 2 * size, 3 * size).Value.Shape;
            // Each face its own copy, so no edge is shared
            var faces = box.Faces().Select(f => (Face)ShapeTransforms.Apply(f, Transform3D.Translation(new Vector3D(0, 0, 0))).Shape).ToArray();
            Assert.Equal(1, MeasureOperations.IntegrateVolume((Shape)Solid.Create([Shell.Create(faces)]), null).Value / (6 * size * size * size), 1e-9);
            // Two of them apart by less than what the figure is held to
            var near = faces.Select((f, i) => i == 0 ? f.Moved(Placement.Translation(1e-8 * size, 1e-8 * size, 1e-8 * size)) : f).ToArray();
            Assert.Equal(1, MeasureOperations.IntegrateVolume((Shape)Solid.Create([Shell.Create(near)]), null).Value / (6 * size * size * size), 1e-6);
        }
        // A pipe's side whose seam is turned from its lids', and in two halves whose edges end elsewhere
        Shape cylinder = Primitives.Cylinder(4, 10).Value.Shape;
        var lids = cylinder.Faces().Where(f => f.Area < 100).ToArray();
        var side = new CylindricalSurface(new CoordinateSystem(Frame3D.XY), 4);
        double low = lids.Min(f => f.Center().Z), high = low + 10;
        foreach (double[] cuts in new[] { new[] { 1.0, 1 + 2 * Math.PI }, [0.5, 2.5, 0.5 + 2 * Math.PI] })
        {
            var sides = cuts.Zip(cuts.Skip(1)).Select(c => ShapeFactory.FromSurface(side, (new Interval(c.First, c.Second), new Interval(low, high)), checkResult: true).Value);
            Assert.Equal(160 * Math.PI, MeasureOperations.IntegrateVolume((Shape)Solid.Create([Shell.Create([.. lids, .. sides])]), null).Value, 1e-6);
        }
        // Flat, one disc up and one down: nothing in it about any point, open or not. Both up, it depends on the point
        Face beside = lids[0].Moved(Placement.Translation(20, 0, 0));
        Assert.Equal(0, MeasureOperations.IntegrateVolume((Shape)Solid.Create([Shell.Create([lids[0], (Face)((Shape)beside).Reversed()])]), null).Value, 1e-9);
        Assert.Equal("measurement.accuracy-unconfirmed", Volume(Solid.Create([Shell.Create([lids[0], beside])])));
    }

    private static Face Copied(Face face, Vector3D by) => (Face)ShapeTransforms.Apply(face, Transform3D.Translation(by)).Shape;

    private static Shape Unsewn(Shape solid, Func<int, Vector3D> by) =>
        Solid.Create([Shell.Create(solid.Faces().Select((f, i) => Copied(f, by(i))).ToArray())]);

    // Faces a little further apart than their edges' tolerances leave a slit between them, not a hole
    [Fact]
    public void A_slit_is_judged_by_its_width()
    {
        Part block = new Box(10, 20, 30);
        foreach (Part part in new[] { block, block.Fillet(block.Edges().Take(1), 2), (Part)new Cone(5, 2, 12) })
        {
            double exact = part.Volume;
            for (int moved = 0; moved < part.Faces().Count; moved++)
                foreach (double gap in new[] { 1e-6, 5e-6 })
                {
                    var figure = MeasureOperations.IntegrateVolume(Unsewn(part.Shape, i => i == moved ? new Vector3D(gap, -gap, gap) * 0.6 : default), null);
                    Assert.True(figure.IsSuccess, $"face {moved} off by {gap}: {figure.Error?.Message}");
                    Assert.Equal(1, figure.Value / exact, 1e-6 * 3);
                }
        }
        // Too wide for the figure to be right to 1e-6: refused, by its own size, and a caller who asks for less has the figure
        Shape box = block.Shape;
        Shape open = Unsewn(box, i => i == 0 ? box.Faces()[0].NormalAt() * 1e-3 : default);
        var refused = MeasureOperations.IntegrateVolume(open, null);
        Assert.False(refused.IsSuccess);
        double said = double.Parse(refused.Error!.Message.Split("up to ")[1].TrimEnd('.'), System.Globalization.CultureInfo.InvariantCulture);
        double error = Math.Abs(MeasureOperations.IntegrateVolume(open, new MassOptions { Tolerance = 1e-3 }).Value - 6000);
        Assert.InRange(said, error, 10 * error);
        // Not where a face is missing
        Shape lids = Open(Primitives.Cylinder(4, 10).Value.Shape, f => f.Area < 100);
        Assert.False(MeasureOperations.IntegrateVolume(lids, new MassOptions { Tolerance = 1e-2 }).IsSuccess);
        // A long narrow slot without its walls is a hole, though its sides are as near each other as a slit's
        Part slotted = new Box(100, 100, 10) - (Part)new Box(50, 0.04, 20);
        Assert.Equal("measurement.accuracy-unconfirmed", Volume(Open(slotted.Shape, f => f.Area > 900)));
    }

    // The curved edges of faces never sewn: each with its twin, or cut elsewhere on the other face
    [Fact]
    public void Curved_faces_never_sewn_keep_their_volume()
    {
        Part plate = new Box(50, 50, 10);
        for (int i = 0; i < 9; i++)
            plate -= Placement.Translation(-15 + 15 * (i % 3), -15 + 15 * (i / 3), 0) * (Part)new Cylinder(2 + 0.3 * i, 20);
        Assert.Equal(1, MeasureOperations.IntegrateVolume(Unsewn(plate.Shape, _ => default), null).Value / plate.Volume, 1e-9);
        // One hole without its wall
        Face wall = plate.Faces().Where(f => f.Area < 400).MinBy(f => f.Area);
        Assert.Equal("measurement.accuracy-unconfirmed", Volume(Open(Unsewn(plate.Shape, _ => default), f => Math.Abs(f.Area - wall.Area) > 1e-6)));
    }
}
