// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;
using Primitives = Kerf.Construction.Primitives;

namespace Kerf.Modeling.Tests.Issues;

/// <summary>GitHub issue 110: placements that mirror (decision 3659).</summary>
public class SwarfIssues2Issue110Tests
{
    [Fact]
    public void A_mirrored_solid_has_the_volume_its_mesh_has()
    {
        var box = Primitives.Box(10, 20, 30).Value.Shape;
        var mirror = Placement.FromTransform(Transform3D.FromValues(-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0));
        var mirrored = box.Moved(mirror);
        Assert.Equal((6000.0, 6000.0), (Math.Round(new Part(mirrored).Volume, 6), Math.Round(MeshVolume(mirrored), 6)));
    }

    private static readonly Placement Mirror = Placement.FromTransform(Transform3D.Mirror(new Frame3D(new Point3D(1, 2, 3), new Direction3D(1, 0.4, -0.3))));

    private static void Sound(Shape shape, double volume, double area)
    {
        Assert.True(shape.IsValid);
        Assert.Equal(volume, MeasureOperations.IntegrateVolume(shape, null).Value, 1e-6 * volume);
        Assert.Equal(area, shape.Area, 1e-6 * area);
        Assert.Equal(volume, MeshVolume(shape), 1e-2 * volume);
    }

    [Fact]
    public void A_mirroring_placement_gives_a_sound_solid_by_every_way_in()
    {
        Part made = new Box(10, 20, 30) - Placement.Translation(3, 4, 10) * new Cylinder(2, 15);
        made = made.Fillet(made.Edges().Take(1), 1);
        Shape solid = made.Shape;
        double volume = made.Volume, area = solid.Area;
        var place = Placement.Translation(5, 6, 7) * Placement.Rotation(Angle.FromDegrees(20), Angle.FromDegrees(30), Angle.FromDegrees(40));
        Shape placed = solid.Moved(place);
        foreach (Shape mirrored in new[]
        {
            solid.Moved(Mirror), placed.Moved(Mirror), solid.Located(Mirror), placed.Located(Mirror), Mirror * solid, solid.Solids()[0].Moved(Mirror),
            made.Moved(Mirror).Shape, (Mirror * made).Shape, made.Located(Mirror).Shape, made.Moved(place).Located(Mirror).Shape,
            new Assembly([made, made.Moved(place)]).Moved(Mirror).Children[0].Shape, solid.Moved(Mirror).Moved(place), Compound.Create([solid]).Moved(Mirror),
        })
            Sound(mirrored, volume, area);
        // The same places
        Point3D centre = solid.Measure(Dimension.Volume).Value.CenterOfMass;
        foreach (Shape at in new[] { solid.Moved(Mirror), solid.Located(Mirror), placed.Located(Mirror), made.Located(Mirror).Shape, made.Moved(place).Located(Mirror).Shape })
            Assert.True(at.Measure(Dimension.Volume).Value.CenterOfMass.DistanceTo(centre.Transformed(Mirror.Transform)) < 1e-6);
        Assert.True(placed.Moved(Mirror).Measure(Dimension.Volume).Value.CenterOfMass.DistanceTo(centre.Transformed(place.Transform).Transformed(Mirror.Transform)) < 1e-6);
        // As the mirror operation gives it, and good for the next operation
        Part twin = made.Moved(Mirror);
        Assert.Equal(made.Mirrored(new Frame3D(new Point3D(1, 2, 3), new Direction3D(1, 0.4, -0.3))).Volume, twin.Volume, 1e-9 * volume);
        Part ball = Placement.Translation(new Vector3D(twin.Center().X, twin.Center().Y, twin.Center().Z)) * new Sphere(1);
        Assert.Equal(volume, (twin + ball).Volume, 1e-6 * volume);
        Assert.Equal(volume - ball.Volume, (twin - ball).Volume, 1e-6 * volume);
        // Reversed, both say inside out
        Shape reversed = solid.Moved(Mirror).Reversed();
        Assert.True(MeasureOperations.IntegrateVolume(reversed, null).Value < 0 && MeshVolume(reversed) < 0);
    }

    [Fact]
    public void Placements_that_do_not_mirror_and_shapes_without_a_side_share_their_geometry_as_before()
    {
        Shape box = Primitives.Box(10, 20, 30).Value.Shape;
        // Two mirrors are a turn
        var turn = Mirror * Placement.FromTransform(Transform3D.Mirror(new Point3D(0, 0, 0)));
        Assert.False(turn.Transform.IsNegative);
        foreach (var place in new[] { Placement.Identity, turn, Placement.Translation(1, 2, 3) })
        {
            Assert.True(box.Moved(place).SharesGeometryWith(box) && box.Located(place).SharesGeometryWith(box));
            Sound(box.Moved(place), 6000, 2200);
            Assert.True(new Part(box).Moved(place).Shape.SharesGeometryWith(box));
        }
        // Mirrored twice, one after the other, it is back
        Shape back = box.Moved(Mirror).Moved(Mirror);
        Sound(back, 6000, 2200);
        Assert.True(back.Measure(Dimension.Volume).Value.CenterOfMass.DistanceTo(box.Measure(Dimension.Volume).Value.CenterOfMass) < 1e-9);
        // An edge, a wire and a vertex have no side: a mirror is their placement
        foreach (Shape sub in new Shape[] { box.Edges()[0], box.Wires()[0], box.Vertices()[0] })
        {
            Shape moved = sub.Moved(Mirror);
            Assert.True(moved.SharesGeometryWith(sub) && moved.Placement.Transform.IsNegative);
        }
        Assert.ThrowsAny<ArgumentException>(() => box.Moved(Mirror, throwOnInvalid: true));
    }

    [Fact]
    public void A_mirrored_part_keeps_its_tags_and_what_made_its_faces()
    {
        Part box = new Box(10, 20, 30);
        Part tagged = box.WithTag("top", box.Faces().MaxBy(f => f.Center().Z));
        var flip = Placement.FromTransform(Transform3D.Mirror(new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitZ)));
        foreach (Part mirrored in new[] { tagged.Moved(flip), tagged.Located(flip), flip * tagged, tagged.Moved(Placement.Translation(1, 0, 0)).Moved(flip) })
        {
            Face top = mirrored.TaggedFace("top").Value;
            Assert.Equal(-15, top.Center().Z, 9);
            Assert.Contains(mirrored.Faces(), f => f.IsSame(top));
            Assert.Equal(-1, top.NormalAt().Z, 9);
            Assert.Equal(6, mirrored.FacesMadeBy(box).Value.Count);
        }
    }

    [Fact]
    public void Files_that_place_by_a_mirror_read_as_sound_solids()
    {
        Shape box = Primitives.Box(10, 20, 30).Value.Shape;
        // As OCCT writes a mirrored placement, and Kerf before 0.13: at the root, on a part of a compound twice, and on both
        Shape raw = box.MovedAsPlacement(Mirror);
        Shape pair = Compound.Create([raw, box.Moved(Placement.Translation(100, 0, 0)), raw.MovedAsPlacement(Placement.Translation(200, 0, 0))]);
        foreach (var (shape, solids) in new[] { (raw, 1), (raw.Reversed(), 1), (pair, 3), (pair.MovedAsPlacement(Mirror), 3), ((Shape)Compound.Create([pair]), 3) })
        {
            var read = Read(shape);
            // Reversed under its mirror it faces out as held, and is read facing in, as Moved would leave it: said (decision 79201)
            Assert.Equal(shape.Orientation == Orientation.Reversed ? ["exchange.mirror-inside"] : [], read.Diagnostics.Select(d => d.Code.Value));
            Assert.Equal(solids, read.Value.Solids().Count);
            foreach (var solid in read.Value.Solids())
                Sound(solid.Orientation == Orientation.Reversed ? solid.Reversed() : solid, 6000, 2200);
        }
        // The mirrored part placed twice is still one part
        var twice = Read(pair).Value.Solids();
        Assert.True(twice[0].SharesGeometryWith(twice[2]));
        // A face mirrored inside a shell can't be taken from its neighbours: said
        var odd = Read(Solid.Create([Shell.Create([box.Faces()[0].MovedAsPlacement(Mirror), .. box.Faces().Skip(1)])]));
        Assert.Contains(odd.Diagnostics, d => d.Code == Kerf.Exchange.ExchangeDiagnostics.MirrorInside);
        // STEP, whose placements can't mirror: written as the geometry it is
        var stream = new MemoryStream();
        Assert.True(Kerf.Exchange.Step.Write(Kerf.Exchange.ModelNode.Assembly([Kerf.Exchange.ModelNode.Part(box), Kerf.Exchange.ModelNode.Part(box.Moved(Mirror))]), stream).IsSuccess);
        var step = Importers.ImportStep(new MemoryStream(stream.ToArray())).Value;
        Assert.Equal(12000, step.Volume, 1e-6);
        // The tree's own placement mirrors
        foreach (var node in new[]
        {
            Kerf.Exchange.ModelNode.Assembly([Kerf.Exchange.ModelNode.Part(box)], placement: Mirror),
            Kerf.Exchange.ModelNode.Assembly([Kerf.Exchange.ModelNode.Assembly([Kerf.Exchange.ModelNode.Part(box)], placement: Mirror)], placement: Placement.Translation(1, 2, 3)),
        })
        {
            Sound(node.ToShape().Value, 6000, 2200);
            stream = new MemoryStream();
            Assert.True(Kerf.Exchange.Step.Write(node, stream).IsSuccess);
            var again = Importers.ImportStep(new MemoryStream(stream.ToArray())).Value;
            Assert.Equal(6000, again.Volume, 1e-6);
            Assert.True(again.Shape.Measure(Dimension.Volume).Value.CenterOfMass.DistanceTo(node.ToShape().Value.Measure(Dimension.Volume).Value.CenterOfMass) < 1e-6);
        }

        static Result<Shape> Read(Shape shape)
        {
            var data = new MemoryStream();
            Assert.True(Kerf.Exchange.Brep.Write(shape, data).IsSuccess);
            return Kerf.Exchange.Brep.Read(new MemoryStream(data.ToArray()));
        }
    }

    [Fact]
    public void An_assembly_of_wires_under_a_mirror_given_solids_keeps_its_parts_where_its_shape_is()
    {
        var curve = ModelShape.For(Primitives.Box(1, 1, 1).Value.Shape.Wires()[0]);
        Part part = Placement.Translation(30, 0, 0) * (Part)new Box(10, 20, 30);
        var flip = Placement.FromTransform(Transform3D.Mirror(new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitX)));
        var assembly = new Assembly([curve]).Moved(flip).WithChildren([part, curve]);
        Sound(assembly.Solids()[0], 6000, 2200);
        Assert.Equal(-30, assembly.Solids()[0].Center().X, 9);
        Assert.Equal(-30, (assembly.Placement * (Part)assembly.Children[0]).Center().X, 9);
        Assert.True(assembly.Children[0].Shape.IsSame(assembly.Shape.ChildShapes()[0]));
        // Wires alone keep the mirror as their placement
        Assert.True(new Assembly([curve]).Moved(flip).WithChildren([curve]).Placement.Transform.IsNegative);
    }

    [Fact]
    public void A_mirrored_assembly_shares_the_parts_it_holds_more_than_once()
    {
        Part made = new Box(10, 20, 30) - Placement.Translation(3, 4, 10) * new Cylinder(2, 15);
        made = made.WithTag("top", made.Faces().MaxBy(f => f.Center().Z));
        Part once = new Box(3, 4, 5);
        var turn = Placement.Translation(5, 6, 70) * Placement.Rotation(Angle.FromDegrees(20), Angle.FromDegrees(30), Angle.FromDegrees(40));
        var inner = new Assembly([made.Moved(Placement.Translation(0, 60, 0)), once.Moved(Placement.Translation(50, 0, 0))]).Moved(turn);
        var assembly = new Assembly([made, made.Moved(turn), inner]).Moved(Placement.Translation(1, 2, 3));
        var mirrored = assembly.Moved(Mirror);
        Solid[] before = [.. assembly.Solids()], after = [.. mirrored.Solids()];
        Assert.Equal(4, after.Length);
        for (int i = 0; i < 4; i++)
        {
            Sound(after[i], before[i].Volume, before[i].Area);
            Assert.True(after[i].Center().DistanceTo(before[i].Center().Transformed(Mirror.Transform)) < 1e-9);
            // Every face where its original's mirror image is, facing the same way
            foreach (var (f, g) in before[i].Faces().Zip(after[i].Faces()))
            {
                Assert.True(f.Center().Transformed(Mirror.Transform).DistanceTo(g.Center()) < 1e-9);
                Assert.True((f.NormalAt().Transformed(Mirror.Transform) - g.NormalAt()).Magnitude < 1e-9);
            }
        }
        // The three of one part share it; the originals don't
        Assert.True(after[0].SharesGeometryWith(after[1]) && after[0].SharesGeometryWith(after[2]) && !after[0].SharesGeometryWith(before[0]));
        // Each keeps its tag and what made its faces
        foreach (var (child, given) in new[] { (mirrored.Children[0], assembly.Children[0]), (mirrored.Children[1], assembly.Children[1]) })
        {
            Point3D top = given.TaggedFace("top").Value.Center().Transformed((Placement.Translation(-1, -2, -3) * Mirror * Placement.Translation(1, 2, 3)).Transform);
            Assert.True(child.TaggedFace("top").Value.Center().DistanceTo(top) < 1e-9);
            Assert.Contains(child.Faces(), f => f.IsSame(child.TaggedFace("top").Value));
            Assert.Equal(given.FacesMadeBy(made).Value.Count, child.FacesMadeBy(made).Value.Count);
            Assert.True(given.FacesMadeBy(made).Value.Count > 0);
        }
    }

    // Moved and Located return a shape, with nothing to carry a warning: a mirror that could only be approximated is refused,
    // where an operation with a result warns
    [Fact]
    public void A_mirror_that_would_be_an_inexact_fit_is_refused_or_warned_of_never_silent()
    {
        // A cylinder's side whose rim is, on its surface, an offset of a wavy curve, run from 1 where the edge runs from 0:
        // moving it to the edge's range takes a B-spline, and an offset curve has none that is exact
        Shape side = new Kerf.Engine.Construction.Api.Copy(Primitives.Cylinder(4, 10).Value.Shape.Faces().MaxBy(f => f.Area)).InternalShape();
        Face face = side.Faces()[0];
        Edge rim = face.Edges().First(e => e.IsClosed);
        var poles = Enumerable.Range(0, 399).Select(i => new Point2D(i * 8.0 / 398, i % 2 == 0 ? 0.0 : 0.05)).ToArray();
        double[] knots = [.. Enumerable.Range(0, 398).Select(i => i * 8.0 / 397)];
        int[] mults = [3, .. Enumerable.Repeat(1, 396), 3];
        var wavy = new OffsetCurve2D(new BSplineCurve2D([.. poles], [.. knots], [.. mults], 2), 0.02);
        var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
        builder.UpdateEdge(rim, wavy, face, 1e-7);
        builder.Range(rim, face, 1, 1 + 2 * Math.PI);

        Shell shell = Shell.Create([face]);
        Solid solid = Solid.Create([shell]);
        foreach (Func<object> mirror in new Func<object>[]
        {
            () => face.Moved(Mirror), () => face.Located(Mirror), () => shell.Moved(Mirror), () => shell.Located(Mirror),
            () => solid.Moved(Mirror), () => solid.Located(Mirror), () => ((Shape)solid).Moved(Mirror), () => ((Shape)solid).Located(Mirror),
            () => Compound.Create([solid]).Moved(Mirror), () => Compound.Create([solid]).Located(Mirror),
            () => CompositeSolid.Create([solid]).Moved(Mirror), () => CompositeSolid.Create([solid]).Located(Mirror),
        })
            Assert.Contains("use Transformed", Assert.ThrowsAny<ArgumentException>(mirror).Message);
        const string Inexact = "geometry.conversion-inexact";
        var warned = Kerf.Construction.ShapeTransforms.Transformed((Shape)solid, Mirror.Transform);
        Assert.True(warned.IsSuccess);
        Assert.Contains(warned.Diagnostics, d => d.Code.ToString() == Inexact);
        // A part made so, and data that places it so
        Assert.Contains(new Part((Shape)solid).Moved(Mirror).Warnings, d => d.Code.ToString() == Inexact);
        var data = new MemoryStream();
        Assert.True(Kerf.Exchange.Brep.Write(((Shape)solid).MovedAsPlacement(Mirror), data).IsSuccess);
        var read = Kerf.Exchange.Brep.Read(new MemoryStream(data.ToArray()));
        Assert.True(read.IsSuccess, string.Join("; ", read.Diagnostics));
        Assert.Contains(read.Diagnostics, d => d.Code.ToString() == Inexact);
    }

    // What the changelogs tell code that mirrors by a placement to write, run
    [Fact]
    public void The_upgrade_notes_do_what_they_say()
    {
        var mirror = Placement.FromTransform(Transform3D.Mirror(new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitX)));
        var p = Placement.Translation(100, 0, 0);
        // An L, so that its mirror image is told from itself: its centre is off its origin by +c or -c
        Part ell = new Box(10, 4, 4) + Placement.Translation(4, 5, 0) * (Part)new Box(2, 8, 4);
        double c = ell.Center().X;
        Assert.True(c > 0.5);
        Part part = ell.Located(Placement.Translation(30, 0, 0));
        Shape shape = part.Shape;
        static double At(Shape s) => s.Measure(Dimension.Volume).Value.CenterOfMass.X;

        Assert.True(part.Moved(mirror).Volume > 0 && MeasureOperations.IntegrateVolume(shape.Moved(mirror).Reversed(), null).Value < 0);
        Assert.Equal(-60 - c, part.Moved(mirror).Located(Placement.Identity).Center().X, 1e-9);
        Assert.Equal(-60 - c, At(shape.Moved(mirror).Located(Placement.Identity)), 1e-9);
        // Mirrored again, it is the original
        Assert.Equal(30 + c, part.Moved(mirror).Moved(mirror).Center().X, 1e-9);
        // The placement after each: a kernel shape's is the identity after Located, a part's is the one from before
        Assert.Equal((30.0, 30.0), (part.Moved(mirror).Placement.Origin.X, shape.Moved(mirror).Placement.Origin.X));
        Assert.Equal((30.0, 0.0), (part.Located(mirror).Placement.Origin.X, shape.Located(mirror).Placement.Origin.X));
        // A mirrored copy at p, and what isn't one
        Assert.Equal(100 - c, part.Located(Placement.Identity).Moved(mirror).Located(p).Center().X, 1e-9);
        Assert.Equal(100 - c, At(shape.Located(Placement.Identity).Moved(mirror).Located(p)), 1e-9);
        Assert.Equal(100 + c, part.Located(p).Center().X, 1e-9);
        Assert.Equal(-100 - c, part.Located(p).Moved(mirror).Center().X, 1e-9);
        // The mirror kept in a variable; mirrored once and moved
        Assert.Equal(-30 - c, part.Moved(mirror).Center().X, 1e-9);
        Part once = part.Moved(mirror);
        Assert.True(once.Moved(p).Shape.SharesGeometryWith(once.Moved(Placement.Translation(5, 0, 0)).Shape));
        Assert.False(shape.Moved(mirror).IsSame(shape.Moved(mirror)));

        // Sketches: which side 5 goes to, by the normal and by a direction given
        var own = Placement.FromTransform(Transform3D.Mirror(new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitZ)));
        var slanted = Placement.FromTransform(Transform3D.Mirror(new Frame3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0.3))));
        Sketch rectangle = new Rectangle(6, 4), ofFace = new Sketch(new Rectangle(6, 4).Faces()[0]);
        double Side(Sketch s, ModelExtrudeOptions? options = null) => Math.Sign(Kerf.Modeling.Operations.Extrude(s, 5, options).Value.Center().Z);
        Assert.Equal((1.0, -1.0), (Side(rectangle.Moved(mirror)), Side(rectangle.Moved(own))));
        Assert.Equal((1.0, -1.0), (Side((rectangle - new Circle(1)).Moved(mirror)), Side((rectangle - new Circle(1)).Moved(own))));
        Assert.Equal((-1.0, 1.0), (Side(ofFace.Moved(mirror)), Side(ofFace.Moved(own))));
        foreach (var sketch in new[] { rectangle, ofFace })
            foreach (var by in new[] { mirror, own, slanted })
                Assert.Equal(1, Side(sketch.Moved(by), new ModelExtrudeOptions { Direction = new Vector3D(0, 0, 1) }));

        // Held once, and twice
        var assembly = new Assembly([part, new Box(1, 1, 1).Located(Placement.Translation(30, 0, 0)), part.Moved(Placement.Translation(0, 50, 0))]).Moved(mirror);
        Assert.Equal((-30.0, 30.0), (assembly.Children[0].Placement.Origin.X, assembly.Children[1].Placement.Origin.X));
        Assert.Equal(-60, ((Part)assembly.Children[1]).Located(Placement.Identity).Center().X, 1e-9);
        // Mirrored once across its own XY plane and turned into place, so back at the origin it leans the way it did
        Assert.Equal(c, ((Part)assembly.Children[0]).Located(Placement.Identity).Center().X, 1e-9);
        Assert.Equal(-30 - c, ((Part)assembly.Children[0]).Center().X, 1e-9);
    }

    internal static double MeshVolume(Shape shape)
    {
        var mesh = Mesher.Mesh(shape, new MeshOptions { LinearDeflection = 0.01 }).Value;
        var points = mesh.ToPointArray();
        return mesh.ToPointTriangleArray().Sum(t =>
        {
            var (a, b, c) = (points[t.A], points[t.B], points[t.C]);
            return (a.X * (b.Y * c.Z - b.Z * c.Y) - a.Y * (b.X * c.Z - b.Z * c.X) + a.Z * (b.X * c.Y - b.Y * c.X)) / 6;
        });
    }
}
