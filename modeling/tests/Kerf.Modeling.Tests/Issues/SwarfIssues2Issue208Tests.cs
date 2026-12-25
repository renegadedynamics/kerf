using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit;
using static Kerf.Modeling.Operations;
using BrepFile = Kerf.Exchange.Brep;

namespace Kerf.Modeling.Tests.Issues;

/// <summary>GitHub issue 208: the centre of a compound whose faces or edges are a compound further in (decision 79204).</summary>
public class SwarfIssues2Issue208Tests
{
    private static readonly Placement Across = Placement.FromTransform(Transform3D.Mirror(Frame3D.YZ));

    private static Sketch At(double x, double y, Sketch sketch) => (Sketch)(Placement.Translation(x, y, 0) * sketch);

    private static IEnumerable<(string Name, Sketch Sketch)> Sketches()
    {
        yield return ("circle", At(20, 5, new Circle(3)));
        yield return ("triangle", At(7, -3, new RegularPolygon(4, 3)));
        yield return ("plate with a hole", At(4, 2, new Rectangle(10, 6)) - At(6, 3, new Circle(1)));
        yield return ("two rectangles", At(-12, 9, new Rectangle(6, 2)) + At(-2, 9, new Rectangle(4, 4)));
    }

    // By the faces themselves
    private static Point3D ByFaces(IShape shape)
    {
        double area = shape.Faces().Sum(f => f.Area);
        double By(Func<Point3D, double> of) => shape.Faces().Sum(f => f.Area * of(TopoUtil.MassProperties(f, Dimension.Area).CenterOfMass)) / area;
        return new(By(p => p.X), By(p => p.Y), By(p => p.Z));
    }

    private static void Same(Point3D wanted, Point3D? got, string what) => Assert.True(got is { } p && p.DistanceTo(wanted) < 1e-6, $"{what}: {got}, wanted {wanted}");

    [Fact]
    public void A_mirrored_sketch_has_its_faces_centre()
    {
        foreach (var (name, sketch) in Sketches())
        {
            Point3D c = sketch.Center();
            Same(ByFaces(sketch), c, name);
            // As before, to the bit
            Assert.Equal(TopoUtil.MassProperties(sketch, Dimension.Area).CenterOfMass, c);
            Sketch once = Mirror(sketch, Frame3D.YZ), twice = Mirror(once, Frame3D.YZ);
            foreach (var (way, made, wanted) in new (string, Sketch, Point3D)[]
            {
                ("in x", once, new(-c.X, c.Y, 0)),
                ("in y", Mirror(sketch, Frame3D.XZ), new(c.X, -c.Y, 0)),
                ("twice", twice, c),
                ("moved by a mirror", (Sketch)(Across * sketch), new(-c.X, c.Y, 0)),
                ("then moved", (Sketch)(Placement.Translation(1, 2, 3) * once), new(1 - c.X, 2 + c.Y, 3)),
            })
            {
                Same(wanted, made.Center(), $"{name} {way}");
                Same(wanted, made.Center(CenterOf.Mass), $"{name} {way}, by mass");
                Same(wanted, ByFaces(made), $"{name} {way}, its faces");
                Assert.Equal(sketch.Area, made.Area, 1e-6);
            }

            // Read back from BREP, and with the mirror held as a placement in the data
            foreach (Shape held in new[] { once, ((Shape)sketch).MovedAsPlacement(Across) })
            {
                var data = new MemoryStream();
                Assert.True(BrepFile.Write(held, data).IsSuccess);
                Same(new(-c.X, c.Y, 0), new Sketch(BrepFile.Read(new MemoryStream(data.ToArray())).Value).Center(), $"{name} read");
            }
        }
    }

    [Fact]
    public void Mirrored_and_not_together_weigh_alike()
    {
        foreach (var (name, sketch) in Sketches())
        {
            Point3D c = sketch.Center();
            Sketch mirrored = Mirror(sketch, Frame3D.YZ);
            foreach (Shape both in new Shape[]
            {
                Compound.Create([sketch, mirrored]),
                Compound.Create(sketch.Faces().Concat(mirrored.Faces()).Select(f => (Shape)f)),
                Compound.Create([Compound.Create([Compound.Create([mirrored])]), .. sketch.Faces().Select(f => (Shape)f)]),
            })
            {
                Same(new(0, c.Y, 0), both.Center(), name);
                Assert.Equal(2 * sketch.Area, both.Area, 1e-6);
            }

            Same(new(0, c.Y, 0), Shape.CombinedCenter([sketch, mirrored]), $"{name} combined");
            Same(new(0, c.Y, 0), Shape.CombinedCenter(sketch.Faces().Concat(mirrored.Faces())), $"{name} faces combined");
        }
    }

    [Fact]
    public void Shells_edges_wires_and_solids_mirrored_have_their_centres()
    {
        Shape box = ((Part)(Placement.Translation(9, 4, 2) * new Box(2, 3, 4))).Solids()[0];
        Shape open = Shell.Create(box.Faces().Take(5)), wire = At(9, 4, new Rectangle(2, 3)).Wires()[0];
        Shape edge = new ThreePointArc(new Point3D(5, 0, 0), new Point3D(7, 1, 0), new Point3D(9, 0, 0)).Edges()[0];
        foreach (var (name, shape, dimension) in new (string, Shape, Dimension)[]
        {
            ("solid", box, Dimension.Volume), ("closed shell", box.Shells()[0], Dimension.Area), ("open shell", open, Dimension.Area), ("face", box.Faces()[0], Dimension.Area),
            ("wire", wire, Dimension.Length), ("edge", edge, Dimension.Length),
        })
        {
            Point3D c = TopoUtil.MassProperties(shape, dimension).CenterOfMass, wanted = new(-c.X, c.Y, c.Z);
            var mirrored = Mirror([(IShape)shape], Frame3D.YZ);
            Same(wanted, ((Shape)mirrored).Center(CenterOf.Mass), name);
            Same(wanted, Compound.Create([Compound.Create([(Shape)mirrored])]).Center(CenterOf.Mass), $"{name} nested");
            Same(wanted, Compound.Create([shape.Moved(Across)]).Center(CenterOf.Mass), $"{name} moved");
            Same(new(0, c.Y, c.Z), Compound.Create([(Shape)mirrored, shape]).Center(CenterOf.Mass), $"{name} beside itself");
        }

        // Of the most dimensions it holds
        Same(new(9, 4, 2), Compound.Create([box, edge, wire]).Center(), "a solid and more");
        Same(new(50, 50, 0), Compound.Create([At(50, 50, new Circle(3)), edge]).Center(), "a sketch and an edge");
        Same(new(2, 0, 0), Compound.Create([Compound.Create([Vertex.VertexAt(new Point3D(1, 0, 0))]), Vertex.VertexAt(new Point3D(3, 0, 0))]).Center(), "points");
    }
}
