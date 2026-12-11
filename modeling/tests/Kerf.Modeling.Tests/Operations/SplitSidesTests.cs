// A split's sides read from the pieces' own faces on the splitter (SplitSides, decision 82004, placeholder), held to ground
// truth: the side of the face that separates them, found from a point inside each piece found independently (random points
// of its box classified in it). Not to the half-space the split used before, which was itself wrong on some of these
// (review 1's S1: the S shell at a thousandth, the smooth S at scale 1), nor to the projection 82003 tried (review 1's M1: the
// S and the spiral, whose curls lie nearer the pieces than the face between them).
using Kerf.Construction;
using Kerf.Measurement;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SplitSidesTests(ITestOutputHelper output)
{
    // A shell of planar strips through an xz profile, extruded along y over [-7, 7]; the normal of each strip is its
    // direction along the profile crossed with +y (reversed throughout where flip, or for the one strip flipOne)
    private static Shell Profile((double X, double Z)[] q, double scale = 1, bool flip = false, int flipOne = -1)
    {
        var points = new List<Point3D>();
        foreach (var (x, z) in q)
        {
            points.Add(new Point3D(x * scale, -7 * scale, z * scale));
            points.Add(new Point3D(x * scale, 7 * scale, z * scale));
        }
        var polygons = new List<(Plane3D, int[])>();
        for (int k = 0; k + 1 < q.Length; k++)
        {
            bool f = flip ^ (k == flipOne);
            var n = new Vector3D(q[k + 1].X - q[k].X, 0, q[k + 1].Z - q[k].Z).Cross(new Vector3D(0, 1, 0));
            if (f)
                n = -n;
            int[] corners = f ? [2 * k, 2 * k + 1, 2 * k + 3, 2 * k + 2] : [2 * k, 2 * k + 2, 2 * k + 3, 2 * k + 1];
            polygons.Add((new Plane3D(points[2 * k], new Direction3D(n.X, n.Y, n.Z)), corners));
        }
        return ShapeFactory.FromPolygons(points, polygons).Value;
    }

    // Review 1's S: through the slab at x = 0 (normal -x, so the left piece is on top), its upper end curling over the right
    // half and its lower end under the left, each tail 0.1 off the slab (or 1.0); and the spiral, one end curled
    private static readonly (double, double)[] S = [(-1, -0.2), (-4, -0.2), (-4, -2), (0, -2), (0, 2), (4, 2), (4, 0.2), (1, 0.2)];
    private static readonly (double, double)[] SFar = [(-1, -1), (-4, -1), (-4, -2), (0, -2), (0, 2), (4, 2), (4, 1), (1, 1)];
    private static readonly (double, double)[] Spiral = [(0, -1), (0, 2), (4, 2), (4, 0.2), (1, 0.2)];

    private static Shape Slab(double scale = 1) => new Box(10 * scale, 10 * scale, 0.2 * scale).Shape.AsShape();

    // One smooth face: a spline S in xz, extruded along y, its tails clear of the slab
    private static Face SmoothS()
    {
        (double, double)[] q = [(-1, -0.5), (-2.5, -0.55), (-3.8, -0.8), (-4.2, -1.5), (-3, -2.1), (-1, -2), (0, -1), (0, 0), (0, 1), (1, 2), (3, 2.1), (4.2, 1.5), (3.8, 0.8), (2.5, 0.55), (1, 0.5)];
        var spline = new Spline(q.Select(t => new Point3D(t.Item1, -7, t.Item2)).ToArray());
        return (Face)Sweeps.Extrude(spline.Edge, new Vector3D(0, 14, 0)).Value.Shape;
    }

    // A strip through a ring's two arms at x = ±8, upright there, turned about x by `turns` half turns between them in the
    // ring's hole
    private static Face Strip(double turns)
    {
        static Point3D At(double x, double s, double turns)
        {
            double th = turns * Math.PI * Math.Clamp((x + 5) / 10, 0, 1);
            return new Point3D(x, s * Math.Sin(th), s * Math.Cos(th));
        }
        var xs = Enumerable.Range(0, 49).Select(i => -12 + i * 0.5).ToArray();
        return Sweeps.Ruled(new Spline(xs.Select(x => At(x, 3, turns)).ToArray()).Edge, new Spline(xs.Select(x => At(x, -3, turns)).ToArray()).Edge).Value.Shape;
    }

    // Truth by the side of a simple face (a plane, tube, cone, sphere: no folds back over the pieces) its nearest point to
    // the point inside the piece is on
    private static Func<Point3D, bool> Near(Face face) => p =>
    {
        face.TryGetSurface(out var surface);
        Assert.True(surface!.TryProjectNearest(p, out var foot));
        return (p - foot.Point).Dot(TopoUtil.FaceNormalVector(face, foot.U, foot.V)) > 0;
    };

    // A point strictly inside a solid, found without the split: random points of its box, then a little inside each face
    private static Point3D Inside(Shape piece)
    {
        var solid = (Solid)piece;
        var box = piece.Bounds(optimal: true).Value;
        var random = new Random(7);
        for (int i = 0; i < 2000; i++)
        {
            var p = new Point3D(box.Minimum.X + random.NextDouble() * (box.Maximum.X - box.Minimum.X), box.Minimum.Y + random.NextDouble() * (box.Maximum.Y - box.Minimum.Y),
                                box.Minimum.Z + random.NextDouble() * (box.Maximum.Z - box.Minimum.Z));
            if (solid.Classify(p) is { IsSuccess: true, Value: Containment.In })
                return p;
        }
        foreach (var face in piece.SubShapes<Face>())
        {
            var (us, vs) = face.UVBounds().Value;
            double u = (us.Minimum + us.Maximum) / 2, v = (vs.Minimum + vs.Maximum) / 2;
            var n = TopoUtil.FaceNormalVector(face, u, v).Normalized();
            for (double d = 1e-3; d > 1e-10; d /= 10)
            {
                var p = face.ToSurface().Value.Evaluate(u, v) - n * d;
                if (solid.Classify(p) is { IsSuccess: true, Value: Containment.In })
                    return p;
            }
        }
        throw new InvalidOperationException("no point inside the piece");
    }

    private static Part Prism() => Extrude(new Rectangle(10, 6).Translated(new Vector3D(0, 0, 8)).Faces(), -17).Value;

    private static IEnumerable<(string Name, Shape Object, Shape Splitter, Func<Point3D, bool> Top)> Cases()
    {
        static bool Left(Point3D p) => p.X < 0;
        yield return ("the S through a slab", Slab(), Profile(S), Left);
        yield return ("the S, tails 1 off", Slab(), Profile(SFar), Left);
        yield return ("the S at x1000", Slab(1000), Profile(S, 1000), Left);
        yield return ("the S at x0.001", Slab(0.001), Profile(S, 0.001), Left);
        yield return ("the S flipped", Slab(), Profile(S, flip: true), p => p.X > 0);
        yield return ("the S through a disc", new Cylinder(5, 0.2).Shape.AsShape(), Profile(S), Left);
        yield return ("the spiral over a slab", Slab(), Profile(Spiral), Left);
        yield return ("the spiral over the slab turned half round", (Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(180)) * new Box(10, 10, 0.2)).Shape.AsShape(), Profile(Spiral), Left);
        yield return ("the spiral over a disc", new Cylinder(5, 0.2).Shape.AsShape(), Profile(Spiral), Left);
        yield return ("the spiral over an extruded slab", Extrude(new Rectangle(10, 10).Faces(), 0.2).Value.Translated(new Vector3D(0, 0, -0.1)).Shape.AsShape(), Profile(Spiral), Left);
        yield return ("the spiral over an octagon", Extrude(new RegularPolygon(5, 8).Faces(), 0.2).Value.Translated(new Vector3D(0, 0, -0.1)).Shape.AsShape(), Profile(Spiral), Left);
        yield return ("the spiral flipped", Slab(), Profile(Spiral, flip: true), p => p.X > 0);
        var smooth = SmoothS();
        var atCut = TopoUtil.FaceNormalAt(smooth, Point3D.Origin);
        yield return ("the smooth S at scale 1", Slab(), smooth, p => p.X * atCut.X > 0);
        var tube = new Cylinder(3, 20).Faces().First(f => f.GeometryKind == GeometryKind.Cylinder);
        yield return ("an open tube through a box", new Box(10, 10, 4).Shape.AsShape(), tube, Near(tube));
        var inward = tube.WithComplementedOrientation();
        yield return ("an open tube reversed", new Box(10, 10, 4).Shape.AsShape(), inward, Near(inward));
        var cone = new Cone(5, 1, 10).Faces().First(f => f.GeometryKind == GeometryKind.Cone);
        yield return ("a cone's face through a slab", new Box(12, 12, 1).Shape.AsShape(), cone, Near(cone));
        yield return ("an L shell through a box", new Box(10, 10, 4).Shape.AsShape(), Profile([(-7, 1), (1, 1), (1, -7)]), p => !(p.X < 1 && p.Z < 1));
        Part block = new Box(40, 30, 16);
        var bottom = block.Faces().OrderBy(f => f.Center().Z).First();
        yield return ("repro: Swarf's Up to a block's bottom face", Prism().Shape.AsShape(), bottom, p => p.Z < -8);
        yield return ("the block's bottom face reversed", Prism().Shape.AsShape(), bottom.WithComplementedOrientation(), p => p.Z > -8);
        var rod = Placement.Translation(0, 0, 20) * Placement.Rotation(Axis3D.YAxis, Angle.FromDegrees(90)) * new Cylinder(8, 40);
        var side = rod.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder);
        yield return ("Swarf's Up to a rod's side", Extrude(new Rectangle(10, 10).Faces(), 40).Value.Shape.AsShape(), side, Near(side));
        var ball = (Placement.Translation(0, 0, 30) * new Sphere(15)).Faces()[0];
        yield return ("Swarf's Up to a ball's underside", Extrude(new Rectangle(10, 10).Faces(), 40).Value.Shape.AsShape(), ball, Near(ball));
        var sphere = new Sphere(4).Faces()[0];
        yield return ("a sphere's face in a box", new Box(20, 20, 20).Shape.AsShape(), sphere, Near(sphere));
        // Review 2's M1: thin-walled sections cut across, whose faces on the splitter are rings, frames, L and C sections lying
        // in a band at their parameter box's edge, where the fixed points inside the box all miss
        var across = new Rectangle(100, 100).Translated(new Vector3D(0, 0, 10)).Faces()[0];
        Shape Section(Sketch profile) => Extrude(profile.Faces(), 20).Value.Shape.AsShape();
        yield return ("a pipe 10 / 9", Section(new Circle(10) - new Circle(9)), across, Near(across));
        yield return ("a pipe 10 / 8.5", Section(new Circle(10) - new Circle(8.5)), across, Near(across));
        var tilted = Placement.At(new Point3D(0, 0, 10)) * (Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(25)) * new Rectangle(100, 100).Faces()[0]);
        yield return ("a pipe 10 / 9 by a tilted plane", Section(new Circle(10) - new Circle(9)), tilted, Near(tilted));
        yield return ("a square frame 20, wall 1.5", Section(new Rectangle(20, 20) - new Rectangle(17, 17)), across, Near(across));
        yield return ("a square frame 40, wall 2", Section(new Rectangle(40, 40) - new Rectangle(36, 36)), across, Near(across));
        yield return ("an L angle 40 x 40 x 3", Section(new Rectangle(40, 3).Translated(new Vector3D(0, -18.5, 0)) + new Rectangle(3, 40).Translated(new Vector3D(-18.5, 0, 0))), across, Near(across));
        yield return ("a C channel 50 x 50 x 3", Section(new Rectangle(50, 3).Translated(new Vector3D(0, -23.5, 0)) + new Rectangle(3, 50).Translated(new Vector3D(-23.5, 0, 0)) + new Rectangle(3, 50).Translated(new Vector3D(23.5, 0, 0))), across, Near(across));
        yield return ("a tube 20 / 18", Section(new Circle(20) - new Circle(18)), across, Near(across));
        var flat = Strip(0);
        yield return ("a ring by a flat strip", (new Cylinder(10, 1) - new Cylinder(6, 1)).Shape.AsShape(), flat, Near(flat));
    }

    [Fact]
    public void Each_piece_is_on_the_side_of_the_splitter_its_faces_on_it_say_and_that_is_the_truth()
    {
        using var step = WarningLog.Open();
        int pieces = 0;
        foreach (var (name, obj, splitter, truth) in Cases())
        {
            var made = TopoUtil.Boolean(BooleanKind.Split, [obj], [splitter]).Value;
            var parts = TopoUtil.TopLevelShapes(TopoUtil.Downcast(made.Shape));
            Assert.True(parts.Count > 1, $"{name}: not divided");
            var sides = new SplitSides(splitter, made.History);
            foreach (var part in parts)
            {
                var (side, against) = sides.SideOf(part);
                bool top = truth(Inside(part));
                Assert.True(side == (top ? SplitSide.Top : SplitSide.Bottom), $"{name}: a piece of {part.Volume:G6} is {(top ? "on top" : "beneath")} and was told {side}");
                Assert.NotEmpty(against);
                pieces++;
            }

            // And as a caller has them: Top holds only pieces on top, Bottom only those beneath, between them every piece
            IShape2D tool = splitter.Type == ShapeKind.Face ? (Face)splitter : (Shell)splitter;
            var kept = Split((IShape)obj, tool, Keep.Top);
            var left = Split((IShape)obj, tool, Keep.Bottom);
            Assert.True(kept.IsSuccess && left.IsSuccess, $"{name}: {kept.Error?.Message}{left.Error?.Message}");
            Assert.All(kept.Value.Solids(), s => Assert.True(truth(Inside(s.AsShape())), $"{name}: Top kept a piece beneath"));
            Assert.All(left.Value.Solids(), s => Assert.False(truth(Inside(s.AsShape())), $"{name}: Bottom kept a piece on top"));
            Assert.Equal(parts.Count, kept.Value.Solids().Count + left.Value.Solids().Count);
            Assert.Equal(obj.Volume, kept.Value.Volume + left.Value.Volume, 1e-6 * obj.Volume);
            output.WriteLine($"{name}: {parts.Count} pieces, every side the truth");
        }
        Assert.Empty(step.Raised);
        output.WriteLine($"in all {pieces} pieces");
    }

    public static TheoryData<string> NoSides => ["a strip with a half twist through a ring", "an L shell with its second face reversed"];

    private static (Shape Object, Shell Splitter) NoSide(string name) => name.StartsWith("a strip", StringComparison.Ordinal)
        ? ((new Cylinder(10, 1) - new Cylinder(6, 1)).Shape.AsShape(), Shell.Create([Strip(1)]))
        : (new Box(10, 10, 4).Shape.AsShape(), Profile([(-7, 1), (1, 1), (1, -7)], flipOne: 1));

    [Theory]
    [MemberData(nameof(NoSides))]
    public void A_piece_against_the_splitter_from_both_sides_is_on_neither_never_a_guess(string name)
    {
        // Review 1's S2: a sheet with a half twist meets each half of the ring once from each side; a shell whose second face
        // is reversed meets each piece with one face each way. Neither has a top there
        var (obj, splitter) = NoSide(name);
        var made = TopoUtil.Boolean(BooleanKind.Split, [obj], [splitter.AsShape()]).Value;
        var parts = TopoUtil.TopLevelShapes(TopoUtil.Downcast(made.Shape));
        Assert.Equal(2, parts.Count);
        var sides = new SplitSides(splitter.AsShape(), made.History);
        Assert.All(parts, p => Assert.Equal(SplitSide.Unsided, sides.SideOf(p).Side));

        foreach (var keep in new[] { Keep.Top, Keep.Bottom, Keep.Both })
        {
            var split = Split((IShape)obj, splitter, keep);
            Assert.Equal(ModelingDiagnostics.SplitNoSide, split.Error!.Code);
            Assert.Contains("from both sides", split.Error.Message, StringComparison.Ordinal);
            Assert.Contains("Keep.All returns the pieces", split.Error.Message, StringComparison.Ordinal);
            Assert.Throws<ModelingException>(() => obj.Split(splitter.AsShape(), keep));
        }

        // Every piece is still the solid's, in the kernel's order, with a warning for each on neither side
        using var step = WarningLog.Open();
        var all = Split((IShape)obj, splitter, Keep.All);
        Assert.True(all.IsSuccess, all.Error?.Message);
        Assert.Equal(2, all.Value.Solids().Count);
        Assert.Equal(obj.Volume, all.Value.Volume, 1e-6 * obj.Volume);
        Assert.Equal([ModelingDiagnostics.SplitNoSide, ModelingDiagnostics.SplitNoSide], step.Raised.Select(d => d.Code));
        Assert.Equal(parts.Select(p => p.Volume), all.Value.Solids().Select(s => s.Volume));
    }

    [Fact]
    public void A_piece_whose_side_couldnt_be_read_is_told_so_not_that_it_lies_both_ways()
    {
        // Review 2's S1: a piece against an image whose way round couldn't be told (no point found inside it) has its own code
        // and wording; it isn't said to lie against the splitter from both sides
        var made = TopoUtil.Boolean(BooleanKind.Split, [Prism().Shape.AsShape()], [new Rectangle(40, 30).Translated(new Vector3D(0, 0, -8)).Faces()[0].AsShape()]).Value;
        var piece = TopoUtil.TopLevelShapes(TopoUtil.Downcast(made.Shape))[0];
        var face = piece.SubShapes<Face>().First();
        var unknown = new ShapeExtensions.UnsidedPiece(piece, [face], SplitSide.Unknown);
        Assert.Equal(ModelingDiagnostics.SplitSideUnknown, unknown.Code);
        Assert.Contains("couldn't be told", unknown.Message("the part"), StringComparison.Ordinal);
        Assert.DoesNotContain("both sides", unknown.Message("the part"), StringComparison.Ordinal);
        var both = new ShapeExtensions.UnsidedPiece(piece, [face], SplitSide.Unsided);
        Assert.Equal(ModelingDiagnostics.SplitNoSide, both.Code);
        Assert.Contains("from both sides", both.Message("the part"), StringComparison.Ordinal);
        Assert.Equal(ModelingDiagnostics.NotSplit, new ShapeExtensions.UnsidedPiece(piece, [], SplitSide.None).Code);
    }
}
