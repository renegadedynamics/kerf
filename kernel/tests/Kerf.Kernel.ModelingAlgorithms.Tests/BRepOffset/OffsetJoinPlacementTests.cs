// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Healing.Checks;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Hollows with mitred joins, and with round ones on the same parts, at the thirty sizes and places of
/// <see cref="OffsetPlacementTests"/>: the rule that tells a shared stretch from a crossing (decision 99601) isn't applied
/// on the mitred path, so that path's sensitivity to a part's size and place is measured here on parts with closed forms.
/// An L prism (a concave edge between planes) and a box with a round boss (a concave circle between a plane and a
/// cylinder) come out the same at every size and place, mitred to their closed forms; two cones meeting at a waist come
/// out as they do at their own size. (OCCT's CHE900 part and two crossing cylinders can't be mitred at all: a curved face
/// can't be carried on straight there, and both are refused at once, <c>offset.miter-not-straight</c>, at all thirty.)
/// </summary>
public class OffsetJoinPlacementTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private static Shape Moved(Shape s, double x, double y, double z) => s.Transformed(Transform3D.Translation(new Vector3D(x, y, z)), copyGeometry: true).Value.Shape;

    // The part at its own size (60 across), the height of its flat opening, the wall's thickness, and the wall's volume
    // in closed form, mitred and round (NaN where it isn't worked out: the result at the part's own size and place stands in)
    private static (Shape Part, double OpeningAt, double Thickness, double Mitred, double Round) Part(string name)
    {
        switch (name)
        {
            case "L":
            {
                // 60 x 40 x 30 less a 30 x 20 corner: area 1800. Walls 3: the cavity's L is 54 x 14 and 24 x 20 (1236), 27
                // high. A round join leaves the cavity's concave edge rounded: 9 (1 - pi/4) of area less, 27 high
                Shape l = BooleanOperations.Cut([Primitives.Box(60, 40, 30).Value.Shape.AsShape()],
                                                [Primitives.Box(new Point3D(30, 20, -1), new Point3D(61, 41, 31)).Value.Shape.AsShape()]).Value.Shape;
                double mitred = 54000 - 1236 * 27;
                return (l, 30, 3, mitred, mitred - 9 * (1 - Math.PI / 4) * 27);
            }
            case "boss":
            {
                // a 60 x 40 x 20 box with a boss of radius 10 standing 20 above it, open underneath, walls 2: the cavity
                // is 56 x 36 x 18 and a cylinder of radius 8, 20 high
                Shape b = BooleanOperations.Fuse([Primitives.Box(60, 40, 20).Value.Shape.AsShape()],
                                                 [Moved(Primitives.Cylinder(10, 30).Value.Shape.AsShape(), 30, 20, 10)]).Value.Shape;
                return (b, 0, 2, 48000 + Math.PI * 100 * 20 - (56 * 36 * 18 + Math.PI * 64 * 20), double.NaN);
            }
            default:
            {
                // two cones, 20 to 10 and 10 to 20 in radius, each 20 high, meeting at a waist: a concave circle between cones
                Shape waist = BooleanOperations.Fuse([Primitives.Cone(20, 10, 20).Value.Shape.AsShape()],
                                                     [Moved(Primitives.Cone(10, 20, 20).Value.Shape.AsShape(), 0, 0, 20)]).Value.Shape;
                return (waist, 40, 2, double.NaN, double.NaN);
            }
        }
    }

    // the flat face at the height, by its place among the part's faces (kept by a transformation)
    private static int FlatAt(Shape s, double z)
    {
        List<Shape> faces = BRepOffset_MakeOffsetTests.SubShapes(s, ShapeKind.Face);
        for (int i = 0; i < faces.Count; i++)
        {
            BoundingBox box = faces[i].BoundsOrThrow(optimal: false);
            if (Math.Abs(box.Minimum.Z - z) < 1e-3 && Math.Abs(box.Maximum.Z - z) < 1e-3)
            {
                return i;
            }
        }
        throw new InvalidOperationException("no flat face at " + z);
    }

    [Theory]
    [InlineData("L", JoinKind.Intersection)]
    [InlineData("L", JoinKind.Arc)]
    [InlineData("boss", JoinKind.Intersection)]
    [InlineData("boss", JoinKind.Arc)]
    [InlineData("waist", JoinKind.Intersection)]
    [InlineData("waist", JoinKind.Arc)]
    public void A_hollow_is_the_same_at_every_size_and_place(string name, JoinKind join)
    {
        (Shape own, double openingAt, double thickness, double mitred, double round) = Part(name);
        int index = FlatAt(own, openingAt);
        double expected = join == JoinKind.Arc ? round : mitred;
        var wrong = new List<string>();
        // the part's own size and place first: where there is no closed form, its volume is what the others must give
        foreach (object[] placement in OffsetPlacementTests.Placements().OrderBy(p => (double)p[0] == 1 && (int)p[1] == 0 ? 0 : 1))
        {
            double scale = (double)placement[0];
            int place = (int)placement[1];
            // as OffsetPlacementTests: at the part's place, 0.1 from it, and ten sizes (600 at its own size) away
            double shift = place == 0 ? 0 : place == 1 ? 0.1 : 600 * scale;
            Shape part = scale == 1 ? own : own.Transformed(Transform3D.Scale(new Point3D(0, 0, 0), scale), copyGeometry: true).Value.Shape;
            part = shift == 0 ? part : Moved(part, shift, shift, shift);
            Solid solid = (Solid)part.AllSolids()[0];
            Face opening = (Face)BRepOffset_MakeOffsetTests.SubShapes(part, ShapeKind.Face)[index];
            Result<ShapeWithHistory<Solid>> wall = solid.Hollow([opening], -thickness * scale, new OffsetOptions { Tolerance = Math.Max(1e-6, 5e-5 * scale), Join = join });
            string outcome;
            if (!wall.IsSuccess)
            {
                outcome = "refused " + wall.Error!.Code;
            }
            else
            {
                Shape made = wall.Value.Shape;
                double volume = made.IntegrateVolumeOrThrow() / (scale * scale * scale);
                if (double.IsNaN(expected))
                {
                    expected = volume;
                }
                Result<ShapeWithHistory<Shape>> common = BooleanOperations.Intersect([part], [made]);
                // the tolerance asked is 5e-5 of the size on walls 2 or 3 thick: 1e-4 of the volume and more
                outcome = !new Analyzer(made).IsValid() ? "not valid"
                    : !(Math.Abs(volume - expected) <= 1e-6 * expected) ? string.Create(CultureInfo.InvariantCulture, $"volume {volume:G10}, not {expected:G10}")
                    : !common.IsSuccess ? "its common with the part failed: " + common.Error!.Code
                    : !(Math.Abs(common.Value.Shape.IntegrateVolumeOrThrow() / (scale * scale * scale) - volume) <= 1e-6 * volume) ? "not inside the part"
                    : "right";
            }
            output.WriteLine(string.Create(CultureInfo.InvariantCulture, $"OFX join {name} {join} x{scale:G3} place {place}: {outcome}"));
            if (outcome != "right")
            {
                wrong.Add(string.Create(CultureInfo.InvariantCulture, $"x{scale:G3} place {place}: {outcome}"));
            }
        }
        Assert.True(wrong.Count == 0, string.Join("; ", wrong));
    }
}
