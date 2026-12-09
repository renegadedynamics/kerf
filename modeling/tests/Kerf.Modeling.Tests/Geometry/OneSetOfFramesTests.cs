// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Reflection;
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Geometry;

using Kerf.Modeling;

/// <summary>
/// Unit R2, one set of frames (decisions 45001 to 45009): the kernel's Placement, Frame3D and Axis3D in the modeling
/// layer's place, the part objects' placement, and the selector's text.
/// </summary>
public class OneSetOfFramesTests
{
    private static Angle D(double degrees) => Angle.FromDegrees(degrees);

    [Fact]
    public void No_public_type_is_a_second_frame_placement_or_axis()
    {
        var types = Kerf.Modeling.Tests.Immutability.PublicApiBaselineTests.Assemblies().SelectMany(a => a.GetExportedTypes()).Select(t => t.Name).ToHashSet();
        foreach (string twin in new[] { "Location", "Plane", "Axis", "Rotation", "Translation", "RotationOrder", "Intrinsic", "Extrinsic" })
        {
            Assert.DoesNotContain(twin, types);
        }
    }

    [Fact]
    public void No_public_parameter_defaults_a_frame_or_an_axis()
    {
        // default(Frame3D) and default(Axis3D) aren't valid frames or axes: an optional one is nullable, null for the default
        var found = new List<string>();
        foreach (Type type in Kerf.Modeling.Tests.Immutability.PublicApiBaselineTests.Assemblies().SelectMany(a => a.GetExportedTypes()))
        {
            foreach (MethodBase method in type.GetMethods(BindingFlags.Public | BindingFlags.Static | BindingFlags.Instance | BindingFlags.DeclaredOnly)
                         .Concat<MethodBase>(type.GetConstructors()))
            {
                foreach (ParameterInfo parameter in method.GetParameters())
                {
                    if (parameter.HasDefaultValue && (parameter.ParameterType == typeof(Frame3D) || parameter.ParameterType == typeof(Axis3D)))
                    {
                        found.Add($"{type.Name}.{method.Name}({parameter.Name})");
                    }
                }
            }
        }

        Assert.Empty(found);
    }

    [Fact]
    public void A_part_object_placed_is_the_placement_times_the_object()
    {
        Placement p = Placement.Translation(5, -3, 2) * Placement.Rotation(D(30), D(45), D(60));
        var align = new Alignment(Align.Minimum, Align.Center, Align.Maximum);
        var placed = new Box(4, 5, 6, placement: p, align: align);
        var times = p * new Box(4, 5, 6, align: align);

        // The object's own placement is the one given, datum and all: a shape moved by either is the same shape
        var unit = new Box(1, 1, 1);
        Assert.True(unit.Shape.Moved(placed.Placement).IsSame(unit.Shape.Moved(p)));
        Assert.True(unit.Shape.Moved(times.Placement).IsSame(unit.Shape.Moved(p)));
        Assert.Equal(times.Volume, placed.Volume, 9);
        Assert.True(times.Bounds().Value.Minimum.IsNear(placed.Bounds().Value.Minimum));
        Assert.True(times.Bounds().Value.Maximum.IsNear(placed.Bounds().Value.Maximum));

        // Moved again, its placement follows; located, the placement given is replaced, as for p * box
        Placement t = Placement.Translation(1, 2, 3);
        Assert.True((t * placed).Placement.IsNear(t * p));
        Assert.True(placed.Located(t).Placement.IsNear(t));
        Assert.True(placed.Located(t).Bounds().Value.Center.IsNear(times.Located(t).Bounds().Value.Center));

        // No placement, or the identity, moves nothing
        Assert.True(new Box(4, 5, 6).Placement.IsIdentity);
        Assert.True(new Box(4, 5, 6, placement: Placement.Identity).Placement.IsIdentity);
    }

    [Fact]
    public void A_placement_that_translates_moves_the_part_object()
    {
        var cylinder = new Cylinder(2, 10, placement: Placement.Translation(0, 0, 50));
        Assert.Equal(50, cylinder.Bounds().Value.Center.Z, 9);
    }

    public static TheoryData<string, double, double, double, double, double, double> Axes => new()
    {
        { "diagonal", 0, 0, 0, 1, 1, 1 },
        { "off origin", 1.5, -2.25, 1e-3, 3, 4, 5 },
        { "nearly Z", 0, 0, 0, 1e-3, 0, 1 },
        { "awkward", 0.1, 0.2, 0.3, 0.7, -1.3, 2.9 },
    };

    [Theory]
    [MemberData(nameof(Axes))]
    public void An_axis_in_a_selector_reads_back_to_the_same_numbers(string name, double x, double y, double z, double dx, double dy, double dz)
    {
        Assert.NotNull(name);
        var axis = Axis3D.Through(new Point3D(x, y, z), new Vector3D(dx, dy, dz));
        string text = new Selector.GroupByAxis(axis, 0).ToString();
        Axis3D read = ReadAxis(text);
        Assert.Equal(Bits(axis.Origin.X, axis.Origin.Y, axis.Origin.Z, axis.Direction.X, axis.Direction.Y, axis.Direction.Z),
                     Bits(read.Origin.X, read.Origin.Y, read.Origin.Z, read.Direction.X, read.Direction.Y, read.Direction.Z));
    }

    [Fact]
    public void Many_axes_and_frames_in_selectors_read_back_to_the_same_numbers()
    {
        var random = new Random(4501);
        double R() => random.NextDouble() * 20 - 10;
        for (int i = 0; i < 2000; i++)
        {
            var axis = Axis3D.Through(new Point3D(R(), R(), R()), new Vector3D(R(), R(), R()));
            Axis3D read = ReadAxis(new Selector.GroupByAxis(axis, 0).ToString());
            Assert.Equal(Bits(axis.Origin.X, axis.Origin.Y, axis.Origin.Z, axis.Direction.X, axis.Direction.Y, axis.Direction.Z),
                         Bits(read.Origin.X, read.Origin.Y, read.Origin.Z, read.Direction.X, read.Direction.Y, read.Direction.Z));

            var frame = Frame3D.At(new Point3D(R(), R(), R()), new Vector3D(R(), R(), R()), new Vector3D(R(), R(), R()));
            // The step holds the plane at the frame's origin with its normal, exactly
            var step = new Selector.ParallelToPlane(frame);
            Assert.Equal(Bits(frame.Origin.X, frame.Origin.Y, frame.Origin.Z, frame.ZDirection.X, frame.ZDirection.Y, frame.ZDirection.Z),
                         Bits(step.Frame.Origin.X, step.Frame.Origin.Y, step.Frame.Origin.Z, step.Frame.ZDirection.X, step.Frame.ZDirection.Y, step.Frame.ZDirection.Z));
            Frame3D readFrame = ReadFrame(step.ToString());
            Assert.Equal(Bits(step.Frame.Origin.X, step.Frame.YDirection.X, step.Frame.XDirection.X, step.Frame.XDirection.Y, step.Frame.XDirection.Z, step.Frame.ZDirection.X, step.Frame.ZDirection.Y, step.Frame.ZDirection.Z),
                         Bits(readFrame.Origin.X, readFrame.YDirection.X, readFrame.XDirection.X, readFrame.XDirection.Y, readFrame.XDirection.Z, readFrame.ZDirection.X, readFrame.ZDirection.Y, readFrame.ZDirection.Z));
        }
    }

    [Fact]
    public void Presets_print_by_name_only_where_exactly_the_preset()
    {
        Assert.Equal("GroupBy(Axis3D.ZAxis).First()", new Selector.GroupByAxis(Axis3D.ZAxis, 0).ToString());
        Assert.Equal("ParallelTo(Frame3D.XZ)", new Selector.ParallelToPlane(Frame3D.XZ).ToString());

        // Near a preset, but not it (review 1, S4): written as itself, so the text selects what the step does
        foreach (var near in new[] { Axis3D.Through(new Point3D(0, 0, 1e-12), new Vector3D(0, 1e-12, 1)), Axis3D.Through(Point3D.Origin, new Vector3D(4e-6, 0, 1)) })
        {
            string text = new Selector.ParallelTo(near).ToString();
            Assert.Contains("Axis3D.Through(", text);
            Axis3D read = ReadAxis(text);
            Assert.Equal(Bits(near.Origin.X, near.Origin.Y, near.Origin.Z, near.Direction.X, near.Direction.Y, near.Direction.Z),
                         Bits(read.Origin.X, read.Origin.Y, read.Origin.Z, read.Direction.X, read.Direction.Y, read.Direction.Z));
            Assert.Equal(new Selector.ParallelTo(near), new Selector.ParallelTo(read));
        }

        var tilted = Frame3D.At(Point3D.Origin, zDirection: new Vector3D(4e-6, 0, 1));
        var step = new Selector.ParallelToPlane(tilted);
        Assert.Contains("Frame3D.At(", step.ToString());
        Assert.Equal(step, new Selector.ParallelToPlane(ReadFrame(step.ToString())));

        // On a box, the tilted step and its text select the same: nothing parallel to the tilted axis within 1e-5 degrees
        var box = new Box(10, 20, 30);
        var tiltedAxis = Axis3D.Through(Point3D.Origin, new Vector3D(4e-6, 0, 1));
        var selector = new Selector(ShapeKind.Face, [new Selector.ParallelTo(tiltedAxis)]);
        var again = new Selector(ShapeKind.Face, [new Selector.ParallelTo(ReadAxis(selector.Steps[0].ToString()))]);
        Assert.Equal(selector.Apply(box.Shape).Value.Count, again.Apply(box.Shape).Value.Count);
    }

    // The selector's C# for an axis or frame, read as C# would: Axis3D.Through(new Point3D(…), new Vector3D(…)) and
    // Frame3D.At(new Point3D(…), zDirection: new Vector3D(…)), the numbers written to round-trip
    private static double[] Numbers(string text)
    {
        // From the point on, the type names (which hold a digit) left out
        var inner = text[text.IndexOf("new Point3D", StringComparison.Ordinal)..].Replace("Point3D", "").Replace("Vector3D", "");
        return [.. System.Text.RegularExpressions.Regex.Matches(inner, @"-?\d[\d.Ee+-]*")
                   .Select(m => double.Parse(m.Value, System.Globalization.CultureInfo.InvariantCulture))];
    }

    private static Axis3D ReadAxis(string text)
    {
        Assert.Contains("Axis3D.Through(", text);
        double[] n = Numbers(text);
        return Axis3D.Through(new Point3D(n[0], n[1], n[2]), new Vector3D(n[3], n[4], n[5]));
    }

    private static Frame3D ReadFrame(string text)
    {
        Assert.Contains("Frame3D.At(", text);
        Assert.Contains("zDirection: ", text);
        double[] n = Numbers(text);
        return Frame3D.At(new Point3D(n[0], n[1], n[2]), zDirection: new Vector3D(n[3], n[4], n[5]));
    }

    private static string Bits(params double[] values) => string.Join(" ", values.Select(v => BitConverter.DoubleToInt64Bits(v).ToString("X16")));
}
