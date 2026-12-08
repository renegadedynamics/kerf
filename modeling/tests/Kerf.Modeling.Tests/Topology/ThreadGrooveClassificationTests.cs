// Swarf's request 43 (kernel decision 2941): a point a hundredth of a millimetre into a cut thread's groove was classified
// inside the solid, as the classifier's ray grazed a flank and its intersector missed the crossing; Kerf's own Boolean
// checks then refused a right Common of a tapped plate and its bolt.
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>The thread pairs, built once: each takes seconds.</summary>
public sealed class ThreadPairs
{
    private readonly Lazy<Part> _plate = new(() => ThreadScenes.TappedPlate(8));
    private readonly Lazy<Part> _bolt = new(() => ThreadScenes.Bolt(-9, 4));
    private readonly Lazy<Part> _chamferedPlate = new(() => ThreadScenes.SleevedPlate(5, leadIn: true));
    private readonly Lazy<Part> _chamferedBolt = new(() => ThreadScenes.Bolt(-9, 4, chamfer: true));

    /// <summary>A 20 × 20 × 8 plate, top at 0, tapped M5 through with Swarf's 0.2 allowance.</summary>
    public Part Plate => _plate.Value;

    /// <summary>An M5 bolt less the allowance, from z = -9 to 4.</summary>
    public Part Bolt => _bolt.Value;

    /// <summary>
    /// Swarf's smallest failing pair: a plate 5 thick tapped with a lead-in, made from a sleeve as Swarf makes it, and the bolt
    /// with its chamfer.
    /// </summary>
    public Part ChamferedPlate => _chamferedPlate.Value;

    public Part ChamferedBolt => _chamferedBolt.Value;
}

public class ThreadGrooveClassificationTests(ThreadPairs pairs) : IClassFixture<ThreadPairs>
{
    // Swarf's example: (0, 2.59, -3.84) is 0.01 into the groove's root, the plate's major diameter, and read IN; 0.01
    // higher it read OUT
    [Fact]
    public void A_point_a_hundredth_into_the_groove_is_outside_the_plate()
    {
        Part plate = pairs.Plate;
        foreach (double z in new[] { -3.84, -3.83 })
        {
            var point = new Point3D(0, 2.59, z);
            Assert.Equal(0.01, plate.DistanceTo(point), 9);
            Assert.Equal(Containment.Out, plate.Shape.AsShape().ClassifyPoint(point).Value);
            Assert.False(plate.IsInside(point));
        }
    }

    // The faces of a turn of the tapped hole, at their middles: the root (major diameter), the crest (minor) and the two
    // flanks. A point at each depth into the groove is outside the plate, the same depth into the teeth inside it, and one
    // on the face on it; every 15° round, so some rays from the points graze the thread, as Swarf's did
    [Theory]
    [InlineData(0.001)]
    [InlineData(0.01)]
    [InlineData(0.1)]
    public void Points_at_a_depth_either_side_of_each_face_of_the_groove_are_on_their_side(double depth)
    {
        Part plate = pairs.Plate;
        Shape shape = plate.Shape.AsShape();
        var wrong = new List<string>();
        for (int k = 0; k < 24; k++)
        {
            double angle = k * Math.PI / 12;
            foreach (var (name, r, z, nr, nz) in Faces(angle, -4))
            {
                foreach (var (side, sign) in new[] { ("groove", -1), ("tooth", 1), ("face", 0) })
                {
                    // The normal (nr, nz) points into the teeth
                    double d = sign * depth;
                    var point = At(r + d * nr, angle, z + d * nz);
                    Containment expected = sign switch { < 0 => Containment.Out, > 0 => Containment.In, _ => Containment.On };
                    Containment state = shape.ClassifyPoint(point).Value;
                    if (state != expected)
                    {
                        wrong.Add($"{name} at {k * 15}°, {side}: {state}");
                    }

                    // Within a hundredth of a face's middle, the face is the nearest of the plate: the root and crest are strips
                    // of cylinders, so the depth is the distance; a flank's normal leans off the axial plane by the helix's
                    // angle, so the distance is a little less
                    if (sign < 0 && depth <= 0.01)
                    {
                        double distance = plate.DistanceTo(point);
                        if (name is "root" or "crest")
                        {
                            Assert.Equal(depth, distance, 9);
                        }
                        else
                        {
                            Assert.InRange(distance, 0.99 * depth, depth);
                        }
                    }
                }
            }
        }

        Assert.Empty(wrong);
    }

    // The bolt passes through the hole with a gap of 0.1 across the flanks (0.2 radially, at 30°): their common is empty
    // and right, the cut of the bolt from the plate leaves the plate, and the distance is the gap. Before decision 2941,
    // Kerf's check refused both: "it's empty, but the point (-2.611518, 0, -7.57) and others are inside both inputs"
    [Fact]
    public void A_bolt_through_its_tapped_hole_has_no_common_and_a_gap_between()
    {
        Part plate = pairs.Plate, bolt = pairs.Bolt;
        Result<Part> common = plate.Intersect([bolt.Shape]);
        Assert.True(common.IsSuccess, string.Join(" ", common.Diagnostics.Select(d => d.Message)));
        Assert.Equal(0, common.Value.Volume, 9);
        Result<Part> cut = plate.Subtract([bolt.Shape]);
        Assert.True(cut.IsSuccess, string.Join(" ", cut.Diagnostics.Select(d => d.Message)));
        Assert.Equal(plate.Volume, cut.Value.Volume, 6);
        double gap = plate.DistanceTo(bolt);
        Assert.InRange(gap, 0.099, 0.1);
    }

    // Swarf's smallest failing case, rebuilt as Swarf makes it (the plate from a sleeve, with a lead-in; the bolt with its
    // chamfer). In Swarf, Kerf's check refused its empty Common; rebuilt here it gives the right common and cut before
    // decision 2941 as after, so it guards the construction against a regression and shows nothing of the fix
    [Fact]
    public void A_chamfered_bolt_through_its_tapped_hole_with_a_lead_in_has_no_common_and_cuts_nothing()
    {
        Part plate = pairs.ChamferedPlate, bolt = pairs.ChamferedBolt;
        Result<Part> common = plate.Intersect([bolt.Shape]);
        Assert.True(common.IsSuccess, string.Join(" ", common.Diagnostics.Select(d => d.Message)));
        Assert.Equal(0, common.Value.Volume, 9);
        Result<Part> cut = plate.Subtract([bolt.Shape]);
        Assert.True(cut.IsSuccess, string.Join(" ", cut.Diagnostics.Select(d => d.Message)));
        Assert.Equal(plate.Volume, cut.Value.Volume, 6);
        Assert.InRange(plate.DistanceTo(bolt), 0.099, 0.1);
    }

    // The middles of the hole's root, crest and flanks in the turn whose form is centred nearest `near` at `angle`: for
    // each, its radius and height and the unit normal (in r, z) into the plate's teeth
    private static IEnumerable<(string Name, double R, double Z, double NR, double NZ)> Faces(double angle, double near)
    {
        double p = ThreadScenes.Pitch, centre = Math.Round((near - (angle / (2 * Math.PI) * p)) / p) * p + (angle / (2 * Math.PI) * p);
        double major = ThreadScenes.HoleMajor, minor = ThreadScenes.HoleMinor;
        // A flank from (major, ±P/16) to (minor, ±3P/8): along it (major - minor, ±5P/16), at 30° to the radial
        double length = Math.Sqrt(Math.Pow(major - minor, 2) + Math.Pow(5 * p / 16, 2));
        double cr = (major - minor) / length, cz = 5 * p / 16 / length;
        yield return ("root", major, centre, 1, 0);
        yield return ("crest", minor, centre + p / 2, 1, 0);
        // The lower flank runs down and in from the root; the teeth are below it
        yield return ("lower flank", (major + minor) / 2, centre - (7 * p / 32), cz, -cr);
        yield return ("upper flank", (major + minor) / 2, centre + (7 * p / 32), cz, cr);
    }

    private static Point3D At(double r, double angle, double z) => new(r * Math.Cos(angle), r * Math.Sin(angle), z);
}
