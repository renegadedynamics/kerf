// Kernel decision 11401 as the review of it amended: a plane square to a thread's axis was measured by its edges alone, on
// the argument that a whole helicoid's distance has no least inside it; where the helicoid crosses the plane inside it
// without meeting its edges, the edges gave a positive bound that was false. And decision 11403's credit to a search beside
// a thread, and Outcome.Searched, which it reads, checked against known distances.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Engine.Measurement.Distance;
using Kerf.Measurement;
using Kerf.Modeling;

public class HelicoidPairTests
{
    private const double Tolerance = 1e-7;

    // An M8 flank of one turn: ruled between a helix of radius 3.2 at z 0 and one of radius 4 at z 0.4, pitch 1.25; its
    // highest point is the upper helix's end, at z 1.65 and radius 4
    private static Shape Flank() =>
        Face.MakeSurfaceFromCurves(Edge.MakeHelix(1.25, 1.25, 3.2, new Point3D(0, 0, 0)), Edge.MakeHelix(1.25, 1.25, 4, new Point3D(0, 0, 0.4)));

    // An annulus square to the axis at a height, radii 0.5 to 5.9: its edges are two circles far from the flank
    private static Shape Annulus(double z)
    {
        var plane = new Plane(new Point3D(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1));
        return Face.Make(Wire.Make([Edge.MakeCircle(5.9, plane)]), [Wire.Make([Edge.MakeCircle(0.5, plane)])]);
    }

    // What the outcome proves no pair nearer than
    private static double Floor(PairNearest.Outcome o) =>
        o.Proven ? o.Distance - (double.IsNaN(o.ProvedTo) ? Math.Max(Tolerance, PairNearest.Share * o.Distance) : o.ProvedTo) : o.Lower;

    // A search's limit is no further than either shape's boundary is from the other (its contract: a pair whose nearest is
    // on a boundary is measured there). So the review's pairs are tried as edges, whose boundary is their two ends
    [Theory]
    [InlineData(0.3, 0.9, 0.6, 0.0)]
    [InlineData(0.3, 0.9, 1.3, 0.4)]
    public void A_plane_square_to_the_axis_is_proved_no_further_than_a_helix_that_crosses_it_or_passes_it(double from, double to, double height, double truth)
    {
        // A helix of radius 3.6 from z 'from' to 'to': at 0.6 it crosses the annulus inside it, meeting neither of its
        // circles; at 1.3, 0.4 above its top. The old bound, from the annulus's circles against the whole helix, was positive
        Shape helix = Edge.MakeHelix(1.25, to - from, 3.6, new Point3D(0, 0, from));
        Shape annulus = Annulus(height);
        double ends = Math.Min(Math.Abs(height - from), Math.Abs(height - to));
        foreach (double limit in new[] { ends, ends / 2 + truth / 2 })
        {
            PairNearest.Outcome outcome = PairNearest.Search(helix, annulus, limit, Tolerance, 0);
            Assert.True(Floor(outcome) <= truth + 1e-9, $"at {height}, limit {limit}: proved no nearer than {Floor(outcome)}, but it is {truth}");
        }

        Result<DistanceResult> measured = MeasureOperations.Distance(helix, annulus);
        Assert.Equal(truth, measured.Value.Value, 7);
        Assert.True(measured.Value.Value - measured.Value.Allowance <= truth + 1e-9);
    }

    [Fact]
    public void A_bolt_cut_aslant_and_a_plane_above_it_are_proved_no_further_than_they_are()
    {
        // The review's case: an M8 bolt cut by a box turned 20°, so its flanks end on the cut's section edges, and an annulus
        // square to the axis 0.4 above its highest point. Every edge of the bolt is proved no further from the annulus than
        // the annulus is above that edge's highest point sampled (each a point of it), searched up to its ends' distance;
        // and the whole is 0.4
        Part bolt = new ThreadFit(8, 1.25).Bolt();
        Part cutter = new Box(30, 30, 20, align: new Alignment(Align.Center, Align.Center, Align.Min)).Rotate(Axis.X, 20).Moved(new Location(new Vector3D(0, 0, 1.2)));
        Shape cut = bolt.Subtract([cutter.Shape]).Value.Shape;
        double top = cut.Vertices().Max(v => v.Point.Z);
        foreach (Edge e in cut.Edges())
        {
            top = Math.Max(top, Enumerable.Range(0, 201).Max(k => e.PositionAt(k / 200.0).Z));
        }

        double z = top + 0.4;
        Shape annulus = Annulus(z);
        foreach (Edge e in cut.Edges())
        {
            double highest = Enumerable.Range(0, 201).Max(k => e.PositionAt(k / 200.0).Z);
            double ends = z - Math.Max(e.PositionAt(0).Z, e.PositionAt(1).Z);
            PairNearest.Outcome outcome = PairNearest.Search((Shape)e, annulus, ends, Tolerance, 0);
            Assert.True(Floor(outcome) <= z - highest + 1e-9, $"proved no nearer than {Floor(outcome)}, a point of it is {z - highest} away");
        }

        Result<DistanceResult> measured = MeasureOperations.Distance(cut.Solids().Single(), annulus, new DistanceOptions { Parallel = true });
        // The sampled top is a point of the bolt, so the distance is no more than 0.4 above it, and the samples (201 an edge)
        // are close enough that it is no less than 0.4 less 1e-3; the proof never claims more than the figure found
        Assert.InRange(measured.Value.Value, z - top - 1e-3, z - top + 1e-9);
        Assert.True(measured.Value.Value - measured.Value.Allowance <= z - top + 1e-9);
    }

    [Fact]
    public void A_plane_beside_a_thread_is_credited_only_with_what_it_proves()
    {
        // Decision 11403: a plane along the axis 10 from it, its nearest point to the flank the flank's outermost (radius 4,
        // at angle 0, which it faces): 6
        var side = new Plane(new Point3D(10, 0, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0));
        Shape wall = Face.MakeRect(20, 20, side);
        // Searched up to the flank's boundary's distance, 6 (its nearest is on its outer helix's middle): proved no nearer
        // than it to the tolerance, by the plane's distance from the flank's strip, and never further
        PairNearest.Outcome outcome = PairNearest.Search(Flank(), wall, 6, Tolerance, 0);
        Assert.True(outcome.Proven);
        Assert.True(Floor(outcome) <= 6 + 1e-9, $"proved no nearer than {Floor(outcome)}");
        Assert.True(6 - Floor(outcome) <= 1e-6, $"the credit wasn't given: {Floor(outcome)}");
    }

    [Fact]
    public void A_search_says_what_its_bounds_proved()
    {
        // Outcome.Searched: a face no screw carries, ruled between curves at z 0 and 1, and a plane at z 5, 4 from it at its
        // upper curve (a boundary). Searched up to limits within that, what its bounds proved is no further than the limit
        // and at least the limit less the share (it found nothing nearer)
        Edge a = Edge.MakeSpline([new Point3D(0, 0, 0), new Point3D(2, 1, 0), new Point3D(4, -1, 0)]);
        Edge b = Edge.MakeSpline([new Point3D(0, 0, 1), new Point3D(2, -1, 1), new Point3D(4, 1, 1)]);
        Shape ruled = Face.MakeSurfaceFromCurves(a, b);
        Shape plate = Face.MakeRect(20, 20, new Plane(new Point3D(2, 0, 5), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)));
        foreach (double limit in new[] { 2.0, 3.0, 4.0 })
        {
            PairNearest.Outcome outcome = PairNearest.Search(ruled, plate, limit, Tolerance, 0);
            Assert.True(outcome.Proven);
            Assert.False(double.IsNaN(outcome.Searched));
            Assert.InRange(outcome.Searched, limit - PairNearest.Share * limit - Tolerance, limit + 1e-12);
        }
    }
}
