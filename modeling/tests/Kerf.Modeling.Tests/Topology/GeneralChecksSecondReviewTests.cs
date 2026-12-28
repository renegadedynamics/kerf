using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>What the second review of the general checks found (issue 214).</summary>
public class GeneralChecksSecondReviewTests
{
    private const string Cross = "kerf.faces-cross";

    private static Placement At(double x, double y, double z) => Placement.Translation(new Vector3D(x, y, z));

    private static Placement Turn(double x, double y, double z) => Placement.Rotation(Angle.FromDegrees(x), Angle.FromDegrees(y), Angle.FromDegrees(z));

    // A block 60 x 40 x 20 with a void whose skin comes out of its top: valid, and wrong before anything is done to it
    private static Part WithVoidOut(Part inner) =>
        new(ShapeFactory.FromShells([new Box(60, 40, 20).Shape.Shells().Single(), (Shell)((Shape)inner.Shape.Shells().Single()).Reversed()], checkResult: false).Value);

    private static Face Top(Part part) => part.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z - 10) < 1e-9);

    // The top moved by a hundredth of the size, either way: the crossing moves with it, by far less than the tenth allowed for, and is the
    // input's whatever way the ball's pole and seam lie, or whichever of the void's walls come out at the new height
    [Theory]
    [InlineData("ball")]
    [InlineData("ring")]
    [InlineData("slanted box")]
    public void A_fault_of_the_input_isnt_laid_to_moving_the_face_it_goes_through(string kind)
    {
        var random = new Random(77);
        double U(double from, double to) => from + random.NextDouble() * (to - from);
        var blamed = new List<string>();
        for (int i = 0; i < 40; i++)
        {
            double up = U(0.5, 4), a = U(0, 360), b = U(0, 90), c = U(0, 360), by = U(0.2, 1);
            var at = At(U(-18, 18), U(-10, 10), 5 + up);
            Part inner = kind switch
            {
                "ball" => at * Turn(a, b, c) * new Sphere(5),
                "ring" => at * Turn(60, b, c) * new Torus(4, 1.5),
                _ => at * Turn(b / 4, 10, c) * new Box(6, 8, 10),
            };
            Part part = WithVoidOut(inner);
            foreach (double way in new[] { by, -by })
            {
                var made = OffsetFaces(part, [Top(part)], way);
                if (made.IsFailure && made.Error!.Code.Value == Cross)
                    blamed.Add($"{i}: up {up:F2}, turned {a:F0} {b:F0} {c:F0}, moved {way:F2}: {made.Error.Message}");
            }
        }
        Assert.True(blamed.Count == 0, $"{blamed.Count} blamed\n{string.Join('\n', blamed)}");
    }

    // A round bar kept as splines, good to 6e-5, laid on a plate 2e-4 too low: the Boolean leaves the two whole, with the right
    // volume to 1e-9, and at 1e-4 or 3e-4 nothing is said. It may be warned of, but isn't proved wrong by three times the looseness
    [Theory]
    [InlineData(1.5e-4)]
    [InlineData(2e-4)]
    public void Bodies_that_sink_into_each_other_by_about_their_looseness_arent_refused(double deep)
    {
        Part bar = (Part)((Part)(Turn(0, 90, 10) * new Cylinder(4, 20))).ToSplines(), plate = new Box(60, 60, 20);
        foreach (bool boss in new[] { true, false })
        {
            Part laid = At(0, 0, boss ? 14 - deep : 6 + deep) * bar;
            var made = boss ? plate.Add(laid) : plate.Subtract(laid);
            Assert.True(made.IsSuccess || made.Error!.Code.Value != Cross, made.IsFailure ? made.Error!.Message : "");
        }
    }
}
