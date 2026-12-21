using static Kerf.Modeling.Operations;
namespace Kerf.Modeling.Tests;
using Kerf.Modeling;

public class ScxRevAttackTests
{
    private static string Out => @"C:\Users\jpdca\AppData\Local\Temp\claude\e68f87fa447475fa\3b97f818-dc64-452e-b730-a7c0b672d5da\scratchpad\sfo\scxrev-attack-" + (Environment.GetEnvironmentVariable("SCXREV_TAG") ?? "head") + ".txt";

    private static Sketch Profile(string name, double offset, double scale) => Placement.Translation(offset * scale, 0) * (name switch
    {
        "square" => new Rectangle(0.2 * scale, 0.2 * scale),
        "flat" => new Rectangle(0.3 * scale, 0.1 * scale),
        "tall" => new Rectangle(0.1 * scale, 0.3 * scale),
        "hexagon" => (Sketch)new RegularPolygon(0.12 * scale, 6),
        "triangle" => new RegularPolygon(0.12 * scale, 3),
        "circle" => new Circle(0.1 * scale),
        "ellipse" => new Ellipse(0.15 * scale, 0.06 * scale),
        _ => throw new ArgumentException(name),
    });

    private static IShape1D Loop(double scale) =>
        new Spline([new Point3D(20 * scale, 0, 0), new Point3D(0, 10 * scale, 8 * scale), new Point3D(-20 * scale, 0, 3 * scale), new Point3D(0, -10 * scale, -6 * scale), new Point3D(5 * scale, -3 * scale, 10 * scale)], periodic: true);

    [Theory]
    [InlineData("square", 1.0)]
    [InlineData("flat", 1.0)]
    [InlineData("tall", 1.0)]
    [InlineData("hexagon", 1.0)]
    [InlineData("triangle", 1.0)]
    [InlineData("circle", 1.0)]
    [InlineData("ellipse", 1.0)]
    [InlineData("square", 1e-3)]
    [InlineData("square", 1e3)]
    public void Attack(string profile, double scale)
    {
        var loop = Loop(scale);
        foreach (double offset in new[] { 0.5, 0.55, 0.6, 0.65, 0.7 })
        {
            foreach (double? tol in new double?[] { null, 1e-7, 1e-6, 1.5e-6, 2e-6, 3e-6, 5e-6, 7e-6, 1e-5, 1e-4 })
            {
                var sw = System.Diagnostics.Stopwatch.StartNew();
                string line;
                try
                {
                    var swept = Sweep(loop.PlacementAt(0) * Profile(profile, offset, scale), loop, new ModelSweepOptions { Tolerance = tol * scale });
                    line = swept.IsSuccess
                        ? FormattableString.Invariant($"ok {swept.Value.Shape.Volume / (scale * scale * scale):R} valid {swept.Value.Shape.IsValid}")
                        : swept.Error!.Code.Value + " " + swept.Error.Message;
                }
                catch (Exception e)
                {
                    line = "THROW " + e.GetType().Name + " " + e.Message;
                }

                lock (typeof(ScxRevAttackTests))
                {
                    System.IO.File.AppendAllText(Out, FormattableString.Invariant($"{profile} x{scale} off {offset} tol {tol?.ToString() ?? "default"}: {line} {sw.ElapsedMilliseconds}ms\n"));
                }
            }
        }
    }
    // The loop sweeps 1e6 from the origin, diagonally: no false refusals where every foot now settles
    [Theory]
    [InlineData("square")]
    [InlineData("flat")]
    [InlineData("tall")]
    [InlineData("hexagon")]
    [InlineData("triangle")]
    [InlineData("circle")]
    [InlineData("ellipse")]
    public void Far(string profile)
    {
        Point3D F(double x, double y, double z) => new(x + 1e6, y - 1e6, z + 1e6);
        IShape1D loop = new Spline([F(20, 0, 0), F(0, 10, 8), F(-20, 0, 3), F(0, -10, -6), F(5, -3, 10)], periodic: true);
        foreach (double offset in new[] { 0.5, 0.55, 0.6, 0.65, 0.7 })
            foreach (double? tol in new double?[] { null, 1e-6, 1e-4 })
            {
                var sw = System.Diagnostics.Stopwatch.StartNew();
                string line;
                try
                {
                    var swept = Sweep(loop.PlacementAt(0) * Profile(profile, offset, 1), loop, new ModelSweepOptions { Tolerance = tol });
                    line = swept.IsSuccess ? FormattableString.Invariant($"ok {swept.Value.Shape.Volume:R} valid {swept.Value.Shape.IsValid}") : swept.Error!.Code.Value + " " + swept.Error.Message;
                }
                catch (Exception e) { line = "THROW " + e.GetType().Name + " " + e.Message; }
                lock (typeof(ScxRevAttackTests))
                    System.IO.File.AppendAllText(Out.Replace("attack-", "far-"), FormattableString.Invariant($"{profile} off {offset} tol {tol?.ToString() ?? "default"}: {line} {sw.ElapsedMilliseconds}ms\n"));
            }
    }
}
