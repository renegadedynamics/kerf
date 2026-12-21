// The RND4 review's attack (decisions 99001, 99004), a subset that runs in about a minute a theory: lofts that cross or
// fold by tiny amounts at caps and creases, at scales 1 and 1e-3 and 1e6 from the origin, each checked against a truth
// known in closed form or a dense measure of the built faces; a proved overshoot against an independent dense measure.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class LoftFoldAttackTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private readonly record struct Place(double Scale, double Offset)
    {
        public Point3D Of(double x, double y, double z) => new(Offset + Scale * x, Offset + Scale * y, Offset + Scale * z);
    }

    private static Wire Circle(Place at, double r, double z)
    {
        var n = new Vector3D(0, 0, 1);
        return ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(at.Of(0, 0, z), new Vector3D(1, 0, 0), n), r * at.Scale)).Value]).Value;
    }

    private static Wire Square(Place at, double side, double z) =>
        ShapeFactory.Polygon([at.Of(side / 2, side / 2, z), at.Of(-side / 2, side / 2, z), at.Of(-side / 2, -side / 2, z), at.Of(side / 2, -side / 2, z)], closed: true).Value;

    private static string Outcome(Result<LoftedPart> made) =>
        made.IsSuccess ? (((Shape)made.Value.Part.Solids().Single()).IsValid ? "built" : "invalid") : made.Error!.Code.ToString();

    public static IEnumerable<object[]> Places() => [[1.0, 0.0], [1e-3, 0.0], [1.0, 1e6]];

    // ---- Creases: Straight, cylinder r 10 from z 0 to 10, then a third circle (r3, z3). Truth in closed form: r3 > 10
    // and z3 < 10 puts the end cap through the cylinder (crossing: must refuse); r3 < 10, z3 < 10 is a recessed top (valid).
    public static IEnumerable<object[]> CreaseCases()
    {
        foreach (var place in Places())
            foreach (var (dr, dz) in new[] { (1e-3, -1e-3), (1e-6, -1e-6), (1e-8, -1e-3), (1e-3, -1e-8), (-1e-3, -1e-3), (-1e-6, -1e-6), (-1e-3, -1.0), (1e-6, -5.0), (-1e-6, -5.0), (0.5, -1e-7) })
                yield return [place[0], place[1], dr, dz];
    }

    [Theory]
    [MemberData(nameof(CreaseCases))]
    public void Crease(double scale, double offset, double dr, double dz)
    {
        var at = new Place(scale, offset);
        var made = Loft(new Shape[] { Circle(at, 10, 0), Circle(at, 10, 10), Circle(at, 10 + dr, 10 + dz) }, new ModelLoftOptions { Interpolation = LoftInterpolation.Straight });
        var outcome = Outcome(made);
        output.WriteLine($"RESULT crease s={scale} o={offset} dr={dr} dz={dz}: {outcome}");
        if (dr > 0 && dz < 0)
            Assert.NotEqual("built", outcome);
    }

    // ---- Caps: a circle r 10 at z 0, then r 4 at z ε, then r 4 at z 10 (smooth): the surface dips under the z = 0 cap
    // for small ε. Truth by a dense independent measure of the built faces: no point of a lateral face below the cap's
    // plane by more than 1e-9 of the size within the cap's disk.
    public static IEnumerable<object[]> DipCases()
    {
        foreach (var place in Places())
            foreach (var eps in new[] { 1.0, 0.3, 1e-3 })
                yield return [place[0], place[1], eps];
    }

    [Theory]
    [MemberData(nameof(DipCases))]
    public void Dip(double scale, double offset, double eps)
    {
        var at = new Place(scale, offset);
        var made = Loft(new Shape[] { Circle(at, 10, 0), Circle(at, 4, eps), Circle(at, 4, 10) });
        var outcome = Outcome(made);
        double deepest = 0;
        if (made.IsSuccess)
            foreach (var face in made.Value.Part.Faces())
            {
                var surface = face.ToSurface().Value;
                if (surface.TryGetPlane(out _))
                    continue;
                var (ub, vb) = face.UVBounds().Value;
                for (int i = 0; i <= 200; i++)
                    for (int j = 0; j <= 200; j++)
                    {
                        var p = surface.Evaluate(ub.Minimum + ub.Length * i / 200, vb.Minimum + vb.Length * j / 200);
                        var (x, y, z) = ((p.X - offset) / scale, (p.Y - offset) / scale, (p.Z - offset) / scale);
                        if (Math.Sqrt(x * x + y * y) < 10 - 1e-6)
                            deepest = Math.Max(deepest, -z);
                    }
            }
        output.WriteLine($"RESULT dip s={scale} o={offset} eps={eps}: {outcome} deepest-under-cap {deepest:G3}");
        if (outcome == "built")
            Assert.True(deepest <= 1e-8 + 1e-14 * offset / scale, $"built but dips {deepest:G3} under its cap");
    }

    // ---- Overshoot: Proved must be at or above an independent dense measure (coaxial circles: radial and axial excess
    // past the two section points at the same u, found by bisection on z along v)
    public static IEnumerable<object[]> OvershootCases()
    {
        foreach (var place in Places())
            foreach (var k in Enumerable.Range(0, 4))
                yield return [place[0], place[1], k];
    }

    [Theory]
    [MemberData(nameof(OvershootCases))]
    public void Overshoot(double scale, double offset, int k)
    {
        var at = new Place(scale, offset);
        (double R, double Z)[] rings = k switch
        {
            0 => [(10, 0), (20, 2), (20, 20), (10, 30)],
            1 => [(10, 0), (10.5, 0.5), (10, 30)],
            2 => [(10, 0), (20, 10), (12, 30), (12.000001, 30.000001)],
            _ => [(10, 0), (10, 1e-3), (30, 1e-3 + 1e-6), (5, 40)],
        };
        foreach (var rule in new[] { LoftInterpolation.NoOvershoot, LoftInterpolation.Straight, LoftInterpolation.Smooth })
        {
            var made = Loft([.. rings.Select(r => (Shape)Circle(at, r.R, r.Z))], new ModelLoftOptions { Interpolation = rule });
            if (!made.IsSuccess)
            {
                output.WriteLine($"RESULT over{k} {rule} s={scale} o={offset}: {made.Error!.Code}");
                continue;
            }
            var figure = made.Value.Report.Overshoot.Largest;
            var size = rings.Max(r => r.R);
            double dense = 0;
            foreach (var face in made.Value.Part.Faces())
            {
                var surface = face.ToSurface().Value;
                if (surface.TryGetPlane(out _))
                    continue;
                var (ub, vb) = face.UVBounds().Value;
                for (int i = 0; i <= 200; i++)
                {
                    var u = ub.Minimum + ub.Length * i / 200;
                    (double R, double Z) Local(double v)
                    {
                        var p = surface.Evaluate(u, v);
                        var (x, y, z) = ((p.X - offset) / scale, (p.Y - offset) / scale, (p.Z - offset) / scale);
                        return (Math.Sqrt(x * x + y * y), z);
                    }
                    // v at each section by bisection on z (monotone for these)
                    var vs = new double[rings.Length];
                    for (int s = 0; s < rings.Length; s++)
                    {
                        double a = vb.Minimum, b = vb.Maximum;
                        var increasing = Local(b).Z > Local(a).Z;
                        for (int it = 0; it < 80; it++)
                        {
                            var m = (a + b) / 2;
                            if ((Local(m).Z < rings[s].Z) == increasing)
                                a = m;
                            else
                                b = m;
                        }
                        vs[s] = (a + b) / 2;
                    }
                    for (int s = 0; s + 1 < rings.Length; s++)
                    {
                        var (pa, pb) = (Local(vs[s]), Local(vs[s + 1]));
                        for (int j = 0; j <= 200; j++)
                        {
                            var q = Local(vs[s] + (vs[s + 1] - vs[s]) * j / 400);
                            var e = Math.Max(Math.Max(q.Z - Math.Max(pa.Z, pb.Z), Math.Min(pa.Z, pb.Z) - q.Z), q.R - Math.Max(pa.R, pb.R));
                            dense = Math.Max(dense, e / size);
                        }
                    }
                }
            }
            output.WriteLine($"RESULT over{k} {rule} s={scale} o={offset}: {figure.Basis} {figure.Value:G3} dense {dense:G3}");
            if (figure.Basis == FigureBasis.Proved)
                Assert.True(dense <= figure.Value + 1e-14, $"proved {figure.Value:G3} under dense {dense:G3}");
        }
    }

    // ---- Twisted square creases: prism 20 wide z 0..10, then the square turned by phi at z 10 - dz, then a small square
    // at z 20. dz > 0: the turned square's corners stick out of the prism's walls below its top, so the second span's
    // faces pass through the first's near the crease: must refuse. dz < 0: above the top, clear.
    public static IEnumerable<object[]> TwistCases()
    {
        foreach (var place in Places())
            foreach (var (phi, dz) in new[] { (10.0, 1e-3), (10.0, 1e-6), (1.0, 1e-6), (10.0, -1e-3), (10.0, -1e-6), (1.0, -1e-6), (30.0, 0.5) })
                yield return [place[0], place[1], phi, dz];
    }

    private static Wire Turned(Place at, double side, double z, double degrees)
    {
        var a = degrees * Math.PI / 180;
        var pts = new[] { (1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0) }
            .Select(c => at.Of(side / 2 * (c.Item1 * Math.Cos(a) - c.Item2 * Math.Sin(a)), side / 2 * (c.Item1 * Math.Sin(a) + c.Item2 * Math.Cos(a)), z)).ToArray();
        return ShapeFactory.Polygon(pts, closed: true).Value;
    }

    [Theory]
    [MemberData(nameof(TwistCases))]
    public void Twist(double scale, double offset, double phi, double dz)
    {
        var at = new Place(scale, offset);
        var made = Loft(new Shape[] { Square(at, 20, 0), Square(at, 20, 10), Turned(at, 20, 10 - dz, phi), Square(at, 4, 20) }, new ModelLoftOptions { Interpolation = LoftInterpolation.Straight });
        var outcome = Outcome(made);
        output.WriteLine($"RESULT twist s={scale} o={offset} phi={phi} dz={dz}: {outcome}");
        if (dz > 0)
            Assert.NotEqual("built", outcome);
    }
}
