#:package Kerf.Modeling@0.13.0
#:property PublishAot=false
// The guide's "Patches: a surface across a closed loop", its curvature (G2) part (0.13.0, lane G2P): a square hole in
// z = 0.05 x² + 0.02 y² closed curvature continuous to the four faces round it, a tolerance past reach, and a filleted
// cube's corner refused
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Construction;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

const double a = 0.05, b = 0.02;

// The quadratic over the plan parallelogram o + s along + t away, exactly: a Bézier patch of degree 2, its poles the
// polynomial's blossom
Face Quadratic(Point2D o, Vector2D along, Vector2D away)
{
    Point2D At(double s, double t) => new(o.X + s * along.X + t * away.X, o.Y + s * along.Y + t * away.Y);
    double Form(Point2D p, Point2D q) => a * p.X * q.X + b * p.Y * q.Y;
    (double, double)[] pairs = [(0, 0), (0, 1), (1, 1)];
    var poles = new Point3D[9];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
        {
            var (s1, s2) = pairs[i];
            var (t1, t2) = pairs[j];
            var plan = At(0.5 * (s1 + s2), 0.5 * (t1 + t2));
            poles[i * 3 + j] = new Point3D(plan.X, plan.Y, 0.5 * (Form(At(s1, t1), At(s2, t2)) + Form(At(s1, t2), At(s2, t1))));
        }
    var surface = new BSplineSurface(new Grid<Point3D>(poles, 3, 3), [0.0, 1.0], [0.0, 1.0], [3, 3], [3, 3], 2, 2);
    return ShapeFactory.FromSurface(surface, (new Interval(0, 1), new Interval(0, 1)), checkResult: true).Value;
}

// A square hole of half-diagonal 1 about (0.2, -0.1): a face of the quadratic outside each side, and the hole's edges
var corners = Enumerable.Range(0, 4).Select(i => new Point2D(0.2 + Math.Cos(0.3 + Math.PI * i / 2), -0.1 + Math.Sin(0.3 + Math.PI * i / 2))).ToList();
var faces = new List<Face>();
var holeEdges = new List<IShape>();
for (int i = 0; i < 4; i++)
{
    Point2D p = corners[i], q = corners[(i + 1) % 4];
    var along = q - p;
    var face = Quadratic(p, along, new Vector2D(along.Y, -along.X) * (1 / along.Magnitude));
    faces.Add(face);
    var middle = new Point2D(0.5 * (p.X + q.X), 0.5 * (p.Y + q.Y));
    holeEdges.Add(face.Edges().Where(e => !e.IsDegenerate).MinBy(e => Math.Abs(e.Center().X - middle.X) + Math.Abs(e.Center().Y - middle.Y))!);   // the side over the hole's
}

Result<Patch> cap = Patch.Make(holeEdges, new PatchOptions { CurvatureTo = [.. faces] });
var report = cap.Value.Report;
Console.WriteLine($"1 cap {report.Construction}, {report.Sides} sides, curvature error under 1e-3 {report.CurvatureError?.Value < 1e-3}, every edge's said {report.Edges.All(e => e.CurvatureError is not null && e.CurvatureErrorAt is not null)}, tangent within 0.01° {report.TangentAngle!.Value.Degrees <= 0.01}, valid {cap.Value.IsValid} (guide: Variational, e.g. 3.5e-5)");

Result<Patch> tight = Patch.Make(holeEdges, new PatchOptions { CurvatureTo = [.. faces], CurvatureTolerance = 1e-9 });
Console.WriteLine($"2 {tight.Error!.Code}, error over the tolerance {tight.Diagnostics.Any(d => d.TryGetValue("error", out var e) && e > 1e-9)} (guide: modeling.patch-not-curvature-continuous)");

Part box = new Box(20, 20, 20);
var rounded = Fillet(box, box.Edges(), 2).Value.Faces().ToList();
Face ball = rounded.Where(f => f.ToSurface().Value.TryGetSphere(out _)).MaxBy(f => { var c = f.Center(); return c.X + c.Y + c.Z; })!;
var rim = ball.Edges().Where(e => !e.IsDegenerate).ToList();
var fillets = rounded.Where(f => !f.IsSame(ball) && f.Edges().Any(e => rim.Any(x => x.IsSame(e)))).ToList();
Result<Patch> corner = Patch.Make([.. rim.Select(e => (IShape)e)], new PatchOptions { CurvatureTo = [.. fillets] });
Console.WriteLine($"3 {corner.Error!.Code}, reason {(corner.Error.TryGetValue("reason", out var reason) ? reason : double.NaN)} (guide: modeling.patch-corner-overconstrained, the faces bend differently)");
Console.WriteLine($"4 tangent only {Patch.Make([.. rim.Select(e => (IShape)e)], new PatchOptions { TangentTo = [.. fillets] }).IsSuccess} (guide: ask tangency instead)");
