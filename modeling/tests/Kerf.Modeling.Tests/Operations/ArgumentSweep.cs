// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// The objects and operations of Kerf.Modeling given arguments at, past and either side of their limits (zero, negative,
/// not a number, infinite, past a full turn, degenerate directions, counts of 0 and 1, high orders), each with its volume,
/// area or length by formula, or null where no such shape exists and the call is to be refused (decision 87609).
/// </summary>
internal static class ArgumentSweep
{
    /// <summary>One call: what makes it, the figure by formula (null for a refusal), and how near it must come, relatively.</summary>
    internal sealed record Case(string Name, Func<double> Made, double? Wanted, double Within = 1e-6);

    /// <summary>What came of a case: null if it's right, or how it's wrong.</summary>
    internal static string? Fault(Case c)
    {
        double made;
        try
        {
            made = c.Made();
        }
        catch (Exception e) when (e is ArgumentException or ModelingException or RefusedException)
        {
            return c.Wanted is { } exists ? $"refused, though it exists ({Said(exists)}): {First(e)}" : null;
        }
        catch (Exception e)
        {
            return $"threw {e.GetType().Name}: {First(e)}";
        }
        if (c.Wanted is not { } wanted)
            return $"made, {Said(made)}, where there is no such shape";
        return Math.Abs(made - wanted) <= c.Within * Math.Max(Math.Abs(wanted), 1e-3) ? null : $"{Said(made)} for {Said(wanted)}";
    }

    private static string First(Exception e) => e.Message.Split('\n')[0];

    private static string Said(double value) => value.ToString("G10", System.Globalization.CultureInfo.InvariantCulture);

    internal sealed class RefusedException(string message) : Exception(message);

    private const double Pi = Math.PI, NaN = double.NaN, Infinity = double.PositiveInfinity;
    // A hair, as rounding gives: under the angular tolerance of 1e-12
    private const double Hair = 1e-13;
    private static readonly Point3D O = new(0, 0, 0);

    private static Angle Deg(double degrees) => Angle.FromDegrees(degrees);
    private static Angle Rad(double radians) => Angle.FromRadians(radians);
    private static T Of<T>(Result<T> result) => result.IsSuccess ? result.Value : throw new RefusedException($"[{result.Error!.Code}] {result.Error.Message}");
    private static T Sound<T>(T shape) where T : ModelShape => shape.IsValid ? shape : throw new InvalidOperationException("made, but not valid");
    [System.Runtime.CompilerServices.OverloadResolutionPriority(1)]
    private static double V(ModelShape part) => Sound(part).Volume;
    private static double V(Result<Part> part) => V(Of(part));
    [System.Runtime.CompilerServices.OverloadResolutionPriority(1)]
    private static double A(ModelShape sketch) => Sound(sketch).Area;
    private static double A(Result<Sketch> sketch) => A(Of(sketch));
    [System.Runtime.CompilerServices.OverloadResolutionPriority(1)]
    private static double L(ModelShape curve) => Sound(curve).Edges().Sum(e => e.Length);
    private static double L(Result<Curve> curve) => L(Of(curve));

    // An ellipse's length by the arithmetic-geometric mean
    private static double EllipseLength(double a, double b)
    {
        double x = a, y = b, sum = (a * a + b * b) / 2, power = 1;
        while (Math.Abs(x - y) > 1e-15 * a)
        {
            var c = (x - y) / 2;
            (x, y) = ((x + y) / 2, Math.Sqrt(x * y));
            sum -= power * c * c;
            power *= 2;
        }
        return 2 * Pi / x * sum;
    }

    /// <summary>A superellipse's area by the gamma function: w h Γ(1 + 1/n)² / Γ(1 + 2/n).</summary>
    internal static double SuperellipseArea(double w, double h, double n) => w * h * Math.Exp(2 * LogGamma(1 + 1 / n) - LogGamma(1 + 2 / n));

    private static double LogGamma(double x)
    {
        // Moved up to where Stirling's series is good to the last bits
        double shift = 0;
        while (x < 20)
            shift += Math.Log(x++);
        double s = 1 / (x * x);
        return (x - 0.5) * Math.Log(x) - x + 0.5 * Math.Log(2 * Pi) + (1.0 / 12 - s * (1.0 / 360 - s * (1.0 / 1260 - s / 1680))) / x - shift;
    }

    private static double Frustum(double a, double b, double h) => Pi * h * (a * a + a * b + b * b) / 3;

    // The turns an edge makes about Z, followed from point to point
    private static double Turns(Edge edge, int steps = 4000)
    {
        double turned = 0;
        var p = edge.PositionAt(0);
        for (int i = 1; i <= steps; i++)
        {
            var q = edge.PositionAt((double)i / steps);
            turned += Math.Atan2(p.X * q.Y - p.Y * q.X, p.X * q.X + p.Y * q.Y);
            p = q;
        }
        return turned / (2 * Pi);
    }

    internal static List<Case> All()
    {
        var cases = new List<Case>();
        void Add(string name, Func<double> made, double? wanted, double within = 1e-6) => cases.Add(new Case(name, made, wanted, within));
        // A size that must be above 0 and finite
        void Size(string name, Func<double, double> made)
        {
            foreach (var bad in new[] { 0, -1, NaN, Infinity, -Infinity })
                Add($"{name} {bad}", () => made(bad), null);
        }
        // An angle swept: past a full turn refused, a hair over it the full turn, none refused
        void Sweep(string name, Func<Angle, double> made, double whole, double? half, double? back = null)
        {
            Add($"{name} 360°", () => made(Deg(360)), whole);
            Add($"{name} 2π and a hair", () => made(Rad(2 * Pi + Hair)), whole);
            Add($"{name} twelve steps of π/6", () => made(Rad(Enumerable.Repeat(Pi / 6, 12).Sum())), whole);
            Add($"{name} 2π less a hair", () => made(Rad(2 * Pi - Hair)), whole);
            if (half is { } h)
                Add($"{name} 180°", () => made(Deg(180)), h);
            foreach (var past in new[] { 360.0001, 361, 450, 720, 1e9 })
                Add($"{name} {past}°", () => made(Deg(past)), null);
            foreach (var none in new[] { 0, NaN, Infinity })
                Add($"{name} {none}°", () => made(Deg(none)), null);
            Add($"{name} a hair", () => made(Rad(Hair)), null);
            Add($"{name} -90°", () => made(Deg(-90)), back);
            Add($"{name} -360°", () => made(Deg(-360)), back is null ? null : whole);
            Add($"{name} -2π and a hair", () => made(Rad(-2 * Pi - Hair)), back is null ? null : whole);
            Add($"{name} -361°", () => made(Deg(-361)), null);
        }

        Solids(Add, Size, Sweep);
        Sketches(Add, Size, Sweep);
        Curves(Add, Size, Sweep);
        Placed(Add);
        Made(Add, Size, Sweep);
        Features(Add, Size);
        return cases;
    }

    private delegate void Adder(string name, Func<double> made, double? wanted, double within = 1e-6);
    private delegate void Swept(string name, Func<Angle, double> made, double whole, double? half, double? back = null);

    private static void Solids(Adder Add, Action<string, Func<double, double>> Size, Swept Sweep)
    {
        Size("Box length", s => V(new Box(s, 2, 3)));
        Size("Box width", s => V(new Box(2, s, 3)));
        Size("Box height", s => V(new Box(2, 3, s)));
        Size("Cylinder radius", s => V(new Cylinder(s, 3)));
        Size("Cylinder height", s => V(new Cylinder(2, s)));
        Sweep("Cylinder sweep", a => V(new Cylinder(2, 3, a)), 12 * Pi, 6 * Pi);
        foreach (var bad in new[] { -1, NaN, Infinity })
        {
            Add($"Cone bottom {bad}", () => V(new Cone(bad, 1, 3)), null);
            Add($"Cone top {bad}", () => V(new Cone(1, bad, 3)), null);
        }
        Size("Cone height", s => V(new Cone(2, 1, s)));
        Add("Cone bottom 0", () => V(new Cone(0, 2, 3)), Frustum(0, 2, 3));
        Add("Cone top 0", () => V(new Cone(2, 0, 3)), Frustum(0, 2, 3));
        Add("Cone both 0", () => V(new Cone(0, 0, 3)), null);
        Sweep("Cone sweep", a => V(new Cone(2, 1, 3, a)), Frustum(2, 1, 3), Frustum(2, 1, 3) / 2);
        Size("Sphere radius", s => V(new Sphere(s)));
        Sweep("Sphere sweep", a => V(new Sphere(2, sweepAngle: a)), 32 * Pi / 3, 16 * Pi / 3);
        double Below(double degrees) { var s = Math.Sin(degrees * Pi / 180); return Pi * 8 * (s - s * s * s / 3); }
        foreach (var (low, high, exists) in new[] { (-90.0, 90.0, true), (0, 90, true), (-30, 45, true), (45, -30, false), (30, 30, false), (-91, 90, false), (-90, 91, false),
                                                    (-180, 180, false), (0, 180, false), (0, 360, false), (NaN, 90, false), (0, NaN, false), (-90, -90, false), (90, 90, false) })
            Add($"Sphere from {low}° to {high}°", () => V(new Sphere(2, Deg(low), Deg(high))), exists ? Below(high) - Below(low) : null);
        Size("Torus major", s => V(new Torus(s, 1)));
        Size("Torus minor", s => V(new Torus(5, s)));
        Add("Torus as wide as its ring", () => V(new Torus(2, 2)), null);
        Add("Torus crossing itself", () => V(new Torus(2, 3)), null);
        Sweep("Torus major sweep", a => V(new Torus(5, 1, majorAngle: a)), 10 * Pi * Pi, 5 * Pi * Pi);
        // A slice of the tube from 0 to an angle, by its area and centroid (closed by the chord)
        double Tube(double from, double to)
        {
            double a = from * Pi / 180, b = to * Pi / 180, area = (b - a - Math.Sin(b - a)) / 2;
            double r = 4 * Math.Pow(Math.Sin((b - a) / 2), 3) / (3 * (b - a - Math.Sin(b - a)));
            return 2 * Pi * area * (5 + r * Math.Cos((a + b) / 2));
        }
        foreach (var (from, to, exists) in new[] { (0.0, 180.0, true), (90, 270, true), (0, 360, true), (-90, 90, true), (90, 450, true), (0, 361, false), (0, 720, false), (90, 90, false), (180, 90, false), (0, NaN, false), (NaN, 90, false), (0, Infinity, false) })
            Add($"Torus tube from {from}° to {to}°", () => V(new Torus(5, 1, Deg(from), Deg(to))), !exists ? null : to - from == 360 ? 10 * Pi * Pi : Tube(from, to));

        Size("Wedge x", s => V(new Wedge(s, 2, 2, (0, 0), (1, 1))));
        Size("Wedge y", s => V(new Wedge(2, s, 2, (0, 0), (1, 1))));
        Size("Wedge z", s => V(new Wedge(2, 2, s, (0, 0), (1, 1))));
        // A prismatoid: height by (foot + 4 middle + top) / 6
        double Taper(double x0, double z0, double x1, double z1) { double w = x1 - x0, d = z1 - z0; return 2.0 / 6 * (4 + (2 + w) * (2 + d) + w * d); }
        foreach (var (x0, z0, x1, z1, exists) in new[] { (0.0, 0.0, 1.0, 1.0, true), (0, 0, 2, 2, true), (0, 1, 2, 1, true), (1, 1, 1, 1, true), (-1, -1, 3, 3, true), (1.5, 0, 0.5, 2, false),
                                                         (0, 2, 2, 0, false), (2, 2, 0, 0, false), (NaN, 0, 1, 1, false), (0, 0, Infinity, 1, false) })
            Add($"Wedge top ({x0}, {z0}) to ({x1}, {z1})", () => V(new Wedge(2, 2, 2, (x0, z0), (x1, z1))), exists ? Taper(x0, z0, x1, z1) : null);

        Add("ConvexPolyhedron of 3 points", () => V(new ConvexPolyhedron([O, new(1, 0, 0), new(0, 1, 0)])), null);
        Add("ConvexPolyhedron in a plane", () => V(new ConvexPolyhedron([O, new(1, 0, 0), new(0, 1, 0), new(1, 1, 0)])), null);
        Add("ConvexPolyhedron, a point NaN", () => V(new ConvexPolyhedron([O, new(1, 0, 0), new(0, 1, 0), new(0, 0, 1), new(NaN, 0, 0)])), null);
        Add("ConvexPolyhedron, a corner", () => V(new ConvexPolyhedron([O, new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)])), 1.0 / 6);

        // Holes as tools, by what they take from a block
        Part block = new Box(30, 30, 10, align: new Alignment(Align.Center, Align.Center, Align.Maximum));
        double Cut(Part hole) => 9000 - V(block - Sound(hole));
        Size("Hole radius", s => Cut(new Hole(s, 5)));
        Size("Hole depth", s => Cut(new Hole(3, s)));
        Add("Hole", () => Cut(new Hole(3, 8)), 72 * Pi);
        Size("CounterBoreHole radius", s => Cut(new CounterBoreHole(s, 5, 4, 8)));
        Size("CounterBoreHole bore", s => Cut(new CounterBoreHole(3, s, 4, 8)));
        Size("CounterBoreHole bore's depth", s => Cut(new CounterBoreHole(3, 5, s, 8)));
        Size("CounterBoreHole depth", s => Cut(new CounterBoreHole(3, 5, 4, s)));
        foreach (var (r, b, bd, d, exists) in new[] { (3.0, 5.0, 4.0, 8.0, true), (3, 3.001, 4, 8, true), (3, 3, 4, 8, false), (3, 2, 4, 8, false), (3, 5, 7.999, 8, true), (3, 5, 8, 8, false), (3, 5, 9, 8, false) })
            Add($"CounterBoreHole {r}, bore {b}, {bd} deep of {d}", () => Cut(new CounterBoreHole(r, b, bd, d)), exists ? Pi * (r * r * d + (b * b - r * r) * bd) : null, 1e-5);
        Size("CounterSinkHole radius", s => Cut(new CounterSinkHole(s, 5, 8, Deg(90))));
        Size("CounterSinkHole sink", s => Cut(new CounterSinkHole(3, s, 8, Deg(90))));
        Size("CounterSinkHole depth", s => Cut(new CounterSinkHole(3, 5, s, Deg(90))));
        foreach (var (r, b, d, angle, exists) in new[] { (3.0, 5.0, 8.0, 90.0, true), (3, 5, 5, 90, true), (3, 5, 4.99, 90, true), (3, 5, 2, 90, true), (3, 5, 1, 90, true), (3, 3, 8, 90, false), (3, 2, 8, 90, false),
                                                         (3, 5, 8, 0, false), (3, 5, 8, 180, false), (3, 5, 8, -90, false), (3, 5, 8, 200, false), (3, 5, 8, 450, false), (3, 5, 8, NaN, false) })
        {
            var slope = Math.Tan(angle / 2 * Pi / 180);
            Add($"CounterSinkHole {r}, sink {b}, {d} deep, {angle}°", () => Cut(new CounterSinkHole(r, b, d, Deg(angle))),
                !exists ? null : d * slope <= b - r ? Frustum(b, b - d * slope, d) : Pi * r * r * d + Frustum(b, r, (b - r) / slope) - Pi * r * r * (b - r) / slope);
        }
        Placement[] top = [Placement.Translation(0, 0, 0)];
        double Taken(Result<Part> cut) => 9000 - V(cut);
        Size("CutHole radius", s => Taken(CutHole(block, top, s)));
        Size("CutHole depth", s => Taken(CutHole(block, top, 3, s)));
        Size("CutCounterBoreHole bore's depth", s => Taken(CutCounterBoreHole(block, top, 3, 5, s, 8)));
        foreach (var angle in new[] { 0, 180, -90, 450, NaN })
            Add($"CutCounterSinkHole at {angle}°", () => Taken(CutCounterSinkHole(block, top, 3, 5, Deg(angle), 8)), null);
    }

    private static void Sketches(Adder Add, Action<string, Func<double, double>> Size, Swept Sweep)
    {
        Size("Circle radius", s => A(new Circle(s)));
        Sweep("Circle sweep", a => A(new Circle(2, a)), 4 * Pi, 2 * Pi, Pi);
        Size("Ellipse x", s => A(new Ellipse(s, 2)));
        Size("Ellipse y", s => A(new Ellipse(2, s)));
        Add("Ellipse a circle", () => A(new Ellipse(2, 2)), 4 * Pi);
        Size("Rectangle width", s => A(new Rectangle(s, 2)));
        Size("Rectangle height", s => A(new Rectangle(2, s)));
        Add("Rectangle turned NaN", () => A(new Rectangle(2, 2, Deg(NaN))), null);
        Add("Rectangle turned 450°", () => A(new Rectangle(2, 3, Deg(450))), 6);
        Size("RectangleRounded width", s => A(new RectangleRounded(s, 10, 1)));
        foreach (var (r, exists) in new[] { (0.0, true), (1, true), (4.999, true), (5 - 1e-9, true), (5, true), (5 + 1e-9, true), (5.001, false), (-1, false), (NaN, false), (Infinity, false) })
        {
            Add($"RectangleRounded 20 by 10, radius {r}", () => A(new RectangleRounded(20, 10, r)), exists ? 200 - (4 - Pi) * r * r : null);
            Add($"RectangleRounded 10 by 20, radius {r}", () => A(new RectangleRounded(10, 20, r)), exists ? 200 - (4 - Pi) * r * r : null);
            Add($"RectangleRounded 10 by 10, radius {r}", () => A(new RectangleRounded(10, 10, r)), exists ? 100 - (4 - Pi) * r * r : null);
        }
        Size("RegularPolygon radius", s => A(new RegularPolygon(s, 6)));
        foreach (var n in new[] { -3, 0, 1, 2, 3, 4, 360 })
        {
            Add($"RegularPolygon of {n}", () => A(new RegularPolygon(2, n)), n < 3 ? null : n * 2 * Math.Sin(2 * Pi / n));
            Add($"RegularPolygon of {n} by its apothem", () => A(new RegularPolygon(2, n, radiusToCorners: false)), n < 3 ? null : n * 4 * Math.Tan(Pi / n));
        }
        Add("Polygon of none", () => A(new Polygon(Array.Empty<Point3D>())), null);
        Add("Polygon of 1", () => A(new Polygon(O)), null);
        Add("Polygon of 2", () => A(new Polygon(O, new(1, 0, 0))), null);
        Add("Polygon in a line", () => A(new Polygon(O, new(1, 0, 0), new(3, 0, 0))), null);
        Add("Polygon crossing itself", () => A(new Polygon(new(0, 0, 0), new(10, 10, 0), new(10, 0, 0), new(0, 10, 0))), null);
        Add("Polygon out of a plane", () => A(new Polygon(O, new(1, 0, 0), new(1, 1, 1), new(0, 1, 0))), null);
        Add("Polygon, a point NaN", () => A(new Polygon(O, new(1, 0, 0), new(1, NaN, 0))), null);
        Add("Polygon given closed", () => A(new Polygon(O, new(1, 0, 0), new(1, 1, 0), O)), 0.5);
        Add("Polygon, a point twice", () => A(new Polygon(O, new(1, 0, 0), new(1, 0, 0), new(1, 1, 0))), 0.5);
        Add("Polygon, a point on a side", () => A(new Polygon(O, new(0.5, 0, 0), new(1, 0, 0), new(1, 1, 0))), 0.5);
        Add("Polygon doubling back", () => A(new Polygon(O, new(2, 0, 0), new(1, 0, 0), new(1, 1, 0))), null);

        Size("SlotOverall height", s => A(new SlotOverall(10, s)));
        Size("SlotCenterToCenter height", s => A(new SlotCenterToCenter(10, s)));
        Size("SlotCenterPoint height", s => A(new SlotCenterPoint(O, new(5, 0, 0), s)));
        double Slot(double between, double h) => between * h + Pi * h * h / 4;
        foreach (var (w, exists) in new[] { (10.0, true), (9.999, false), (10.001, true), (0, false), (-10, false), (NaN, false), (Infinity, false) })
            Add($"SlotOverall {w} by 10", () => A(new SlotOverall(w, 10)), exists ? Slot(w - 10, 10) : null);
        foreach (var (d, exists) in new[] { (0.0, true), (0.001, true), (-1, false), (NaN, false), (Infinity, false) })
            Add($"SlotCenterToCenter {d} by 10", () => A(new SlotCenterToCenter(d, 10)), exists ? Slot(d, 10) : null);
        Add("SlotCenterPoint, the point on its centre", () => A(new SlotCenterPoint(O, O, 3)), null);
        Add("SlotCenterPoint, the point NaN", () => A(new SlotCenterPoint(O, new(NaN, 0, 0), 3)), null);
        var circle = new CenterArc(O, 10, Deg(0), Deg(360));
        Size("SlotCurve width", s => A(new SlotCurve(new CenterArc(O, 10, Deg(0), Deg(90)), s)));
        Size("SlotCurve width, closed", s => A(new SlotCurve(circle, s)));
        Point3D[] square = [new(-10, -10, 0), new(10, -10, 0), new(10, 10, 0), new(-10, 10, 0)];
        Add("SlotCurve round a circle", () => A(new SlotCurve(circle, 4)), 80 * Pi);
        Add("SlotCurve round a circle, as wide as it", () => A(new SlotCurve(circle, 20)), 400 * Pi);
        Add("SlotCurve round a circle, wider", () => A(new SlotCurve(circle, 24)), 22 * 22 * Pi);
        Add("SlotCurve along 330°", () => A(new SlotCurve(new CenterArc(O, 10, Deg(0), Deg(330)), 4)), 40 * Pi * 330 / 180 + 4 * Pi);
        Add("SlotCurve round a rounded square", () => A(new SlotCurve(new FilletPolyline(square, 5, true), 4)), 160 + 40 * Pi);
        // Rounded outside each corner, sharp inside
        Add("SlotCurve round a square", () => A(new SlotCurve(new Polyline(square, true), 4)), 80 * 4 - 4 * 4 + 4 * Pi);
        Add("SlotCurve round an ellipse", () => A(new SlotCurve(new EllipticalCenterArc(O, 20, 10, Deg(0), Deg(360)), 4)), 4 * EllipseLength(20, 10), 1e-5);
        Add("SlotCurve along a line", () => A(new SlotCurve(new Line(O, new(10, 0, 0)), 4)), Slot(10, 4));

        Size("Superellipse width", s => A(new Superellipse(s, 10)));
        Size("Superellipse height", s => A(new Superellipse(10, s)));
        Size("Superellipse order", s => A(new Superellipse(20, 10, s)));
        foreach (var (n, within) in new[] { (1.0, 1e-9), (1.5, 5e-3), (2, 1e-9), (2.5, 1e-3), (4, 1.2e-3), (6, 1e-4), (8, 1e-4), (10, 1e-4), (20, 1e-4), (50, 1e-4), (100, 1e-4), (200, 1e-4), (1000, 1e-4), (1e4, 1e-4) })
            Add($"Superellipse of order {n}", () => A(new Superellipse(20, 10, n)), SuperellipseArea(20, 10, n), within);
        foreach (var count in new[] { -1, 0, 1 })
            Add($"Superellipse of {count} points", () => A(new Superellipse(20, 10, 4, count)), null);
        foreach (var count in new[] { 2, 3, 4, 100 })
            Add($"Superellipse of order 4 by {count} points", () => A(new Superellipse(20, 10, 4, count)), SuperellipseArea(20, 10, 4), 1e-2);

        Size("Trapezoid width", s => A(new Trapezoid(s, 2, Deg(60))));
        Size("Trapezoid height", s => A(new Trapezoid(10, s, Deg(60))));
        foreach (var (left, right, exists) in new[] { (60.0, 60.0, true), (90, 90, true), (120, 60, true), (120, 120, true), (0, 60, false), (180, 60, false), (-60, 60, false), (60, -60, false), (270, 90, false),
                                                      (90, 270, false), (240, 60, false), (60, 240, false), (420, 60, false), (NaN, 60, false), (60, NaN, false), (20, 20, false) })
        {
            // The width is the longer side's on each side: a side leaning in narrows the top, one leaning out the foot
            double lean(double a) => a == 90 ? 0 : Math.Abs(3 / Math.Tan(a * Pi / 180));
            Add($"Trapezoid 10 by 3, {left}° and {right}°", () => A(new Trapezoid(10, 3, Deg(left), Deg(right))), exists ? 3 * (10 - (lean(left) + lean(right)) / 2) : null);
        }
        Size("Triangle side", s => A(new Triangle(sideA: s, sideB: 4, sideC: 5)));
        Add("Triangle 3, 4, 5", () => A(new Triangle(sideA: 3, sideB: 4, sideC: 5)), 6);
        Add("Triangle 1, 2, 3", () => A(new Triangle(sideA: 1, sideB: 2, sideC: 3)), null);
        foreach (var angle in new[] { 0, 180, -60, 420, NaN })
            Add($"Triangle 3, 4 and {angle}°", () => A(new Triangle(sideA: 3, sideB: 4, angleC: Deg(angle))), null);

        foreach (var size in new[] { 0, -5, NaN, Infinity })
            Add($"Text of size {size}", () => A(new Text("H", size)), null);
        var path = new Line(O, new(100, 0, 0));
        foreach (var at in new[] { -0.1, 1.1, NaN, Infinity })
            Add($"Text at {at} of its path", () => A(new Text("H", 6, new ModelTextOptions { Path = path, PositionOnPath = at })), null);

        Add("Fillet of a square by half its side", () => A(((Sketch)new Rectangle(10, 10)).Fillet2D(new Rectangle(10, 10).Vertices(), 5)), null);
        Sketch sharp = new Rectangle(10, 10);
        Size("Fillet2D radius", s => A(Fillet(sharp, sharp.Vertices(), s)));
        Size("Chamfer2D distance", s => A(Chamfer(sharp, sharp.Vertices(), s)));
        Size("Chamfer2D second distance", s => A(Chamfer(sharp, sharp.Vertices(), 1, s)));
        Add("Fillet2D 5 of 10", () => A(Fillet(sharp, sharp.Vertices(), 5)), 25 * Pi);
        Add("Fillet2D 5.001 of 10", () => A(Fillet(sharp, sharp.Vertices(), 5.001)), null);
        Add("Chamfer2D 5 of 10", () => A(Chamfer(sharp, sharp.Vertices(), 5)), 50);
        Add("Chamfer2D 5.001 of 10", () => A(Chamfer(sharp, sharp.Vertices(), 5.001)), null);
        foreach (var angle in new[] { 0, 90, -45, 180, 225, 405, NaN })
            Add($"Chamfer2D by {angle}°", () => A(Chamfer(sharp, sharp.Vertices(), 1, Deg(angle))), null);
        Add("Chamfer2D by 45°", () => A(Chamfer(sharp, sharp.Vertices(), 1, Deg(45))), 98);
    }

    private static void Curves(Adder Add, Action<string, Func<double, double>> Size, Swept Sweep)
    {
        var x = new Vector3D(1, 0, 0);
        Size("CenterArc radius", s => L(new CenterArc(O, s, Deg(0), Deg(90))));
        Sweep("CenterArc sweep", a => L(new CenterArc(O, 2, Deg(30), a)), 4 * Pi, 2 * Pi, Pi);
        Add("CenterArc from NaN", () => L(new CenterArc(O, 2, Deg(NaN), Deg(90))), null);
        Add("CenterArc from 720°", () => L(new CenterArc(O, 2, Deg(720), Deg(90))), Pi);
        Add("CenterArc about NaN", () => L(new CenterArc(new(NaN, 0, 0), 2, Deg(0), Deg(90))), null);
        Size("EllipticalCenterArc x", s => L(new EllipticalCenterArc(O, s, 2)));
        Size("EllipticalCenterArc y", s => L(new EllipticalCenterArc(O, 2, s)));
        var whole = EllipseLength(3, 2);
        Sweep("EllipticalCenterArc sweep", a => L(new EllipticalCenterArc(O, 3, 2, Deg(0), a)), whole, whole / 2, whole / 4);
        Sweep("EllipticalCenterArc sweep, y longer", a => L(new EllipticalCenterArc(O, 2, 3, Deg(90), a)), whole, whole / 2, whole / 4);
        Sweep("EllipticalStartArc sweep", a => L(new EllipticalStartArc(O, x, 3, 2, a, Deg(0))), whole, whole / 2, whole / 4);
        Sweep("EllipticalStartArc sweep by its axis", a => L(new EllipticalStartArc(O, x, 3, 2, a, majorAxisDirection: x)), whole, whole / 2, whole / 4);
        Size("EllipticalStartArc x", s => L(new EllipticalStartArc(O, x, s, 2, Deg(90), Deg(0))));
        Size("EllipticalStartArc y", s => L(new EllipticalStartArc(O, x, 2, s, Deg(90), Deg(0))));
        Add("EllipticalStartArc along nothing", () => L(new EllipticalStartArc(O, Vector3D.Zero, 3, 2, Deg(90), Deg(0))), null);
        Add("EllipticalStartArc along Z", () => L(new EllipticalStartArc(O, new(0, 0, 1), 3, 2, Deg(90), Deg(0))), null);
        Add("EllipticalStartArc, its axis along Z", () => L(new EllipticalStartArc(O, x, 3, 2, Deg(90), majorAxisDirection: new(0, 0, 1))), null);

        // A parabola y² = 4 f x at y = 2 f u, its angle being the distance y / 2f times... the kernel's parameter is y itself, in radians
        double Parabola(double f, double y) { var t = y / (2 * f); return f * (t * Math.Sqrt(1 + t * t) + Math.Asinh(t)); }
        Size("ParabolicCenterArc focal length", s => L(new ParabolicCenterArc(O, s)));
        foreach (var (angle, exists) in new[] { (90.0, true), (-90, true), (0, false), (NaN, false), (Infinity, false) })
            Add($"ParabolicCenterArc over {angle}°", () => L(new ParabolicCenterArc(O, 1, Deg(0), Deg(angle))), exists ? Parabola(1, Math.Abs(angle) * Pi / 180) : null, 1e-5);
        double Hyperbola(double a, double b, double u)
        {
            double sum = 0;
            const int n = 20000;
            for (int i = 0; i < n; i++)
            {
                var t = u * (i + 0.5) / n;
                sum += Math.Sqrt(Math.Pow(a * Math.Sinh(t), 2) + Math.Pow(b * Math.Cosh(t), 2)) * u / n;
            }
            return sum;
        }
        Size("HyperbolicCenterArc x", s => L(new HyperbolicCenterArc(O, s, 1)));
        Size("HyperbolicCenterArc y", s => L(new HyperbolicCenterArc(O, 1, s)));
        foreach (var (angle, exists) in new[] { (90.0, true), (-90, true), (0, false), (NaN, false), (Infinity, false) })
            Add($"HyperbolicCenterArc over {angle}°", () => L(new HyperbolicCenterArc(O, 2, 1, Deg(0), Deg(angle))), exists ? Hyperbola(2, 1, Math.Abs(angle) * Pi / 180) : null, 1e-5);

        Size("Helix pitch", s => L(new Helix(s, 10, 5)));
        Size("Helix height", s => L(new Helix(2, s, 5)));
        Size("Helix radius", s => L(new Helix(2, 10, s)));
        Add("Helix", () => L(new Helix(2, 10, 5)), 5 * Math.Sqrt(4 + 100 * Pi * Pi));
        Add("Helix along nothing", () => L(new Helix(2, 10, 5, direction: Vector3D.Zero)), null);
        foreach (var angle in new[] { 0.0, 1.79, 10, 30, 45, 60, -10, -26 })
            Add($"Helix on a cone of {angle}°, its turns", () => Turns(new Helix(2, 10, 20, coneAngle: Deg(angle))), 5, 1e-4);
        foreach (var angle in new[] { 90, -90, 100, 180, 270, 390, NaN })
            Add($"Helix on a cone of {angle}°", () => Turns(new Helix(2, 10, 20, coneAngle: Deg(angle))), null);
        double End(double height) { var p = new Helix(2, height, 5, coneAngle: Rad(-Math.Atan(0.5))).Edge.PositionAt(1); return Math.Sqrt(p.X * p.X + p.Y * p.Y); }
        foreach (var (height, exists) in new[] { (5.0, true), (9.9, true), (10, true), (10.1, false), (12, false), (20, false), (40, false) })
            Add($"Helix narrowing, {height} high, its last radius", () => End(height), exists ? 5 - height / 2 : null, 1e-3);

        Add("Line of no length", () => L(new Line(O, O)), null);
        Add("Line to NaN", () => L(new Line(O, new(NaN, 0, 0))), null);
        Add("Line to infinity", () => L(new Line(O, new(Infinity, 0, 0))), null);
        foreach (var bad in new[] { 0, NaN, Infinity })
            Add($"PolarLine {bad}", () => L(new PolarLine(O, bad, Deg(30))), null);
        foreach (var angle in new[] { 0.0, 60, 90, 180, 270, 360, -90, 450, 89.999, NaN })
        {
            double run = Math.Abs(Math.Cos(angle * Pi / 180)), rise = Math.Abs(Math.Sin(angle * Pi / 180));
            Add($"PolarLine 10 along at {angle}°", () => L(new PolarLine(O, 10, Deg(angle), null, LengthMode.Horizontal)), run > 1e-9 ? 10 / run : null);
            Add($"PolarLine 10 up at {angle}°", () => L(new PolarLine(O, 10, Deg(angle), null, LengthMode.Vertical)), rise > 1e-9 ? 10 / rise : null);
        }
        Add("PolarLine 10 along, straight up by direction", () => L(new PolarLine(O, 10, null, new(0, 1, 0), LengthMode.Horizontal)), null);
        Add("PolarLine 10 up, level by direction", () => L(new PolarLine(O, 10, null, x, LengthMode.Vertical)), null);
        Add("PolarLine 10 along (3, 4)", () => L(new PolarLine(O, 10, null, new(3, 4, 0), LengthMode.Horizontal)), 10 / 0.6);
        Add("PolarLine 10 up (3, -4)", () => L(new PolarLine(O, 10, null, new(3, -4, 0), LengthMode.Vertical)), 10 / 0.8);
        Add("PolarLine along nothing", () => L(new PolarLine(O, 10, null, Vector3D.Zero)), null);

        Add("Polyline of 1", () => L(new Polyline(O)), null);
        Add("Polyline, a point twice", () => L(new Polyline(O, O, new(1, 0, 0))), null);
        Add("Polyline to NaN", () => L(new Polyline(O, new(1, 0, 0), new(NaN, 0, 0))), null);
        Point3D[] bent = [O, new(10, 0, 0), new(10, 10, 0)];
        foreach (var (r, exists) in new[] { (0.0, true), (1, true), (10, true), (10.001, false), (-1, false), (NaN, false), (Infinity, false) })
            Add($"FilletPolyline by {r}", () => L(new FilletPolyline(bent, r)), exists ? 20 - 2 * r + Pi * r / 2 : null);
        Add("FilletPolyline straight on", () => L(new FilletPolyline([O, new(10, 0, 0), new(20, 0, 0)], 2)), 20);

        foreach (var bad in new[] { 0, -1, NaN, Infinity })
            Add($"TangentRadiusArc radius {bad}", () => L(new TangentRadiusArc(O, x, bad, Deg(90))), null);
        Sweep("TangentRadiusArc sweep", a => L(new TangentRadiusArc(O, x, 2, a)), 4 * Pi, 2 * Pi, Pi);
        Add("TangentRadiusArc along nothing", () => L(new TangentRadiusArc(O, Vector3D.Zero, 2, Deg(90))), null);
        var across = new Point3D(6, 0, 0);
        foreach (var (r, exists) in new[] { (3.0, true), (-3, true), (5, true), (2.999, false), (0, false), (NaN, false), (Infinity, false) })
            Add($"RadiusArc over 6 by {r}", () => L(new RadiusArc(O, across, r)), exists ? 2 * Math.Abs(r) * Math.Asin(3 / Math.Abs(r)) : null);
        Add("RadiusArc over 6 by 5, the long way", () => L(new RadiusArc(O, across, 5, false)), 10 * (Pi - Math.Asin(0.6)));
        Add("RadiusArc over 6 by 3, the long way", () => L(new RadiusArc(O, across, 3, false)), 3 * Pi);
        Add("RadiusArc to its start", () => L(new RadiusArc(O, O, 5)), null);
        foreach (var bad in new[] { 0, NaN, Infinity })
            Add($"SagittaArc by {bad}", () => L(new SagittaArc(O, across, bad)), null);
        Add("SagittaArc by 3", () => L(new SagittaArc(O, across, 3)), 3 * Pi);
        Add("SagittaArc by -3", () => L(new SagittaArc(O, across, -3)), 3 * Pi);
        Add("SagittaArc by 9, past a half turn", () => L(new SagittaArc(O, across, 9)), 10 * (Pi - Math.Asin(0.6)));
        Add("SagittaArc to its start", () => L(new SagittaArc(O, O, 1)), null);
        Add("SagittaArc along Z", () => L(new SagittaArc(O, new(0, 0, 6), 3)), null);
        Add("TangentArc straight at its end", () => L(new TangentArc(O, across, x)), null);
        Add("TangentArc straight away from its end", () => L(new TangentArc(O, across, -x)), null);
        Add("TangentArc up and over", () => L(new TangentArc(O, across, new(0, 1, 0))), 3 * Pi);
        Add("TangentArc along nothing", () => L(new TangentArc(O, across, Vector3D.Zero)), null);
        Add("ThreePointArc in a line", () => L(new ThreePointArc(O, new(3, 0, 0), across)), null);
        Add("ThreePointArc back to its start", () => L(new ThreePointArc(O, new(3, 1, 0), O)), null);

        Add("Bezier of 1", () => L(new Bezier(O)), null);
        Add("Bezier of 2", () => L(new Bezier(O, across)), 6);
        Add("Bezier of 26", () => L(new Bezier(Enumerable.Range(0, 26).Select(i => new Point3D(i, 0, 0)))), null);
        Add("Bezier of 25", () => L(new Bezier(Enumerable.Range(0, 25).Select(i => new Point3D(i, 0, 0)))), 24);
        Add("Bezier, a point NaN", () => L(new Bezier(O, new(NaN, 0, 0), across)), null);
        foreach (var bad in new[] { 0, -1, NaN, Infinity })
            Add($"Bezier, a weight {bad}", () => L(new Bezier([O, new(3, 1, 0), across], [1, bad, 1])), null);
        Point3D[] three = [new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)];
        Add("BSpline a quarter circle", () => L(new BSpline(three, [0, 0, 0, 1, 1, 1], 2, [1, Math.Sqrt(0.5), 1])), 5 * Pi);
        foreach (var (name, knots) in new (string, double[])[] { ("NaN in the middle", [0, 0, 0, NaN, 1, 1]), ("the first NaN", [NaN, 0, 0, 1, 1, 1]), ("the last NaN", [0, 0, 0, 1, 1, NaN]), ("one infinite", [0, 0, 0, Infinity, Infinity, Infinity]),
                                                             ("going down", [1, 1, 1, 0, 0, 0]), ("four", [0, 0, 1, 1]), ("seven", [0, 0, 0, 0.5, 1, 1, 1]), ("all alike", [1, 1, 1, 1, 1, 1]), ("none", []) })
            Add($"BSpline, its knots {name}", () => L(new BSpline(three, knots, 2)), null);
        foreach (var degree in new[] { -1, 0, 26 })
            Add($"BSpline of degree {degree}", () => L(new BSpline(three, [0, 0, 0, 1, 1, 1], degree)), null);
        foreach (var bad in new[] { 0, -1, NaN, Infinity })
            Add($"BSpline, a weight {bad}", () => L(new BSpline(three, [0, 0, 0, 1, 1, 1], 2, [1, bad, 1])), null);
        Add("BSpline, a point NaN", () => L(new BSpline([O, new(NaN, 0, 0), across], [0, 0, 0, 1, 1, 1], 2)), null);
        Add("Spline of 1", () => L(new Spline(O)), null);
        Add("Spline of 2", () => L(new Spline(O, across)), 6);
        Add("Spline, a point NaN", () => L(new Spline(O, new(NaN, 1, 0), across)), null);
        Add("Spline, a point twice", () => L(new Spline(O, O, across)), null);
        foreach (var count in new[] { -1, 0, 1, 2 })
            Add($"Airfoil of {count} points", () => L(new Airfoil("2412", count)), null);

        Edge Ring(double at, double r) => new CenterArc(new(at, 0, 0), r, Deg(0), Deg(360)).Edge;
        foreach (var (at, r, count) in new[] { (20.001, 10.0, 4), (20, 10, 3), (19.999, 10, 2), (5.001, 5, 2), (5, 5, 1), (4.999, 5, 0), (0, 10, 0), (0, 5, 0) })
            Add($"ConstrainedLines of circles 10 and {r}, {at} apart", () => new ConstrainedLines(Ring(0, 10), Ring(at, r)).Edges().Count, count == 0 ? null : count);
        foreach (var (at, count) in new[] { (10.001, 2), (10.0, 1), (9.999, 0), (0, 0) })
            Add($"ConstrainedLines of a circle of 10 and a point at {at}", () => new ConstrainedLines(Ring(0, 10), new Point3D(at, 0, 0)).Edges().Count, count == 0 ? null : count);
        foreach (var bad in new[] { 0, -1, NaN, Infinity })
            Add($"ConstrainedArcs of radius {bad}", () => L(new ConstrainedArcs(Ring(0, 10), Ring(30, 10), bad)), null);
        Add("IntersectingLine along nothing", () => L(new IntersectingLine(O, Vector3D.Zero, Ring(0, 10))), null);
    }

    private static void Placed(Adder Add)
    {
        foreach (var (nx, ny) in new[] { (0, 1), (1, 0), (-1, 3) })
        {
            Add($"GridPlacements {nx} by {ny}", () => new GridPlacements(1, 1, nx, ny).Count, null);
            Add($"HexPlacements {nx} by {ny}", () => new HexPlacements(1, nx, ny).Count, null);
        }
        Add("GridPlacements 1 by 1", () => new GridPlacements(1, 1, 1, 1).Count, 1);
        Add("GridPlacements NaN apart", () => new GridPlacements(NaN, 1, 2, 2).Count, null);
        Add("GridPlacements infinitely apart", () => new GridPlacements(1, Infinity, 2, 2).Count, null);
        foreach (var bad in new[] { 0, -1, NaN, Infinity })
            Add($"HexPlacements of {bad}", () => new HexPlacements(bad, 2, 2).Count, null);
        foreach (var count in new[] { 0, -1 })
            Add($"PolarPlacements of {count}", () => new PolarPlacements(5, count).Count, null);
        Add("PolarPlacements of 1", () => new PolarPlacements(5, 1).Count, 1);
        Add("PolarPlacements of NaN", () => new PolarPlacements(NaN, 4).Count, null);
        Add("PolarPlacements over NaN", () => new PolarPlacements(5, 4, sweepAngle: Deg(NaN)).Count, null);
        Add("PolarPlacements over infinity", () => new PolarPlacements(5, 4, sweepAngle: Deg(Infinity)).Count, null);
        Add("PolarPlacements from NaN", () => new PolarPlacements(5, 4, Deg(NaN)).Count, null);

        IShape1D line = new Line(O, new(10, 0, 0));
        Add("DistributePlacements of 0", () => line.DistributePlacements(0).Count, null);
        Add("DistributePlacements of 1", () => line.DistributePlacements(1).Count, null);
        Add("DistributePlacements from NaN", () => line.DistributePlacements(3, NaN).Count, null);
        Add("Positions by 0", () => line.Positions(0.0).Count, null);
        Add("Positions by NaN", () => line.Positions(NaN).Count, null);
        Add("Positions by -1", () => line.Positions(-1.0).Count, null);
    }

    private static void Made(Adder Add, Action<string, Func<double, double>> Size, Swept Sweep)
    {
        Part box = new Box(10, 10, 10);
        Sketch square = new Rectangle(10, 10), disc = new Circle(5);
        foreach (var bad in new[] { 0, NaN, Infinity, -Infinity })
        {
            Add($"Extrude by {bad}", () => V(Extrude(square, bad)), null);
            Add($"Extrude both ways by {bad}", () => V(Extrude(square, bad, new ModelExtrudeOptions { BothDirections = true })), null);
            Add($"Extrude by {bad}, tapered", () => V(Extrude(square, bad, new ModelExtrudeOptions { Taper = Deg(5) })), null);
        }
        Add("Extrude by -3", () => V(Extrude(square, -3)), 300);
        Add("Extrude both ways by -3", () => V(Extrude(square, -3, new ModelExtrudeOptions { BothDirections = true })), 600);
        Add("Extrude in its own plane", () => V(Extrude(square, 3, new ModelExtrudeOptions { Direction = new(1, 0, 0) })), null);
        Add("Extrude along nothing", () => V(Extrude(square, 3, new ModelExtrudeOptions { Direction = Vector3D.Zero })), null);
        double Pyramid(double side, double h, double angle) { var t = side - 2 * h * Math.Tan(angle * Pi / 180); return h * (side * side + side * t + t * t) / 3; }
        foreach (var (h, angle, exists) in new[] { (4.0, 45.0, true), (4.999, 45, true), (5, 45, true), (5.001, 45, false), (20, 45, false), (3, -45, true), (3, 90, false), (3, -90, false), (3, 100, false), (3, 180, false),
                                                   (3, 185, false), (3, 365, false), (3, NaN, false) })
        {
            Add($"Extrude a square of 10 by {h}, tapered {angle}°", () => V(Extrude(square, h, new ModelExtrudeOptions { Taper = Deg(angle) })), exists && angle > 0 ? Pyramid(10, h, angle) : exists
                // Growing, its corners stay sharp
                ? Pyramid(10, h, angle) : null, 1e-5);
            Add($"Extrude a disc of 5 by {h}, tapered {angle}°", () => V(Extrude(disc, h, new ModelExtrudeOptions { Taper = Deg(angle) })), exists ? Frustum(5, 5 - h * Math.Tan(angle * Pi / 180), h) : null, 1e-5);
        }

        Sketch bar = (Sketch)(Placement.FromFrame(Frame3D.At(new Point3D(7, 0, 0), xDirection: new Vector3D(1, 0, 0), zDirection: new Vector3D(0, -1, 0))) * new Rectangle(4, 6));
        Sweep("Revolve", a => V(Revolve(bar, Axis3D.ZAxis, a)), 336 * Pi, 168 * Pi, 84 * Pi);
        Sketch atAxis = (Sketch)(Placement.FromFrame(Frame3D.At(new Point3D(2, 0, 0), xDirection: new Vector3D(1, 0, 0), zDirection: new Vector3D(0, -1, 0))) * new Rectangle(4, 6));
        Sketch over = (Sketch)(Placement.FromFrame(Frame3D.At(new Point3D(1, 0, 0), xDirection: new Vector3D(1, 0, 0), zDirection: new Vector3D(0, -1, 0))) * new Rectangle(4, 6));
        Add("Revolve beside its axis", () => V(Revolve(atAxis, Axis3D.ZAxis)), 96 * Pi);
        Add("Revolve across its axis", () => V(Revolve(over, Axis3D.ZAxis)), null);
        Add("Revolve half way across its axis", () => V(Revolve(over, Axis3D.ZAxis, Deg(180))), null);
        Add("Revolve about an axis square to it", () => V(Revolve(bar, Axis3D.YAxis)), null);

        foreach (var bad in new[] { 0, NaN, Infinity })
        {
            Add($"Thicken by {bad}", () => V(Thicken(square, bad)), null);
            Add($"Offset a box by {bad}", () => V(Offset(box, bad)), null);
            Add($"Offset a square by {bad}", () => A(Offset(square, bad)), bad == 0 ? 100 : null);
            Add($"Hollow by {bad}", () => V(Hollow(box, bad)), null);
            Add($"OffsetFaces by {bad}", () => V(OffsetFaces(box, [box.Faces()[0]], bad)), null);
            Add($"ExtendSheet by {bad}", () => A(ExtendSheet(square, square.Edges()[0], bad)), null);
        }
        foreach (var by in new[] { 1e-3, 3, 1e5 })
            Add($"ExtendSheet a square by {by}", () => A(ExtendSheet(square, square.Edges()[0], by)), 100 + 10 * by);
        var sharp = new ModelOffsetOptions { Join = JoinKind.Intersection };
        foreach (var (by, exists) in new[] { (1.0, true), (-1, true), (-4.999, true), (-5, false), (-5.001, false), (-20, false) })
        {
            Add($"Offset a box by {by}", () => V(Offset(box, by, sharp)), exists ? Math.Pow(10 + 2 * by, 3) : null, 1e-5);
            Add($"Offset a square by {by}", () => A(Offset(square, by, sharp)), exists ? Math.Pow(10 + 2 * by, 2) : null, 1e-5);
            Add($"Offset a disc by {by}", () => A(Offset(disc, by)), exists ? Pi * Math.Pow(5 + by, 2) : null, 1e-5);
            Add($"Offset a ball by {by}", () => V(Offset((Part)new Sphere(5), by)), exists ? 4 * Pi / 3 * Math.Pow(5 + by, 3) : null, 1e-5);
            if (by < 0)
                Add($"Hollow by {by}", () => V(Hollow(box, by)), exists ? 1000 - Math.Pow(10 + 2 * by, 3) : null, 1e-5);
        }
        var top = box.Faces().MaxBy(f => f.Center().Z);
        foreach (var (by, exists) in new[] { (3.0, true), (-3, true), (-9.999, true), (-10, false), (-12, false) })
            Add($"OffsetFaces a box's top by {by}", () => V(OffsetFaces(box, [top], by)), exists ? 1000 + 100 * by : null);

        var side = box.Faces().MaxBy(f => f.Center().X);
        var foot = Frame3D.At(new Point3D(0, 0, -5), zDirection: new Vector3D(0, 0, 1));
        foreach (var (angle, exists) in new[] { (5.0, true), (-5, true), (44, true), (45, false), (46, false), (90, false), (100, false), (180, false), (185, false), (365, false), (NaN, false) })
        {
            // One side leans in: the section is a trapezium, or a triangle once it reaches the far side
            var lean = Math.Tan(angle * Pi / 180) * 10;
            Add($"Draft a box's side by {angle}°", () => V(Draft(box, side, foot, Deg(angle))), exists ? lean <= 10 ? 1000 - 50 * lean : 5000 / lean * 10 : null);
        }

        var edge = box.Edges()[0];
        Size("Fillet radius", s => V(Fillet(box, [edge], s)));
        Size("Chamfer distance", s => V(Chamfer(box, [edge], s)));
        Size("Chamfer second distance", s => V(Chamfer(box, [edge], 1, s)));
        foreach (var (r, exists) in new[] { (9.999, true), (10, true), (10.001, false), (20, false) })
        {
            // By 20 it goes past both faces, with a warning: the square within the disc of 20 is left (kernel decision 88714)
            Add($"Fillet an edge by {r}", () => V(Fillet(box, [edge], r)), exists ? 1000 - 10 * r * r * (1 - Pi / 4) : r == 20 ? 315.1467436277 : null);
            Add($"Chamfer an edge by {r}", () => V(Chamfer(box, [edge], r)), exists ? 1000 - 5 * r * r : null);
        }
        foreach (var angle in new[] { 0, 90, -45, 180, 225, 405, NaN })
            Add($"Chamfer by {angle}°", () => V(Chamfer(box, [edge], 1, Deg(angle))), null);
        Add("Chamfer by 45°", () => V(Chamfer(box, [edge], 1, Deg(45))), 995);

        foreach (var bad in new[] { 0, NaN, Infinity })
        {
            Add($"Scale by {bad}", () => V(Scale(box, bad)), null);
            Add($"Scale by (1, 1, {bad})", () => V(Scale(box, new Vector3D(1, 1, bad))), null);
            Add($"Scaled by {bad}", () => V(box.Scaled(bad)), null);
        }
        Add("Scale by -2", () => V(Scale(box, -2)), 8000);
        Add("Scale by (1, 1, -2)", () => V(Scale(box, new Vector3D(1, 1, -2))), 2000);

        Add("Section past the shape", () => Of(Section(box.Shape, Frame3D.XY, 100)).Area, 0);
        Add("Section at NaN", () => Of(Section(box.Shape, Frame3D.XY, NaN)).Area, null);
        Add("Section", () => A(Section(box.Shape, Frame3D.XY, 1)), 100);
        Size("Trace width", s => A(Trace(new Line(O, new(10, 0, 0)), s)));
        Add("Trace a circle wider than it", () => A(Trace(new CenterArc(O, 5, Deg(0), Deg(360)), 12)), null);
        Add("Trace a circle", () => A(Trace(new CenterArc(O, 5, Deg(0), Deg(360)), 4)), 40 * Pi);

        // A ring swept round a path tighter than itself passes through itself
        Curve ring = new CenterArc(O, 10, Deg(0), Deg(360));
        Sketch pen = (Sketch)(Placement.FromFrame(Frame3D.At(new Point3D(10, 0, 0), zDirection: new Vector3D(0, 1, 0))) * new Circle(2));
        Sketch wide = (Sketch)(Placement.FromFrame(Frame3D.At(new Point3D(10, 0, 0), zDirection: new Vector3D(0, 1, 0))) * new Circle(12));
        Add("Sweep round a circle", () => V(Of(Kerf.Modeling.Operations.Sweep(pen, ring)).Shape), 80 * Pi * Pi, 1e-5);
        Add("Sweep round a circle tighter than it", () => V(Of(Kerf.Modeling.Operations.Sweep(wide, ring)).Shape), null);
        Curve inPlane = new Line(O, new(10, 0, 0));
        Add("Sweep along its own plane", () => V(Of(Kerf.Modeling.Operations.Sweep(square, inPlane)).Shape), null);

        Add("Interpolate at NaN", () => L(Of(Interpolate(new Line(O, new(1, 0, 0)).Edge, new Line(new(0, 1, 0), new(1, 1, 0)).Edge, NaN))), null);
        Add("Mirror", () => V(Mirror(box, Frame3D.XY)), 1000);
        Add("Rotated NaN", () => V(box.Rotated(Axis3D.ZAxis, Deg(NaN))), null);
    }

    // The arguments of the part features: second sides, offsets, thin walls, revolutions both ways, drill points, far heads, ribs, corners, pipes and placements
    // along a curve
    private static void Features(Adder Add, Action<string, Func<double, double>> Size)
    {
        var square = new Rectangle(10, 10);
        double Lean(double h, double angle) { var end = 10 - 2 * h * Math.Tan(angle * Pi / 180); return h / 3 * (100 + 10 * end + end * end); }
        ModelExtrudeOptions Two(double second, double? taper = null, double? other = null) =>
            new() { SecondAmount = second, Taper = Deg(taper ?? 0), SecondTaper = other is { } o ? Deg(o) : null };

        foreach (var (first, second, volume) in new[] { (3.0, 4.0, (double?)700), (3, 0, 300), (0, 4, 400), (0, 0, null), (-3, 4, 700), (3, -4, null), (3, NaN, null), (3, Infinity, null), (NaN, 4, null), (Infinity, 4, null) })
        {
            Add($"Extrude by {first} and {second}", () => V(Extrude(square, first, Two(second))), volume);
            Add($"Extrude by {first} and {second}, tapered", () => V(Extrude(square, first, Two(second, 10))), volume is null ? null : Lean(Math.Abs(first), 10) + Lean(second, 10));
            Add($"Extrude by {first} and {second}, the second tapered", () => V(Extrude(square, first, Two(second, 0, 10))), volume is null ? null : 100 * Math.Abs(first) + Lean(second, 10));
        }
        foreach (var angle in new[] { 90, -90, 180, 185, -185, 360, 365, NaN, Infinity })
        {
            Add($"Extrude, second taper {angle}°", () => V(Extrude(square, 3, Two(4, 0, angle))), null);
            Add($"Extrude both ways, second taper {angle}°", () => V(Extrude(square, 3, new ModelExtrudeOptions { BothDirections = true, SecondTaper = Deg(angle) })), null);
            Add($"Extrude up to a face, second taper {angle}°", () => V(Extrude(square, Until.Next, Placement.Translation(0, 0, 6) * new Box(40, 40, 2), Two(4, 0, angle))), null);
        }
        Add("Extrude both ways, second taper 10°", () => V(Extrude(square, 3, new ModelExtrudeOptions { BothDirections = true, SecondTaper = Deg(10) })), 300 + Lean(3, 10));
        Add("Extrude both ways, second taper past its point", () => V(Extrude(square, 3, Two(20, 0, 45))), null);
        Add("Extrude, a second taper to its point", () => V(Extrude(square, 3, Two(5, 0, 45))), 300 + 500 / 3.0);
        Add("Extrude, a second taper of one side", () => V(Extrude(square, 3, new ModelExtrudeOptions { SecondTaper = Deg(10) })), null);
        Add("Extrude, both ways and a second amount", () => V(Extrude(square, 3, new ModelExtrudeOptions { BothDirections = true, SecondAmount = 4 })), null);
        foreach (var start in new[] { 0.0, 5, -5, 1e4 })
            Add($"Extrude from {start}", () => V(Extrude(square, 3, new ModelExtrudeOptions { StartOffset = start })), 300);
        foreach (var bad in new[] { NaN, Infinity, -Infinity })
        {
            Add($"Extrude from {bad}", () => V(Extrude(square, 3, new ModelExtrudeOptions { StartOffset = bad })), null);
            Add($"Extrude up to {bad} past a face", () => V(Extrude(square, Until.Next, Placement.Translation(0, 0, 6) * new Box(40, 40, 2), new ModelExtrudeOptions { EndOffset = bad })), null);
        }
        // The slab's underside is 5 above
        foreach (var (past, volume) in new[] { (0.0, (double?)500), (1, 600), (-1, 400), (-4.99, 1), (-5, null), (-6, null) })
            Add($"Extrude up to {past} past a face", () => V(Extrude(square, Until.Next, Placement.Translation(0, 0, 6) * new Box(40, 40, 2), new ModelExtrudeOptions { EndOffset = past })), volume, 1e-5);
        Add("Extrude past the end of an amount", () => V(Extrude(square, 3, new ModelExtrudeOptions { EndOffset = 1 })), null);

        Size("ThinWall", s => V(Extrude(square, 3, new ModelExtrudeOptions { Thin = ThinWall.Inside(s) })));
        Size("ThinWall outside", s => V(Extrude(square, 3, new ModelExtrudeOptions { Thin = ThinWall.Outside(s) })));
        Size("ThinWall centered", s => V(Extrude(square, 3, new ModelExtrudeOptions { Thin = ThinWall.Centered(s) })));
        Size("ThinWall two sided", s => V(Extrude(square, 3, new ModelExtrudeOptions { Thin = ThinWall.TwoSided(1, s) })));
        Add("ThinWall inside", () => V(Extrude(square, 3, new ModelExtrudeOptions { Thin = ThinWall.Inside(1) })), 108);
        Add("ThinWall outside", () => V(Extrude(square, 3, new ModelExtrudeOptions { Thin = ThinWall.Outside(1) })), 132);
        Add("ThinWall inside, as thick as there is", () => V(Extrude(square, 3, new ModelExtrudeOptions { Thin = ThinWall.Inside(4.999) })), 3 * (100 - 0.002 * 0.002));
        Add("ThinWall inside, thicker", () => V(Extrude(square, 3, new ModelExtrudeOptions { Thin = ThinWall.Inside(6) })), null);
        foreach (var bad in new[] { 0, NaN, Infinity })
            Add($"ThinWall by {bad}", () => V(Extrude(square, bad, new ModelExtrudeOptions { Thin = ThinWall.Inside(1) })), null);
        foreach (var angle in new[] { 90.0, 185, NaN })
            Add($"ThinWall tapered {angle}°", () => V(Extrude(square, 3, new ModelExtrudeOptions { Thin = ThinWall.Inside(1), Taper = Deg(angle) })), null);

        // A square of 2 whose middle is 5 from the axis: 40 π a turn
        var section = Placement.FromFrame(Frame3D.At(new Point3D(5, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, -1, 0))) * new Rectangle(2, 2);
        double Turned(double first, ModelRevolveOptions options) => V(Revolve(section, Axis3D.ZAxis, Deg(first), options));
        foreach (var (first, second, total) in new[] { (90.0, 90.0, (double?)180), (90, 0, 90), (180, 180, 360), (300, 60 * (1 + 1e-13), 360), (120.1, 239.9, 360), (300, 60 + 1e-8, 360), (-90, 45, 135), (300, 90, null), (90, -45, null), (90, 361, null),
                                                       (90, NaN, null), (90, Infinity, null), (0, 90, null), (361, 10, null), (NaN, 90, null) })
            Add($"Revolve {first}° and {second}°", () => Turned(first, new ModelRevolveOptions { SecondAngle = Deg(second) }), total * 40 * Pi / 360);
        foreach (var (each, total) in new[] { (90.0, (double?)180), (-90, 180), (180, 360), (180 * (1 + 1e-13), 360), (181, null), (360, null), (0, null), (NaN, null) })
            Add($"Revolve both ways {each}°", () => Turned(each, new ModelRevolveOptions { BothDirections = true }), total * 40 * Pi / 360);
        Add("Revolve both ways and a second angle", () => Turned(90, new ModelRevolveOptions { BothDirections = true, SecondAngle = Deg(20) }), null);

        Part block = new Box(30, 30, 10, align: new Alignment(Align.Center, Align.Center, Align.Maximum));
        Placement[] top = [Placement.Translation(0, 0, 0)];
        double Taken(Result<Part> cut) => 9000 - V(cut);
        ModelHoleOptions Point(double angle) => new() { DrillPoint = Deg(angle) };
        foreach (var angle in new[] { 0, 180, -90, 200, 450, NaN, Infinity })
        {
            Add($"CutHole, a point of {angle}°", () => Taken(CutHole(block, top, 3, 5, Point(angle))), null);
            Add($"CutCounterBoreHole, a point of {angle}°", () => Taken(CutCounterBoreHole(block, top, 2, 3, 2, 5, Point(angle))), null);
            Add($"CutCounterSinkHole, a point of {angle}°", () => Taken(CutCounterSinkHole(block, top, 2, 3, Deg(90), 5, Point(angle))), null);
        }
        foreach (var angle in new[] { 90.0, 118, 179 })
            Add($"CutHole, a point of {angle}°", () => Taken(CutHole(block, top, 3, 5, Point(angle))), 45 * Pi + 9 * Pi / Math.Tan(angle * Pi / 360));
        Add("CutHole right through, a point", () => Taken(CutHole(block, top, 3, null, Point(118))), null);
        Add("CutHole, a far head", () => Taken(CutHole(block, top, 3, null, new ModelHoleOptions { FarSide = true })), null);
        // Countersinks cut off by the hole's floor, with a point below it
        double Tip(double r) => Pi * r * r * r / 3;
        Add("CutCounterSinkHole, its cone cut off, a point", () => Taken(CutCounterSinkHole(block, top, 2, 4, Deg(90), 3, Point(90))), Frustum(4, 2, 2) + 4 * Pi + Tip(2));
        Add("CutCounterSinkHole, its cone cut off where it meets the hole, a point", () => Taken(CutCounterSinkHole(block, top, 2, 4, Deg(90), 2, Point(90))), Frustum(4, 2, 2) + Tip(2));
        Add("CutCounterSinkHole, its cone cut off wider than the hole, a point", () => Taken(CutCounterSinkHole(block, top, 2, 4, Deg(90), 1.5, Point(90))), Frustum(4, 2.5, 1.5) + Tip(2));
        Add("CutCounterSinkHole, its cone cut off", () => Taken(CutCounterSinkHole(block, top, 2, 4, Deg(90), 3)), Frustum(4, 2, 2) + 4 * Pi);
        Add("CutCounterSinkHole, a far head", () => Taken(CutCounterSinkHole(block, top, 2, 4, Deg(90), null, new ModelHoleOptions { FarSide = true })), 40 * Pi + Frustum(4, 2, 2) - 8 * Pi);
        Add("CutCounterSinkHole, a far head, blind", () => Taken(CutCounterSinkHole(block, top, 2, 4, Deg(90), 5, new ModelHoleOptions { FarSide = true })), null);

        // A gusset-like wall between two walls 20 apart, from a line 5 above the floor of a channel
        Part channel = new Part(new Box(24, 20, 2, align: new Alignment(Align.Center, Align.Center, Align.Maximum)))
            + Placement.Translation(-11, 0, 4) * new Box(2, 20, 8) + Placement.Translation(11, 0, 4) * new Box(2, 20, 8);
        var held = channel.Volume;
        var line = new Line(new Point3D(-10, 0, 5), new Point3D(10, 0, 5));
        double Rib1(double thickness, Vector3D way, ModelRibOptions? options = null) => V(Rib(channel, line, way, thickness, options)) - held;
        Vector3D down = new(0, 0, -1);
        Size("Rib thickness", s => Rib1(s, down));
        Size("Rib depth", s => Rib1(1, down, new ModelRibOptions { Depth = s }));
        Size("Web thickness", s => V(Web(channel, [line], down, s)) - held);
        Add("Rib", () => Rib1(1, down), 100, 1e-5);
        Add("Rib 2 deep", () => Rib1(1, down, new ModelRibOptions { Depth = 2 }), 40, 1e-5);
        Add("Rib 5 deep", () => Rib1(1, down, new ModelRibOptions { Depth = 5 }), 100, 1e-5);
        Add("Rib 50 deep", () => Rib1(1, down, new ModelRibOptions { Depth = 50 }), 100, 1e-5);
        foreach (var way in new[] { Vector3D.Zero, new Vector3D(NaN, 0, 0), new Vector3D(Infinity, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1) })
            Add($"Rib toward ({way.X}, {way.Y}, {way.Z})", () => Rib1(1, way), null);

        Part cube = new Box(10, 10, 10);
        Size("Chamfer of a corner", s => V(Chamfer(cube, cube.Shape.Vertices().Take(1), s)));
        foreach (var (d, exists) in new[] { (3.0, true), (10, true), (10 * (1 + 1e-13), true), (10.01, false) })
            Add($"Chamfer of a corner by {d}", () => 1000 - V(Chamfer(cube, cube.Shape.Vertices().Take(1), d)), exists ? d * d * d / 6 : null);
        foreach (var bad in new[] { NaN, Infinity, -5, -6 })
            Add($"BoundingBox with a margin of {bad}", () => V(BoundingBox(cube, bad)), null);
        Add("BoundingBox with a margin", () => V(BoundingBox(cube, 1)), 1728);
        Add("BoundingBox with a margin inwards", () => V(BoundingBox(cube, -1)), 512);

        var path = new Line(O, new Point3D(0, 0, 10));
        Size("Pipe radius", s => V(Of(Pipe(path, s)).Shape));
        Size("Pipe wall", s => V(Of(Pipe(path, 3, s)).Shape));
        foreach (var (wall, exists) in new[] { (1.0, true), (2.999, true), (3, false), (4, false) })
            Add($"Pipe of 3 with a wall of {wall}", () => V(Of(Pipe(path, 3, wall)).Shape), exists ? 10 * Pi * (9 - (3 - wall) * (3 - wall)) : null);
        Add("Pipe, solid", () => V(Of(Pipe(path, 3)).Shape), 90 * Pi);

        var rail = new Line(O, new Point3D(10, 0, 0));
        double Far(Result<CurvePlacements> placed) => Of(placed) is var all ? all.Count + all[^1].Frame.Origin.X / 100 : 0;
        Size("CurvePlacements spacing", s => Far(CurvePlacements.BySpacing(rail, s)));
        foreach (var count in new[] { 0, -1, int.MaxValue })
            Add($"CurvePlacements, {count}", () => Far(CurvePlacements.ByCount(rail, count)), null);
        Add("CurvePlacements, 1", () => Far(CurvePlacements.ByCount(rail, 1)), 1);
        Add("CurvePlacements, 5", () => Far(CurvePlacements.ByCount(rail, 5)), 5.1);
        Add("CurvePlacements, 5, the end left out", () => Far(CurvePlacements.ByCount(rail, 5, endpoint: false)), 5.08);
        Add("CurvePlacements 2.5 apart", () => Far(CurvePlacements.BySpacing(rail, 2.5)), 5.1);
        Add("CurvePlacements 3 apart", () => Far(CurvePlacements.BySpacing(rail, 3)), 4.09);
        Add("CurvePlacements 20 apart", () => Far(CurvePlacements.BySpacing(rail, 20)), 1);
        Add("CurvePlacements 3 apart, 5", () => Far(CurvePlacements.BySpacing(rail, 3, 5)), null);
        Add("CurvePlacements up nothing", () => Far(CurvePlacements.ByCount(rail, 5, up: Vector3D.Zero)), null);
    }
}
