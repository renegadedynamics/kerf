using System.Collections.Immutable;
using Kerf.Sketching.Solving;

namespace Kerf.Sketching;

/// <summary>
/// A spline (unit 19D2): a non-rational B-spline of degree <see cref="Degree"/> controlled by its
/// <see cref="ControlPoints"/>, clamped, so it starts at the first control point and ends at the last, along the first and
/// last legs of its control polygon, with uniform knots (<see cref="Knots"/>). Its control points are sketch points,
/// <c>id.start</c>, <c>id.p1</c>, <c>id.p2</c>, …, <c>id.end</c> (the second is <c>p1</c>, the one before the last
/// <c>p</c>{count − 2}), and every point constraint applies to them.
/// </summary>
/// <remarks>
/// Its parameter runs from 0 at the start to <see cref="Spans"/> at the end, one per span between knots. The curve is
/// exactly the kernel's B-spline of these control points, knots and degree (sketching/docs/model.md).
/// </remarks>
public sealed record SketchSpline : SketchEntity
{
    private readonly string[] _names;

    internal SketchSpline(string id, ImmutableArray<Point2D> controlPoints, int degree, string[]? names = null) : base(id)
    {
        ControlPoints = controlPoints;
        Degree = degree;
        _names = names ?? Names(controlPoints.Length);
        var knots = ImmutableArray.CreateBuilder<double>(controlPoints.Length + degree + 1);
        for (int i = 0; i < controlPoints.Length + degree + 1; i++)
            knots.Add(SplineBasis.Knot(i, degree, controlPoints.Length));
        Knots = knots.MoveToImmutable();
    }

    /// <summary>Its control points, from <see cref="Start"/> to <see cref="End"/>.</summary>
    public ImmutableArray<Point2D> ControlPoints { get; }

    /// <summary>Its degree, from 1 to 9: 3, a cubic, unless given otherwise.</summary>
    public int Degree { get; }

    /// <summary>
    /// Its knots, as many as its control points and its degree and one more: 0 repeated <see cref="Degree"/> + 1 times,
    /// then 1, 2, …, <see cref="Spans"/> − 1, then <see cref="Spans"/> repeated <see cref="Degree"/> + 1 times.
    /// </summary>
    public ImmutableArray<double> Knots { get; }

    /// <summary>How many spans it has between knots: its control points less its degree. Its parameter runs from 0 to this.</summary>
    public int Spans => ControlPoints.Length - Degree;

    /// <summary>Where it starts: its first control point.</summary>
    public Point2D Start => ControlPoints[0];

    /// <summary>Where it ends: its last control point.</summary>
    public Point2D End => ControlPoints[^1];

    /// <summary>
    /// Its point at <paramref name="parameter"/>, from 0 (<see cref="Start"/>) to <see cref="Spans"/> (<see cref="End"/>),
    /// by the solver's own arithmetic (the same bits everywhere).
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="parameter"/> is outside [0, <see cref="Spans"/>].</exception>
    public Point2D Evaluate(double parameter)
    {
        if (!(parameter >= 0 && parameter <= Spans))
            throw new LayerArgumentOutOfRangeException(nameof(parameter), parameter, $"A spline's parameter runs from 0 to its spans ({Spans}).");
        var c = Coordinates();
        var (x, _, _) = SplineBasis.Curve(c, 0, ControlPoints.Length, Degree, parameter);
        var (y, _, _) = SplineBasis.Curve(c, 1, ControlPoints.Length, Degree, parameter);
        return new(x, y);
    }

    internal override ReadOnlySpan<string> PointNames => _names;

    internal override Point2D PointAt(int index) => ControlPoints[index];

    internal override SketchEntity With(ReadOnlySpan<double> c)
    {
        var points = ImmutableArray.CreateBuilder<Point2D>(ControlPoints.Length);
        for (int i = 0; i < ControlPoints.Length; i++)
            points.Add(new(c[2 * i], c[2 * i + 1]));
        return new SketchSpline(Id, points.MoveToImmutable(), Degree, _names);
    }

    /// <inheritdoc/>
    public bool Equals(SketchSpline? other) =>
        other is not null && Id == other.Id && Degree == other.Degree && ControlPoints.SequenceEqual(other.ControlPoints);

    /// <inheritdoc/>
    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Id, StringComparer.Ordinal);
        hash.Add(Degree);
        foreach (var p in ControlPoints)
            hash.Add(p);
        return hash.ToHashCode();
    }

    // x₀, y₀, x₁, y₁, …
    private double[] Coordinates()
    {
        var c = new double[2 * ControlPoints.Length];
        for (int i = 0; i < ControlPoints.Length; i++)
        {
            c[2 * i] = ControlPoints[i].X;
            c[2 * i + 1] = ControlPoints[i].Y;
        }

        return c;
    }

    // "start", "p1", …, "p{count − 2}", "end"
    private static string[] Names(int count)
    {
        var names = new string[count];
        names[0] = "start";
        for (int i = 1; i < count - 1; i++)
            names[i] = "p" + i.ToString(System.Globalization.CultureInfo.InvariantCulture);
        names[^1] = "end";
        return names;
    }
}
