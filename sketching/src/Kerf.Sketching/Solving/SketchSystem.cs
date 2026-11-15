using Kerf.Sketching.Numerics;

namespace Kerf.Sketching.Solving;

/// <summary>What is checked once the equations hold, which no equation can say (sketching/docs/equations.md, "Checks").</summary>
internal enum CheckKind : byte
{
    /// <summary>An angle met, not its opposite: c·dot(u, v) + s·cross(u, v) &gt; 0 (an Angle term's indices and c, s).</summary>
    AngleSense,

    /// <summary>A point within an arc's sweep or at its ends: P at I0; the arc's centre, start, end at I1..I3.</summary>
    InSweep,

    /// <summary>A point between a line's ends: P at I0, A and B at I1, I2.</summary>
    WithinSegment,
}

internal readonly record struct Check(int Owner, CheckKind Kind, int I0, int I1, int I2, int I3 = -1, double C = 0, double S = 0);

/// <summary>
/// A sketch as equations: its variables, in a canonical order, and its residual rows (decision 31003). The order is
/// that of the ids (ordinal), not of insertion: entities by id give the variables, each entity's points in a fixed order
/// (then a circle's radius); driving constraints by id, then arcs by id, give the rows. So two sketches with the same
/// entities and constraints, added in any order, are the same system and solve to the same bits.
/// </summary>
internal sealed class SketchSystem
{
    private readonly Dictionary<string, int> _offsets = new(StringComparer.Ordinal);   // lookup only, never iterated
    private readonly List<Row> _rows = [];
    private readonly List<string> _owners = [];
    private readonly List<Check> _checks = [];

    public SketchSystem(ConstrainedSketch sketch)
    {
        Sketch = sketch;
        Entities = [.. sketch.Entities.OrderBy(e => e.Id, StringComparer.Ordinal)];
        int n = 0;
        Span<double> c = stackalloc double[7];
        var start = new List<double>();
        foreach (var e in Entities)
        {
            _offsets.Add(e.Id, n);
            int count = ConstrainedSketch.Coordinates(e, c);
            for (int i = 0; i < count; i++)
                start.Add(c[i]);
            n += count;
        }

        VariableCount = n;
        Start = [.. start];

        foreach (var constraint in sketch.Constraints.OrderBy(k => k.Id, StringComparer.Ordinal))
        {
            if (!constraint.IsDriven)
                AddConstraint(constraint);
        }

        foreach (var e in Entities)
        {
            if (e is SketchArc)
            {
                // The arc's own equation: |start − centre| = |end − centre|
                int owner = Owner(e.Id);
                int o = _offsets[e.Id];
                _rows.Add(new Row(owner, Term.Distance(o, o + 2), Term.Distance(o, o + 4, -1)));
            }
        }

        Rows = [.. _rows];
        Owners = [.. _owners];
        Checks = [.. _checks];
    }

    public ConstrainedSketch Sketch { get; }

    /// <summary>The entities in the variables' order (by id, ordinal).</summary>
    public SketchEntity[] Entities { get; }

    public int VariableCount { get; }

    /// <summary>The drawn positions, the solve's start.</summary>
    public double[] Start { get; }

    public Row[] Rows { get; }

    /// <summary>The ids rows and checks belong to, in the order they were first given rows.</summary>
    public string[] Owners { get; }

    public Check[] Checks { get; }

    public int Offset(string entityId) => _offsets[entityId];

    private int Owner(string id)
    {
        if (_owners.Count == 0 || _owners[^1] != id)
            _owners.Add(id);
        return _owners.Count - 1;
    }

    private SketchEntity EntityOf(string reference) => Sketch.Entity(reference);

    // A point reference's x index
    private int P(string reference)
    {
        var (entity, index) = Sketch.ResolvePoint(reference, nameof(reference));
        return _offsets[entity.Id] + 2 * index;
    }

    // A line's start and end indices
    private (int A, int B) L(string id)
    {
        int o = _offsets[id];
        return (o, o + 2);
    }

    // A circle's or arc's centre index
    private int Center(string id) => _offsets[id];

    // c·radius of a circle (its variable) or an arc (|start − centre|)
    private Term Radius(string id, double c)
    {
        int o = _offsets[id];
        return EntityOf(id) is SketchCircle ? Term.Linear(o + 2, c) : Term.Distance(o, o + 2, c);
    }

    private double X(int index) => Start[index];

    // +1 if the drawn value is >= 0, else -1: the side a constraint keeps as drawn
    private static double Side(double drawn) => drawn >= 0 ? 1.0 : -1.0;

    // cross(B − A, X − A) at the drawn positions
    private double DrawnCross(int x, int a, int b) =>
        (X(b) - X(a)) * (X(x + 1) - X(a + 1)) - (X(b + 1) - X(a + 1)) * (X(x) - X(a));

    private double DrawnRadius(string id)
    {
        int o = _offsets[id];
        if (EntityOf(id) is SketchCircle)
            return X(o + 2);
        double dx = X(o + 2) - X(o), dy = X(o + 3) - X(o + 1);
        return Math.Sqrt(dx * dx + dy * dy);
    }

    private void Add(int owner, Term t1, double constant = 0) => _rows.Add(new Row(owner, t1, constant));

    private void Add(int owner, Term t1, Term t2, double constant = 0) => _rows.Add(new Row(owner, t1, t2, constant));

    private void AddConstraint(SketchConstraint k)
    {
        int owner = Owner(k.Id);
        var refs = k.References;
        switch (k.Kind)
        {
            case SketchConstraintKind.Coincident:
            {
                int p = P(refs[0]), q = P(refs[1]);
                Add(owner, Term.Linear(p, 1, q, -1));
                Add(owner, Term.Linear(p + 1, 1, q + 1, -1));
                break;
            }

            case SketchConstraintKind.On:
            {
                int p = P(refs[0]);
                switch (EntityOf(refs[1]))
                {
                    case SketchLine:
                    {
                        var (a, b) = L(refs[1]);
                        Add(owner, Term.PointLine(p, a, b));
                        if (k.WithinEnds)
                            _checks.Add(new Check(owner, CheckKind.WithinSegment, p, a, b));
                        break;
                    }

                    default:
                    {
                        int c = Center(refs[1]);
                        Add(owner, Term.Distance(c, p), Radius(refs[1], -1));
                        if (k.WithinEnds)
                            _checks.Add(new Check(owner, CheckKind.InSweep, p, c, c + 2, c + 4));
                        break;
                    }
                }

                break;
            }

            case SketchConstraintKind.Horizontal or SketchConstraintKind.Vertical:
            {
                int axis = k.Kind == SketchConstraintKind.Horizontal ? 1 : 0;
                var (p, q) = refs.Length == 1 ? L(refs[0]) : (P(refs[0]), P(refs[1]));
                Add(owner, Term.Linear(q + axis, 1, p + axis, -1));
                break;
            }

            case SketchConstraintKind.Parallel:
            {
                var (a1, b1) = L(refs[0]);
                var (a2, b2) = L(refs[1]);
                Add(owner, Term.Angle(a1, b1, a2, b2, 1, 0));
                break;
            }

            case SketchConstraintKind.Perpendicular:
            {
                var (a1, b1) = L(refs[0]);
                var (a2, b2) = L(refs[1]);
                Add(owner, Term.Angle(a1, b1, a2, b2, 0, 1));
                break;
            }

            case SketchConstraintKind.Collinear:
            {
                var (a1, b1) = L(refs[0]);
                var (a2, b2) = L(refs[1]);
                Add(owner, Term.Angle(a1, b1, a2, b2, 1, 0));
                Add(owner, Term.PointLine(a1, a2, b2));
                break;
            }

            case SketchConstraintKind.Tangent:
                AddTangent(owner, refs[0], refs[1]);
                break;

            case SketchConstraintKind.Equal:
                if (EntityOf(refs[0]) is SketchLine)
                {
                    var (a1, b1) = L(refs[0]);
                    var (a2, b2) = L(refs[1]);
                    Add(owner, Term.Distance(a1, b1), Term.Distance(a2, b2, -1));
                }
                else
                {
                    Add(owner, Radius(refs[0], 1), Radius(refs[1], -1));
                }

                break;

            case SketchConstraintKind.Concentric:
            {
                int c1 = Center(refs[0]), c2 = Center(refs[1]);
                Add(owner, Term.Linear(c1, 1, c2, -1));
                Add(owner, Term.Linear(c1 + 1, 1, c2 + 1, -1));
                break;
            }

            case SketchConstraintKind.Midpoint:
            {
                int p = P(refs[0]);
                if (EntityOf(refs[1]) is SketchLine)
                {
                    var (a, b) = L(refs[1]);
                    Add(owner, Term.Linear(p, 1, a, -0.5, b, -0.5));
                    Add(owner, Term.Linear(p + 1, 1, a + 1, -0.5, b + 1, -0.5));
                }
                else
                {
                    int c = Center(refs[1]);
                    Add(owner, Term.Distance(c, p), Term.Distance(c, c + 2, -1));
                    Add(owner, Term.Bisector(p, c + 2, c + 4));
                    _checks.Add(new Check(owner, CheckKind.InSweep, p, c, c + 2, c + 4));
                }

                break;
            }

            case SketchConstraintKind.Symmetric:
            {
                int p = P(refs[0]), q = P(refs[1]);
                string about = refs[2];
                if (!about.Contains('.') && EntityOf(about) is SketchLine)
                {
                    var (a, b) = L(about);
                    Add(owner, Term.PointLine(p, a, b, 1, q));         // the middle of PQ on the line
                    Add(owner, Term.Angle(p, q, a, b, 0, 1));         // PQ perpendicular to it
                }
                else
                {
                    int m = P(about);
                    Add(owner, Term.Linear(p, 0.5, q, 0.5, m, -1));
                    Add(owner, Term.Linear(p + 1, 0.5, q + 1, 0.5, m + 1, -1));
                }

                break;
            }

            case SketchConstraintKind.Fix:
                AddFix(owner, refs[0], k.Anchor!);
                break;

            case SketchConstraintKind.Distance:
            {
                double v = k.Value!.Value;
                bool firstLine = IsLine(refs[0]), secondLine = IsLine(refs[1]);
                if (firstLine && secondLine)
                {
                    var (a1, _) = L(refs[0]);
                    var (a2, b2) = L(refs[1]);
                    Add(owner, Term.PointLine(a1, a2, b2, Side(DrawnCross(a1, a2, b2))), -v);
                }
                else if (firstLine || secondLine)
                {
                    var (a, b) = L(firstLine ? refs[0] : refs[1]);
                    int p = P(firstLine ? refs[1] : refs[0]);
                    Add(owner, Term.PointLine(p, a, b, Side(DrawnCross(p, a, b))), -v);
                }
                else
                {
                    Add(owner, Term.Distance(P(refs[0]), P(refs[1])), -v);
                }

                break;
            }

            case SketchConstraintKind.HorizontalDistance or SketchConstraintKind.VerticalDistance:
            {
                int axis = k.Kind == SketchConstraintKind.HorizontalDistance ? 0 : 1;
                int p = P(refs[0]) + axis, q = P(refs[1]) + axis;
                double s = Side(X(q) - X(p));
                Add(owner, Term.Linear(q, s, p, -s), -k.Value!.Value);
                break;
            }

            case SketchConstraintKind.Length:
            {
                var (a, b) = L(refs[0]);
                Add(owner, Term.Distance(a, b), -k.Value!.Value);
                break;
            }

            case SketchConstraintKind.Radius:
                Add(owner, Radius(refs[0], 1), -k.Value!.Value);
                break;

            case SketchConstraintKind.Diameter:
                Add(owner, Radius(refs[0], 1), -0.5 * k.Value!.Value);
                break;

            case SketchConstraintKind.Angle:
            {
                var (a1, b1) = L(refs[0]);
                var (a2, b2) = L(refs[1]);
                var (cos, sin) = KerfAngles.CosSinDegrees(k.Value!.Value);
                Add(owner, Term.Angle(a1, b1, a2, b2, cos, sin));
                _checks.Add(new Check(owner, CheckKind.AngleSense, a1, b1, a2, b2, cos, sin));
                break;
            }

            case SketchConstraintKind.Sweep:
            {
                int c = Center(refs[0]);
                var (cos, sin) = KerfAngles.CosSinDegrees(k.Value!.Value);
                Add(owner, Term.Angle(c, c + 2, c, c + 4, cos, sin));
                _checks.Add(new Check(owner, CheckKind.AngleSense, c, c + 2, c, c + 4, cos, sin));
                break;
            }
        }
    }

    private bool IsLine(string reference) => !reference.Contains('.') && EntityOf(reference) is SketchLine;

    private void AddTangent(int owner, string first, string second)
    {
        if (first.Contains('.'))
        {
            // At given end points
            var (ea, ia) = Sketch.ResolvePoint(first, nameof(first));
            var (eb, ib) = Sketch.ResolvePoint(second, nameof(second));
            if (ea is SketchLine || eb is SketchLine)
            {
                // The line along the arc's tangent at the arc's end: (P − c)·d = 0, scaled by |d| to |P − c|·cos
                var (line, arc, arcIndex) = ea is SketchLine ? (ea, eb, ib) : (eb, ea, ia);
                var (a, b) = L(line.Id);
                int c = Center(arc.Id);
                Add(owner, Term.Angle(c, c + 2 * arcIndex, a, b, 0, 1));
            }
            else
            {
                // The two radii through the end points in line: cross(P₁ − c₁, P₂ − c₂)/|P₂ − c₂| = 0
                int c1 = Center(ea.Id), c2 = Center(eb.Id);
                Add(owner, Term.Angle(c1, c1 + 2 * ia, c2, c2 + 2 * ib, 1, 0));
            }

            return;
        }

        var e1 = EntityOf(first);
        var e2 = EntityOf(second);
        if (e1 is SketchLine || e2 is SketchLine)
        {
            // The centre at a radius from the line, on the side drawn
            var (line, round) = e1 is SketchLine ? (first, second) : (second, first);
            var (a, b) = L(line);
            int c = Center(round);
            Add(owner, Term.PointLine(c, a, b, Side(DrawnCross(c, a, b))), Radius(round, -1));
            return;
        }

        // Two circles or arcs: outside each other (|c₂ − c₁| = r₁ + r₂) or one inside the other (|c₂ − c₁| = ±(r₁ − r₂)),
        // whichever the drawing is nearer
        int k1 = Center(first), k2 = Center(second);
        double dx = X(k2) - X(k1), dy = X(k2 + 1) - X(k1 + 1);
        double drawn = Math.Sqrt(dx * dx + dy * dy);
        double r1 = DrawnRadius(first), r2 = DrawnRadius(second);
        if (Math.Abs(drawn - (r1 + r2)) <= Math.Abs(drawn - Math.Abs(r1 - r2)))
        {
            _rows.Add(new Row(owner, Term.Distance(k1, k2), Radius(first, -1), Radius(second, -1), 0));
        }
        else
        {
            double s = Side(r1 - r2);
            _rows.Add(new Row(owner, Term.Distance(k1, k2), Radius(first, -s), Radius(second, s), 0));
        }
    }

    private void AddFix(int owner, string target, SketchEntity anchor)
    {
        if (target.Contains('.') || anchor is SketchPoint)
        {
            var at = ((SketchPoint)anchor).Position;
            int p = P(target);
            Add(owner, Term.Linear(p, 1), -at.X);
            Add(owner, Term.Linear(p + 1, 1), -at.Y);
            return;
        }

        int o = _offsets[target];
        switch (anchor)
        {
            case SketchLine line:
                FixPoint(owner, o, line.Start);
                FixPoint(owner, o + 2, line.End);
                break;
            case SketchCircle circle:
                FixPoint(owner, o, circle.Center);
                Add(owner, Term.Linear(o + 2, 1), -circle.Radius);
                break;
            case SketchArc arc:
            {
                // The centre and start, and the end along the arc's tangent there: the arc's own equation holds the rest,
                // so the fix is no more equations than the arc's freedoms
                FixPoint(owner, o, arc.Center);
                FixPoint(owner, o + 2, arc.Start);
                double rx = arc.End.X - arc.Center.X, ry = arc.End.Y - arc.Center.Y;
                double r = Math.Sqrt(rx * rx + ry * ry);
                if (r == 0)
                {
                    FixPoint(owner, o + 4, arc.End);
                }
                else
                {
                    double tx = -ry / r, ty = rx / r;
                    Add(owner, Term.Linear(o + 4, tx, o + 5, ty), -(tx * arc.End.X + ty * arc.End.Y));
                }

                break;
            }
        }
    }

    private void FixPoint(int owner, int p, Point2D at)
    {
        Add(owner, Term.Linear(p, 1), -at.X);
        Add(owner, Term.Linear(p + 1, 1), -at.Y);
    }
}
