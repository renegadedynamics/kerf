using Kerf.Sketching.Numerics;

namespace Kerf.Sketching.Solving;

/// <summary>What is checked once the equations hold, which no equation can say (sketching/docs/equations.md, "Checks").</summary>
internal enum CheckKind : byte
{
    /// <summary>An angle met, not its opposite: c·dot(u, v) + s·cross(u, v) &gt; 0 (an Angle term's indices and c, s).</summary>
    AngleSense,

    /// <summary>A point within an arc's sweep or at its ends: P at I0; the arc's centre, start, end at I1..I3.</summary>
    InSweep,

    /// <summary>A point on a spline between its ends: its parameter, at I0, from 0 to the spline's spans, C (unit 19D2).</summary>
    WithinSpline,

    /// <summary>A point between a line's ends: P at I0, A and B at I1, I2.</summary>
    WithinSegment,

    /// <summary>
    /// A tangency of a line and a circle or arc written at their shared point (unit 17E), kept on the side drawn:
    /// C·cross(B − A, c − A) &gt; 0, the centre c at I0, the line's A and B at I1 and I2.
    /// </summary>
    TangentSide,

    /// <summary>
    /// A tangency of two circles or arcs written at their shared point (unit 17E), outside each other (C = −1) or one
    /// inside the other (C = 1) as drawn: C·dot(P₁ − c₁, P₂ − c₂) &gt; 0, with c₁, P₁, c₂, P₂ at I0..I3; inside, also the
    /// first the larger as drawn (S = 1) or the smaller (S = −1).
    /// </summary>
    TangentTouch,

    /// <summary>
    /// A tangency of an ellipse and a curve written at their shared point (unit 19D1), outside each other (C = −1) or one
    /// inside the other (C = 1) as drawn: C·dot(w₁, w₂) &gt; 0, w the curves' outward normals at P₁ (I0) and P₂ (I3); the
    /// ellipse's centre at I1 and minor radius at I2; the second's centre at I4 and minor radius at I5, or -1 for a circle
    /// or arc.
    /// </summary>
    NormalTouch,

    /// <summary>
    /// A tangency of an ellipse and a curve with no point in common by the constraints (unit 19D1): no equation of + − × ÷
    /// and √ says where they touch, so it isn't written, and never holds.
    /// </summary>
    Unwritable,
}

/// <summary>
/// A constraint that keeps the side it was drawn on, drawn on neither (within the tolerance), with a distance to meet that
/// isn't zero, so the solve chose the side (Swarf's request 25): its owner, how it was drawn in words, and the entities
/// concerned, by id.
/// </summary>
internal readonly record struct ChosenSide(int Owner, string Drawn, string[] Entities);

/// <summary>
/// A line an angle's row, a horizontal or a vertical reads (unit K4): its id, its start's index, its length as drawn, and
/// whether a dimension of its own sizes it (a <c>Length</c>), so that a line shrunk to meet the angle can be told from one
/// sized so. <see cref="FarRows"/> are the owners of those of its rows drawn more than 45° from holding.
/// </summary>
internal sealed record AngleLine(string Id, int Start, double Drawn, bool Sized, int[] FarRows);

/// <summary>A tangency between curves written as a distance (no point in common by the constraints), as drawn: outside each other or not.</summary>
internal readonly record struct CurveTangent(int Owner, string First, string Second, bool Outside);

/// <summary>
/// An offset of an arc or circle (Swarf's request 36), whose copy is turned inside out where the distance reaches the
/// original's radius: the constraint's owner, the copy's and original's ids, the original's centre index and its rim (a
/// circle's radius variable, or an arc's start), and the distance. Checked after the solve, as no row can say it.
/// </summary>
internal readonly record struct OffsetRadius(int Owner, string Copy, string Original, int Center, int Rim, bool IsCircle, double Distance)
{
    /// <summary>The original's radius less the distance, at <paramref name="x"/>: the copy's radius, while it is positive.</summary>
    public double Left(ReadOnlySpan<double> x)
    {
        if (IsCircle)
            return x[Rim] - Distance;
        double dx = x[Rim] - x[Center], dy = x[Rim + 1] - x[Center + 1];
        return Math.Sqrt(dx * dx + dy * dy) - Distance;
    }
}

internal readonly record struct Check(int Owner, CheckKind Kind, int I0, int I1, int I2, int I3 = -1, double C = 0, double S = 0, int I4 = -1, int I5 = -1);

/// <summary>
/// A sketch as equations: its variables, in a canonical order, and its residual rows (decision 2482). The order is
/// that of the ids (ordinal), not of insertion: entities by id give the variables, each entity's points in a fixed order
/// (then a circle's radius); driving constraints by id, then arcs by id, give the rows. So two sketches with the same
/// entities and constraints, added in any order, are the same system and solve to the same bits.
/// After the entities' coordinates come the parameters of the points held on splines, one for each such <c>On</c>, by
/// the constraints' ids (unit 19D2).
/// </summary>
internal sealed class SketchSystem
{
    private readonly Dictionary<string, int> _offsets = new(StringComparer.Ordinal);   // lookup only, never iterated
    private readonly List<Row> _rows = [];
    private readonly List<string> _owners = [];
    private readonly List<Check> _checks = [];
    private readonly List<CurveTangent> _curveTangents = [];
    private readonly List<ChosenSide> _chosenSides = [];
    private readonly List<OffsetRadius> _offsetRadii = [];
    private readonly HashSet<string> _copies = new(StringComparer.Ordinal);                  // membership only: entities an image constraint holds
    private readonly int[] _together;                                                        // each point's class of points held together, by x index
    private readonly Dictionary<string, List<int>> _heldOn = new(StringComparer.Ordinal);   // lookup only: the points held on each curve, by x index
    private readonly Dictionary<string, int> _parameters;                                    // lookup only: each On a spline's parameter, by the constraint's id

    /// <summary>
    /// The sketch's system; with <paramref name="layout"/>, a system of some of that system's constraints over its
    /// variables, its parameters on splines and their starts included (what the diagnostics solve subsets of).
    /// </summary>
    public SketchSystem(ConstrainedSketch sketch, SketchSystem? layout = null)
    {
        TurnedParts = layout?.TurnedParts ?? new(StringComparer.Ordinal);
        Sketch = sketch;
        Entities = [.. sketch.Entities.OrderBy(e => e.Id, StringComparer.Ordinal)];
        int n = 0;
        var start = new List<double>();
        Span<double> small = stackalloc double[16];
        foreach (var e in Entities)
        {
            _offsets.Add(e.Id, n);
            int count = e.CoordinateCount;
            Span<double> c = count <= small.Length ? small : new double[count];
            ConstrainedSketch.Coordinates(e, c);
            for (int i = 0; i < count; i++)
                start.Add(c[i]);
            n += count;
        }

        if (layout is not null)
        {
            _parameters = layout._parameters;
            Parameters = layout.Parameters;
            VariableCount = layout.VariableCount;
            Start = layout.Start;
        }
        else
        {
            // After the coordinates, a parameter for each point held on a spline, by the constraint's id, starting at the
            // point of the spline as drawn nearest the point as drawn (unit 19D2)
            _parameters = new(StringComparer.Ordinal);
            var parameters = new List<string>();
            var drawn = start.ToArray();
            foreach (var k in sketch.Constraints.Where(k => k.Kind == SketchConstraintKind.On).OrderBy(k => k.Id, StringComparer.Ordinal))
            {
                if (sketch.Entity(k.References[1]) is not SketchSpline spline)
                    continue;
                int p = P(k.References[0]);
                _parameters.Add(k.Id, n);
                parameters.Add(k.Id);
                start.Add(SplineBasis.Nearest(drawn, _offsets[spline.Id], spline.ControlPoints.Length, spline.Degree, drawn[p], drawn[p + 1]));
                n++;
            }

            Parameters = [.. parameters];
            VariableCount = n;
            Start = [.. start];
        }

        _together = new int[n];
        for (int j = 0; j < n; j++)
            _together[j] = j;

        // Which points are held together, and which are held on which curves, for tangency (unit 17E)
        var driving = sketch.Constraints.Where(k => !k.IsDriven).OrderBy(k => k.Id, StringComparer.Ordinal).ToArray();
        Together(driving);
        foreach (var k in driving)
        {
            if (k.IsCopy)
                _copies.Add(k.References[0]);
        }

        foreach (var constraint in driving)
            AddConstraint(constraint);

        foreach (var e in Entities)
        {
            // Reference geometry's own rows, which hold it where it was projected as a Fix would, so it counts no freedoms
            // and a constraint moving it conflicts with them; they belong to the entity, as an arc's equation does, so no
            // search for a conflict leaves them out (decision 2600)
            if (e.IsReference)
                AddFix(Owner(e.Id), e.Id, e);

            // A copy's own equations follow from its original's, which the image keeps: its constraint holds every one of
            // its coordinates instead, so it adds no freedom (Swarf's request 36)
            if (_copies.Contains(e.Id))
                continue;

            if (e is SketchArc)
            {
                // The arc's own equation: |start − centre| = |end − centre|
                int owner = Owner(e.Id);
                int o = _offsets[e.Id];
                _rows.Add(new Row(owner, Term.Distance(o, o + 2), Term.Distance(o, o + 4, -1)));
            }
            else if (e is SketchEllipseArc)
            {
                // An elliptical arc's own equations: its start and end on its ellipse (unit 19D1)
                int owner = Owner(e.Id);
                int o = _offsets[e.Id];
                _rows.Add(new Row(owner, Term.EllipseOn(o + 4, o, o + 8)));
                _rows.Add(new Row(owner, Term.EllipseOn(o + 6, o, o + 8)));
            }
        }

        Rows = [.. _rows];
        Owners = [.. _owners];
        Checks = [.. _checks];
        CurveTangents = [.. _curveTangents];
        ChosenSides = [.. _chosenSides];
        OffsetRadii = [.. _offsetRadii];
        AngleLines = FindAngleLines(sketch, driving);
    }

    /// <summary>
    /// The parts a turned start solved again (SketchSolver.Run), by the rows turned and the rows connected to them, shared
    /// by a system and the subsets the search for a conflict makes of it (lookup only, never iterated): a part is solved
    /// from the drawing apart from the rest, so the same rows give the same part in every subset that holds them, and the
    /// search, which asks the same few rows many times, solves each once (the review of 7236255dd: 2.3 times the bytes).
    /// One solve's, on one thread.
    /// </summary>
    internal Dictionary<string, (int[] Variables, double[] Values, int Steps)> TurnedParts { get; }

    /// <summary>The lines angles' rows, horizontals and verticals read, in the order of their ids (unit K4).</summary>
    public AngleLine[] AngleLines { get; }

    // The lines the angles' rows read (either direction) and the lines held horizontal or vertical, each with its rows drawn
    // more than 45° from holding: an angle's |sin(φ − θ)| more than its |cos(φ − θ)|, a horizontal line steeper than 45°
    private AngleLine[] FindAngleLines(ConstrainedSketch sketch, SketchConstraint[] driving)
    {
        var lines = new Dictionary<int, string>();   // lookup only: a line's start index to its id
        foreach (var e in Entities)
        {
            if (e is SketchLine && !e.IsReference)
                lines.Add(_offsets[e.Id], e.Id);
        }

        var far = new Dictionary<string, List<int>>(StringComparer.Ordinal);   // lookup only
        var read = new HashSet<string>(StringComparer.Ordinal);                // membership only
        void Note(int start, int end, int owner, bool isFar)
        {
            if (end != start + 2 || !lines.TryGetValue(start, out var id))
                return;
            read.Add(id);
            if (!isFar)
                return;
            if (!far.TryGetValue(id, out var owners))
                far.Add(id, owners = []);
            if (!owners.Contains(owner))
                owners.Add(owner);
        }

        foreach (var row in _rows)
        {
            var t = row.T1;
            if (t.Kind == TermKind.Angle && row.T2.Kind == TermKind.None)
            {
                double ux = X(t.I1) - X(t.I0), uy = X(t.I1 + 1) - X(t.I0 + 1), vx = X(t.I3) - X(t.I2), vy = X(t.I3 + 1) - X(t.I2 + 1);
                double off = t.D0 * (ux * vy - uy * vx) - t.D1 * (ux * vx + uy * vy);
                double along = t.D0 * (ux * vx + uy * vy) + t.D1 * (ux * vy - uy * vx);
                // Only a relation of directions is far from holding in the sense the shrink warning means: a tangency's
                // row turns a radius to a line, and is met by moving the round, not by shrinking the line (the review of
                // 7236255dd: a false warning on a jittered starter, naming its tangency)
                bool relation = _owners[row.Owner] is var id && Sketch.TryGetConstraint(id, out var k)
                                && k.Kind is SketchConstraintKind.Parallel or SketchConstraintKind.Perpendicular or SketchConstraintKind.Collinear
                                    or SketchConstraintKind.Angle;
                bool isFar = relation && Math.Abs(off) > Math.Abs(along);
                Note(t.I0, t.I1, row.Owner, isFar);
                Note(t.I2, t.I3, row.Owner, isFar);
            }
        }

        foreach (var k in driving)
        {
            if (k.Kind is not (SketchConstraintKind.Horizontal or SketchConstraintKind.Vertical) || k.References.Length != 1
                || EntityOf(k.References[0]) is not SketchLine)
                continue;
            var (a, b) = L(k.References[0]);
            double dx = Math.Abs(X(b) - X(a)), dy = Math.Abs(X(b + 1) - X(a + 1));
            int owner = _owners.IndexOf(k.Id);
            if (owner >= 0)
                Note(a, b, owner, k.Kind == SketchConstraintKind.Horizontal ? dy > dx : dx > dy);
        }

        var sized = new HashSet<string>(StringComparer.Ordinal);   // membership only
        foreach (var k in driving)
        {
            if (k.Kind == SketchConstraintKind.Length)
                sized.Add(k.References[0]);
        }

        return [.. read.Order(StringComparer.Ordinal).Select(id =>
        {
            var (a, b) = L(id);
            double dx = X(b) - X(a), dy = X(b + 1) - X(a + 1);
            return new AngleLine(id, a, Math.Sqrt(dx * dx + dy * dy), sized.Contains(id), far.TryGetValue(id, out var owners) ? [.. owners] : []);
        })];
    }

    public ConstrainedSketch Sketch { get; }

    /// <summary>The entities in the variables' order (by id, ordinal).</summary>
    public SketchEntity[] Entities { get; }

    public int VariableCount { get; }

    /// <summary>The constraints holding points on splines whose parameters follow the coordinates, in their order (unit 19D2).</summary>
    public string[] Parameters { get; }

    /// <summary>The index of the first parameter: the count of the entities' coordinates.</summary>
    public int FirstParameter => VariableCount - Parameters.Length;

    /// <summary>The drawn positions, the solve's start.</summary>
    public double[] Start { get; }

    public Row[] Rows { get; }

    /// <summary>The ids rows and checks belong to, in the order they were first given rows.</summary>
    public string[] Owners { get; }

    public Check[] Checks { get; }

    /// <summary>The tangencies between curves written as distances, in the rows' order (unit 17E).</summary>
    public CurveTangent[] CurveTangents { get; }

    /// <summary>The constraints whose side the solve chose, drawn on neither, in the rows' order (Swarf's request 25).</summary>
    public ChosenSide[] ChosenSides { get; }

    /// <summary>The offsets of arcs and circles, checked after the solve for a copy turned inside out.</summary>
    public OffsetRadius[] OffsetRadii { get; }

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

    // A circle's, arc's or ellipse's centre index (an ellipse's major axis's end follows it)
    private int Center(string id) => _offsets[id];

    // An ellipse's or elliptical arc's minor radius's index: its last variable
    private int Minor(string id) => _offsets[id] + EntityOf(id).CoordinateCount - 1;

    // An elliptical arc's start's index (its end follows it)
    private static int EllipseArcStart(int center) => center + 4;

    // c·radius of a circle (its variable) or an arc (|start − centre|)
    private Term Radius(string id, double c)
    {
        int o = _offsets[id];
        return EntityOf(id) is SketchCircle ? Term.Linear(o + 2, c) : Term.Distance(o, o + 2, c);
    }

    private double X(int index) => Start[index];

    // +1 if the drawn value is >= 0, else -1: the side a constraint keeps as drawn
    private static double Side(double drawn) => drawn >= 0 ? 1.0 : -1.0;

    // Whether X was drawn on the line AB within the tolerance: no side of it drawn
    private bool DrawnOn(int x, int a, int b)
    {
        double dx = X(b) - X(a), dy = X(b + 1) - X(a + 1);
        double length = Math.Sqrt(dx * dx + dy * dy);
        return length > 0 && !(Math.Abs(DrawnCross(x, a, b)) > ConstrainedSketch.Tolerance * length);
    }

    // A side the solve will choose: the constraint was drawn on neither, and asks for a distance that isn't zero, so
    // either side is as near (Swarf's request 25). Entities named by the heads of the references, each once.
    private void Chosen(int owner, string drawn, params string[] references) =>
        _chosenSides.Add(new ChosenSide(owner, drawn, [.. references.Select(r => r.Contains('.') ? r[..r.IndexOf('.')] : r).Distinct()]));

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
                    case SketchSpline spline:
                    {
                        // The spline's point at its parameter t less the point, coordinate by coordinate; t within the
                        // spline's ends, checked (unit 19D2)
                        int o = _offsets[spline.Id], t = _parameters[k.Id], count = spline.ControlPoints.Length;
                        Add(owner, Term.SplinePoint(o, count, spline.Degree, t), Term.Linear(p, -1));
                        Add(owner, Term.SplinePoint(o + 1, count, spline.Degree, t), Term.Linear(p + 1, -1));
                        _checks.Add(new Check(owner, CheckKind.WithinSpline, t, -1, -1, C: spline.Spans));
                        break;
                    }

                    case SketchLine:
                    {
                        var (a, b) = L(refs[1]);
                        Add(owner, Term.PointLine(p, a, b));
                        if (k.WithinEnds)
                            _checks.Add(new Check(owner, CheckKind.WithinSegment, p, a, b));
                        break;
                    }

                    case IEllipse:
                    {
                        int c = Center(refs[1]);
                        Add(owner, Term.EllipseOn(p, c, Minor(refs[1])));
                        if (k.WithinEnds)
                            _checks.Add(new Check(owner, CheckKind.InSweep, p, c, EllipseArcStart(c), EllipseArcStart(c) + 2));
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
                else if (EntityOf(refs[1]) is SketchEllipseArc)
                {
                    // On the ellipse, and on the line from the centre through the chord's middle: the bisector of the
                    // chord in the stretched frame (unit 19D1)
                    int c = Center(refs[1]), s = EllipseArcStart(c), b = Minor(refs[1]);
                    Add(owner, Term.EllipseOn(p, c, b));
                    Add(owner, Term.EllipseBisector(p, s, s + 2, c, b));
                    _checks.Add(new Check(owner, CheckKind.InSweep, p, c, s, s + 2));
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
                if (!about.Contains('.') && EntityOf(about) is SketchLine or IEllipse)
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
                    if (v > ConstrainedSketch.Tolerance && DrawnOn(a1, a2, b2))
                        Chosen(owner, $"'{refs[0]}' was drawn on the line of '{refs[1]}'", refs[0], refs[1]);
                    Add(owner, Term.PointLine(a1, a2, b2, Side(DrawnCross(a1, a2, b2))), -v);
                }
                else if (firstLine || secondLine)
                {
                    var (line, point) = firstLine ? (refs[0], refs[1]) : (refs[1], refs[0]);
                    var (a, b) = L(line);
                    int p = P(point);
                    if (v > ConstrainedSketch.Tolerance && DrawnOn(p, a, b))
                        Chosen(owner, $"'{point}' was drawn on the line of '{line}'", point, line);
                    Add(owner, Term.PointLine(p, a, b, Side(DrawnCross(p, a, b))), -v);
                }
                else if (v == 0)
                {
                    // A distance of 0 is a coincidence: |Q − P| has a kink at its root, where its derivative says nothing,
                    // so its rows are a coincidence's (unit 17E)
                    int p = P(refs[0]), q = P(refs[1]);
                    Add(owner, Term.Linear(p, 1, q, -1));
                    Add(owner, Term.Linear(p + 1, 1, q + 1, -1));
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
                if (k.Value!.Value > ConstrainedSketch.Tolerance && !(Math.Abs(X(q) - X(p)) > ConstrainedSketch.Tolerance))
                    Chosen(owner, $"'{refs[0]}' and '{refs[1]}' were drawn {(axis == 0 ? "one above the other" : "level")}", refs[0], refs[1]);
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

            case SketchConstraintKind.SweepAngle:
            {
                int c = Center(refs[0]);
                var (cos, sin) = KerfAngles.CosSinDegrees(k.Value!.Value);
                Add(owner, Term.Angle(c, c + 2, c, c + 4, cos, sin));
                _checks.Add(new Check(owner, CheckKind.AngleSense, c, c + 2, c, c + 4, cos, sin));
                break;
            }

            case SketchConstraintKind.MajorRadius:
            {
                int c = Center(refs[0]);
                Add(owner, Term.Distance(c, c + 2), -k.Value!.Value);
                break;
            }

            case SketchConstraintKind.MinorRadius:
                Add(owner, Term.Linear(Minor(refs[0]), 1), -k.Value!.Value);
                break;

            case SketchConstraintKind.Translated:
                AddTranslated(owner, refs[0], refs[1], refs[2], k.Multiplier);
                break;

            case SketchConstraintKind.Rotated:
                AddRotated(owner, refs[0], refs[1], P(refs[2]), k.Value!.Value, k.Multiplier);
                break;

            case SketchConstraintKind.Offset:
                AddOffset(owner, refs[0], refs[1], k.Value!.Value, k.Ends);
                break;
        }
    }

    // ---- Copies (Swarf's request 36): one row for each of the copy's coordinates ----

    // Every point of the copy is the same point of the original moved k times the step line's vector: P − P₀ − k·(E − S) = 0,
    // and a radius the same
    private void AddTranslated(int owner, string copy, string original, string step, int k)
    {
        int c = _offsets[copy], o = _offsets[original];
        var (s, e) = L(step);
        var entity = EntityOf(copy);
        for (int i = 0; i < entity.PointNames.Length; i++)
        {
            for (int axis = 0; axis < 2; axis++)
                Add(owner, Term.Linear(c + 2 * i + axis, 1, o + 2 * i + axis, -1), Term.Linear(e + axis, -k, s + axis, k));
        }

        AddScalar(owner, entity, c, o);
    }

    // Every point of the copy is the same point of the original turned k times the angle about the centre C:
    // P − C − R(k·θ)(P₀ − C) = 0, linear, cos and sin of k·θ worked out once from the value by Kerf's own angles
    private void AddRotated(int owner, string copy, string original, int center, double degrees, int k)
    {
        int c = _offsets[copy], o = _offsets[original];
        var (cos, sin) = KerfAngles.CosSinDegrees(Math.IEEERemainder(k * degrees, 360.0));
        var entity = EntityOf(copy);
        for (int i = 0; i < entity.PointNames.Length; i++)
        {
            int p = c + 2 * i, q = o + 2 * i;
            // x: P.x − cos·Q.x + sin·Q.y − (1 − cos)·C.x − sin·C.y; y: P.y − sin·Q.x − cos·Q.y + sin·C.x − (1 − cos)·C.y
            Add(owner, Term.Linear(p, 1, q, -cos, q + 1, sin), Term.Linear(center, -(1 - cos), center + 1, -sin));
            Add(owner, Term.Linear(p + 1, 1, q, -sin, q + 1, -cos), Term.Linear(center, sin, center + 1, -(1 - cos)));
        }

        AddScalar(owner, entity, c, o);
    }

    // A circle's radius or an ellipse's minor radius the same as the original's
    private void AddScalar(int owner, SketchEntity entity, int c, int o)
    {
        if (entity.ScalarCount == 0)
            return;
        int r = 2 * entity.PointNames.Length;
        Add(owner, Term.Linear(c + r, 1, o + r, -1));
    }

    // The offset of a line, circle or arc by d to its left as it runs: a line's ends moved along its left normal n,
    // P − P₀ − d·n = 0; a circle's or arc's centre the same and its radius r₀ − d, an arc's ends moved towards its centre,
    // P − P₀ + d·(P₀ − C₀)/|P₀ − C₀| = 0. An end that meets a neighbour is held only on the offset curve
    private void AddOffset(int owner, string copy, string original, double d, SketchOffsetEnds ends)
    {
        int c = _offsets[copy], o = _offsets[original];
        bool startMeets = ends is SketchOffsetEnds.StartMeets or SketchOffsetEnds.BothMeet;
        bool endMeets = ends is SketchOffsetEnds.EndMeets or SketchOffsetEnds.BothMeet;
        switch (EntityOf(original))
        {
            case SketchLine:
            {
                for (int end = 0; end < 2; end++)
                {
                    int p = c + 2 * end, q = o + 2 * end;
                    if (end == 0 ? startMeets : endMeets)
                    {
                        // On the line d to the left of the original's: its signed distance from it, less d
                        Add(owner, Term.PointLine(p, o, o + 2), -d);
                        continue;
                    }

                    // n = (−u_y, u_x)/|u|, u = E₀ − S₀: its x is dot((0, −1), u)/|u|, its y dot((1, 0), u)/|u|
                    Add(owner, Term.Linear(p, 1, q, -1), Term.Unit(o, o + 2, -d, 0, -1));
                    Add(owner, Term.Linear(p + 1, 1, q + 1, -1), Term.Unit(o, o + 2, -d, 1, 0));
                }

                break;
            }

            case SketchCircle:
                Add(owner, Term.Linear(c, 1, o, -1));
                Add(owner, Term.Linear(c + 1, 1, o + 1, -1));
                Add(owner, Term.Linear(c + 2, 1, o + 2, -1), d);
                _offsetRadii.Add(new OffsetRadius(owner, copy, original, o, o + 2, true, d));
                break;

            default:
            {
                Add(owner, Term.Linear(c, 1, o, -1));
                Add(owner, Term.Linear(c + 1, 1, o + 1, -1));
                for (int end = 0; end < 2; end++)
                {
                    int p = c + 2 + 2 * end, q = o + 2 + 2 * end;
                    if (end == 0 ? startMeets : endMeets)
                    {
                        // On the circle of radius r₀ − d about the centre: |P − C| − |P₀ − C₀| + d = 0
                        Add(owner, Term.Distance(c, p), Term.Distance(o, q, -1), d);
                        continue;
                    }

                    Add(owner, Term.Linear(p, 1, q, -1), Term.Unit(o, q, d, 1, 0));
                    Add(owner, Term.Linear(p + 1, 1, q + 1, -1), Term.Unit(o, q, d, 0, 1));
                }

                _offsetRadii.Add(new OffsetRadius(owner, copy, original, o, o + 2, false, d));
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
            if (ea is SketchSpline || eb is SketchSpline)
            {
                // A spline's tangent at an end is along its end leg (unit 19D2): the leg parallel to a line, perpendicular to
                // an arc's radius at the arc's end, along an elliptical arc's tangent at its end (unit 19D1), or parallel to
                // another spline's end leg
                var (spline, splineIndex, other, otherIndex) = ea is SketchSpline ? (ea, ia, eb, ib) : (eb, ib, ea, ia);
                var (s0, s1) = Leg((SketchSpline)spline, splineIndex);
                switch (other)
                {
                    case SketchLine line:
                    {
                        var (a, b) = L(line.Id);
                        Add(owner, Term.Angle(a, b, s0, s1, 1, 0));
                        break;
                    }

                    case SketchSpline otherSpline:
                    {
                        var (q0, q1) = Leg(otherSpline, otherIndex);
                        Add(owner, Term.Angle(q0, q1, s0, s1, 1, 0));
                        break;
                    }

                    case SketchEllipseArc:
                    {
                        // The leg along the ellipse's tangent at the elliptical arc's end: −dot(w, l)/|l|, w its normal there
                        int c = Center(other.Id);
                        Add(owner, Term.EllipseNormal(c + 2 * otherIndex, c, Minor(other.Id), s0, s1));
                        break;
                    }

                    default:
                    {
                        int c = Center(other.Id);
                        Add(owner, Term.Angle(c, c + 2 * otherIndex, s0, s1, 0, 1));
                        break;
                    }
                }

                return;
            }

            if (ea is SketchLine || eb is SketchLine)
            {
                // The line along the arc's tangent at the arc's end: (P − c)·d = 0, scaled by |d| to |P − c|·cos; for an
                // elliptical arc, w·d = 0, w its normal there
                var (line, arc, arcIndex) = ea is SketchLine ? (ea, eb, ib) : (eb, ea, ia);
                var (a, b) = L(line.Id);
                int c = Center(arc.Id);
                // Its centre drawn on the line: the arc could touch on either side, and the solve chooses (request 25)
                if (DrawnOn(c, a, b))
                    Chosen(owner, $"the centre of '{arc.Id}' was drawn on the line of '{line.Id}'", line.Id, arc.Id);
                if (arc is SketchEllipseArc)
                    Add(owner, Term.EllipseNormal(c + 2 * arcIndex, c, Minor(arc.Id), a, b));
                else
                    Add(owner, Term.Angle(c, c + 2 * arcIndex, a, b, 0, 1));
            }
            else if (ea is SketchEllipseArc || eb is SketchEllipseArc)
            {
                // The two normals through the end points in line, the elliptical arc's first: cross(w₁, w₂)/|w₂|
                var (f1, i1, f2, i2) = ea is SketchEllipseArc ? (ea, ia, eb, ib) : (eb, ib, ea, ia);
                int c1 = Center(f1.Id), c2 = Center(f2.Id);
                Add(owner, Term.EllipseCross(c1 + 2 * i1, c1, Minor(f1.Id), c2 + 2 * i2, c2, f2 is SketchEllipseArc ? Minor(f2.Id) : -1));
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
        if (e1 is IEllipse || e2 is IEllipse)
        {
            AddEllipseTangent(owner, first, second);
            return;
        }

        if (e1 is SketchLine || e2 is SketchLine)
        {
            // The centre at a radius from the line, on the side drawn
            var (line, round) = e1 is SketchLine ? (first, second) : (second, first);
            var (a, b) = L(line);
            int c = Center(round);
            double side = Side(DrawnCross(c, a, b));
            bool chosen = DrawnOn(c, a, b);
            if (chosen)
                Chosen(owner, $"the centre of '{round}' was drawn on the line of '{line}'", line, round);
            if (Shared(line, round, out _, out int onRound))
            {
                // Held at a shared point P: the line along the circle's tangent there, (P − c)·d = 0, a simple root where
                // the distance's is a double one; the side drawn is checked once the equations hold (unit 17E), and where
                // none was drawn, either is the solve's, said so
                Add(owner, Term.Angle(c, onRound, a, b, 0, 1));
                if (!chosen)
                    _checks.Add(new Check(owner, CheckKind.TangentSide, c, a, b, C: side));
                return;
            }

            Add(owner, Term.PointLine(c, a, b, side), Radius(round, -1));
            _curveTangents.Add(new CurveTangent(owner, line, round, true));
            return;
        }

        // Two circles or arcs: outside each other (|c₂ − c₁| = r₁ + r₂) or one inside the other (|c₂ − c₁| = ±(r₁ − r₂)),
        // whichever the drawing is nearer
        int k1 = Center(first), k2 = Center(second);
        double dx = X(k2) - X(k1), dy = X(k2 + 1) - X(k1 + 1);
        double drawn = Math.Sqrt(dx * dx + dy * dy);
        double r1 = DrawnRadius(first), r2 = DrawnRadius(second);
        bool outside = Math.Abs(drawn - (r1 + r2)) <= Math.Abs(drawn - Math.Abs(r1 - r2));
        double s = Side(r1 - r2);
        if (!outside && !(Math.Abs(r1 - r2) > ConstrainedSketch.Tolerance))
            Chosen(owner, $"'{first}' and '{second}' were drawn the same size, neither inside the other", first, second);
        if (Shared(first, second, out int p1, out int p2))
        {
            // Held at a shared point: the two radii through it in line, cross(P₁ − c₁, P₂ − c₂) = 0 (unit 17E)
            Add(owner, Term.Angle(k1, p1, k2, p2, 1, 0));
            _checks.Add(new Check(owner, CheckKind.TangentTouch, k1, p1, k2, p2, outside ? -1 : 1, s));
            return;
        }

        _curveTangents.Add(new CurveTangent(owner, first, second, outside));
        if (outside)
            _rows.Add(new Row(owner, Term.Distance(k1, k2), Radius(first, -1), Radius(second, -1), 0));
        else
            _rows.Add(new Row(owner, Term.Distance(k1, k2), Radius(first, -s), Radius(second, s), 0));
    }

    // A tangency with an ellipse or elliptical arc (unit 19D1): with a line, as a circle's, the distance written in the
    // ellipse's stretched frame, where it is a circle, or at a shared point; with another curve, only at a shared point
    private void AddEllipseTangent(int owner, string first, string second)
    {
        var e1 = EntityOf(first);
        var e2 = EntityOf(second);
        if (e1 is SketchLine || e2 is SketchLine)
        {
            var (line, ellipse) = e1 is SketchLine ? (first, second) : (second, first);
            var (a, b) = L(line);
            int c = Center(ellipse);
            double side = Side(DrawnCross(c, a, b));
            bool chosen = DrawnOn(c, a, b);
            if (chosen)
                Chosen(owner, $"the centre of '{ellipse}' was drawn on the line of '{line}'", line, ellipse);
            if (Shared(line, ellipse, out _, out int onEllipse))
            {
                // The line along the ellipse's tangent at the shared point; the side drawn checked once the equations hold,
                // and where none was drawn, either is the solve's, said so
                Add(owner, Term.EllipseNormal(onEllipse, c, Minor(ellipse), a, b));
                if (!chosen)
                    _checks.Add(new Check(owner, CheckKind.TangentSide, c, a, b, C: side));
                return;
            }

            Add(owner, Term.EllipseLine(a, b, c, Minor(ellipse), side));
            _curveTangents.Add(new CurveTangent(owner, line, ellipse, true));
            return;
        }

        // An ellipse and a curve: the normals in line at a point the two share, the ellipse's first; with none, nothing can
        // be written, and the solve fails saying so
        var (f, g) = e1 is IEllipse ? (first, second) : (second, first);
        if (!Shared(f, g, out int p1, out int p2))
        {
            _checks.Add(new Check(owner, CheckKind.Unwritable, -1, -1, -1));
            return;
        }

        int k1 = Center(f), k2 = Center(g);
        int b1 = Minor(f), b2 = EntityOf(g) is IEllipse ? Minor(g) : -1;
        Add(owner, Term.EllipseCross(p1, k1, b1, p2, k2, b2));
        var (u1, v1) = NormalAt(Start, p1, k1, b1);
        var (u2, v2) = NormalAt(Start, p2, k2, b2);
        double outside = u1 * u2 + v1 * v2 <= 0 ? -1 : 1;   // the normals opposite: outside each other, as drawn
        _checks.Add(new Check(owner, CheckKind.NormalTouch, p1, k1, b1, p2, outside, I4: k2, I5: b2));
    }

    /// <summary>
    /// A curve's outward normal at the point P (at <paramref name="p"/>): an ellipse's (s/a²)·m + (t/b²)·m⊥, its centre at
    /// <paramref name="c"/> and minor radius at <paramref name="b"/>; a circle's or arc's P − c, if <paramref name="b"/> is -1.
    /// </summary>
    internal static (double X, double Y) NormalAt(ReadOnlySpan<double> x, int p, int c, int b)
    {
        double dx = x[p] - x[c], dy = x[p + 1] - x[c + 1];
        if (b < 0)
            return (dx, dy);
        double mx = x[c + 2] - x[c], my = x[c + 3] - x[c + 1];
        double a2 = mx * mx + my * my, b2 = x[b] * x[b];
        if (a2 == 0 || b2 == 0)
            return (0, 0);
        double u = (dx * mx + dy * my) / a2, v = (mx * dy - my * dx) / b2;
        return (u * mx - v * my, u * my + v * mx);
    }

    // ---- Points held together, and points held on curves (unit 17E) ----

    // A point's class of points held together: coincident, at a distance of 0 or fixed at the same place
    private int Root(int p)
    {
        while (_together[p] != p)
        {
            _together[p] = _together[_together[p]];
            p = _together[p];
        }

        return p;
    }

    private void Join(int p, int q)
    {
        int a = Root(p), b = Root(q);
        if (a != b)
            _together[Math.Max(a, b)] = Math.Min(a, b);   // the lower index the root, whatever the order joined
    }

    // Works out from the driving constraints which points are held together and which are held on which curves: On and
    // Midpoint hold a point on a curve (and an entity's own ends are on it, PointsOn)
    private void Together(SketchConstraint[] driving)
    {
        var fixedAt = new Dictionary<(long, long), int>();   // lookup only
        foreach (var k in driving)
        {
            var refs = k.References;
            switch (k.Kind)
            {
                case SketchConstraintKind.Coincident:
                    Join(P(refs[0]), P(refs[1]));
                    break;

                case SketchConstraintKind.Distance when k.Value == 0 && !IsLine(refs[0]) && !IsLine(refs[1]):
                    Join(P(refs[0]), P(refs[1]));
                    break;

                case SketchConstraintKind.Fix when refs[0].Contains('.') || k.Anchor is SketchPoint:
                {
                    var at = ((SketchPoint)k.Anchor!).Position;
                    var key = (BitConverter.DoubleToInt64Bits(at.X + 0.0), BitConverter.DoubleToInt64Bits(at.Y + 0.0));
                    int p = P(refs[0]);
                    if (fixedAt.TryGetValue(key, out int q))
                        Join(p, q);
                    else
                        fixedAt.Add(key, p);
                    break;
                }

                case SketchConstraintKind.On or SketchConstraintKind.Midpoint:
                {
                    if (!_heldOn.TryGetValue(refs[1], out var list))
                    {
                        list = [];
                        _heldOn.Add(refs[1], list);
                    }

                    list.Add(P(refs[0]));
                    break;
                }
            }
        }
    }

    // The points on a curve by x index, ascending: its own ends (a line's, an arc's) and those held on it
    private List<int> PointsOn(string curve)
    {
        var points = new List<int>();
        int o = _offsets[curve];
        switch (EntityOf(curve))
        {
            case SketchLine:
                points.Add(o);
                points.Add(o + 2);
                break;
            case SketchArc:
                points.Add(o + 2);
                points.Add(o + 4);
                break;
            case SketchEllipseArc:
                points.Add(EllipseArcStart(o));
                points.Add(EllipseArcStart(o) + 2);
                break;
        }

        if (_heldOn.TryGetValue(curve, out var held))
            points.AddRange(held);
        points.Sort();
        return points;
    }

    // Whether two curves have a point in common by the constraints (a point on each, the two held together), and which:
    // the lowest such point on the first, with the lowest on the second held together with it
    private bool Shared(string first, string second, out int onFirst, out int onSecond)
    {
        var a = PointsOn(first);
        var b = PointsOn(second);
        foreach (int p in a)
        {
            foreach (int q in b)
            {
                if (Root(p) == Root(q))
                {
                    onFirst = p;
                    onSecond = q;
                    return true;
                }
            }
        }

        onFirst = onSecond = -1;
        return false;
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
            case SketchSpline spline:
                for (int i = 0; i < spline.ControlPoints.Length; i++)
                    FixPoint(owner, o + 2 * i, spline.ControlPoints[i]);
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

            case SketchEllipse ellipse:
                FixPoint(owner, o, ellipse.Center);
                FixPoint(owner, o + 2, ellipse.MajorAxisEnd);
                Add(owner, Term.Linear(o + 4, 1), -ellipse.MinorRadius);
                break;
            case SketchEllipseArc arc:
                // The ellipse, and the start and end each along the ellipse's tangent there: the arc's own equations hold
                // the rest, so the fix is as many equations as the arc's seven freedoms
                FixPoint(owner, o, arc.Center);
                FixPoint(owner, o + 2, arc.MajorAxisEnd);
                Add(owner, Term.Linear(o + 8, 1), -arc.MinorRadius);
                FixAlongTangent(owner, arc, o + 4, arc.Start);
                FixAlongTangent(owner, arc, o + 6, arc.End);
                break;
        }
    }

    // A point of an elliptical arc held along the ellipse's tangent at where it is fixed
    private void FixAlongTangent(int owner, SketchEllipseArc arc, int p, Point2D at)
    {
        var (wx, wy) = EllipseGeometry.Normal(arc, at);
        double w = Math.Sqrt(wx * wx + wy * wy);
        if (w == 0)
        {
            FixPoint(owner, p, at);
            return;
        }

        double tx = -wy / w, ty = wx / w;
        Add(owner, Term.Linear(p, tx, p + 1, ty), -(tx * at.X + ty * at.Y));
    }

    // A spline's end leg at its end point 'index' (its first or last control point): the x indices of the leg's two control
    // points, in the curve's direction
    private (int From, int To) Leg(SketchSpline spline, int index)
    {
        int o = _offsets[spline.Id];
        return index == 0 ? (o, o + 2) : (o + 2 * (index - 1), o + 2 * index);
    }

    private void FixPoint(int owner, int p, Point2D at)
    {
        Add(owner, Term.Linear(p, 1), -at.X);
        Add(owner, Term.Linear(p + 1, 1), -at.Y);
    }
}
