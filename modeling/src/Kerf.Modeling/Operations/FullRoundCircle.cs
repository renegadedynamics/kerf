using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// The circle of a full round (decision 2749): the circle that touches an edge of a flat face and both its neighbours,
/// each from the face's side and within the edge's extent, and lies inside the face. For lines and circular arcs it is
/// found in closed form; for other curves by Newton's method from the Voronoi estimate build123d uses. Either way the
/// circle is checked against the edges themselves before it is used, and where no such circle exists the round is refused.
/// </summary>
internal static class FullRoundCircle
{
    /// <summary>
    /// The circle, the arc to put in place of the edge (from the first neighbour to the second, through where the circle
    /// touches the edge or, hollowed, the point opposite), and each neighbour with what is kept of it: cut back to where
    /// the circle touches it, or nothing where it touches at the far end, the arc then running on to the next edge.
    /// </summary>
    internal readonly record struct Found(Point3D Centre, double Radius, Edge Arc, IReadOnlyList<(Edge Original, Edge? Trimmed)> Kept);

    private enum Kind { Line, Circle, Curve }

    // Solutions closer than this (of the edges' size) to touching are the rounding of the arithmetic; the closed form and
    // the Newton steps after it reach about 1e-16
    private const double ResidualAnalytic = 1e-12;
    // The kernel's projection onto a general curve converges to about 1e-12 of its size
    private const double ResidualCurve = 1e-10;
    // The one tolerance for where the circle touches, as a distance in space, for lines and curves alike: on an edge, at
    // its far end (the arc then meets the vertex and the neighbour is replaced whole) and at a corner. It is the modelling
    // tolerance, the kernel's for points that coincide. A neighbour touched further from its far end than this is cut
    // back, however short the piece left; where the kernel can't make a face with a piece that short, the round is refused
    // saying so, never given with the piece dropped and the arc bent to the vertex
    private const double Touch = Constants.Tolerance;

    /// <summary>A frame in the face's plane: an origin, two directions in the plane, and the face's normal.</summary>
    private readonly record struct Frame(Point3D Origin, Vector3D X, Vector3D Y)
    {
        public (double X, double Y) Local(Point3D p)
        {
            var v = p - Origin;
            return (v.Dot(X), v.Dot(Y));
        }

        public (double X, double Y) Local(Vector3D v) => (v.Dot(X), v.Dot(Y));

        public Point3D World(double x, double y) => Origin + X * x + Y * y;
    }

    /// <summary>
    /// One of the three edges as the solver sees it. The face lies to the left of an edge as the face holds it, looking
    /// down the face's normal, which gives each edge an inner side without asking where the face is.
    /// </summary>
    private sealed class Side(Edge edge, Kind kind, Frame frame)
    {
        public Edge Edge { get; } = edge;
        public Kind Kind { get; } = kind;
        // A line: a point on it and its unit normal into the face
        public double Px, Py, Nx, Ny;
        // A circle: its centre and radius, and +1 where the face is outside the circle, -1 where inside
        public double Ox, Oy, Rho;
        public int Kappa;

        /// <summary>The signed distance from (x, y) to the edge's curve, positive on the face's side, and its gradient.</summary>
        public (double D, double Gx, double Gy) Distance(double x, double y)
        {
            switch (Kind)
            {
                case Kind.Line:
                    return (Nx * (x - Px) + Ny * (y - Py), Nx, Ny);
                case Kind.Circle:
                {
                    double vx = x - Ox, vy = y - Oy, m = Math.Sqrt(vx * vx + vy * vy);
                    // At the circle's centre the distance has no gradient; Newton's step is then refused as singular
                    return m == 0 ? (Kappa * -Rho, 0, 0) : (Kappa * (m - Rho), Kappa * vx / m, Kappa * vy / m);
                }
                default:
                {
                    var (distance, onThis, _) = Edge.DistanceToWithClosestPoints(frame.World(x, y));
                    var (px, py) = frame.Local(onThis);
                    var (nx, ny) = InwardNormal(Edge, onThis, frame);
                    double side = nx * (x - px) + ny * (y - py);
                    return (side < 0 ? -distance : distance, nx, ny);
                }
            }
        }

        /// <summary>Where the circle centred at (x, y) touches the edge's curve: the foot of the normal from the centre.</summary>
        public (double X, double Y) Foot(double x, double y)
        {
            switch (Kind)
            {
                case Kind.Line:
                {
                    double d = Nx * (x - Px) + Ny * (y - Py);
                    return (x - d * Nx, y - d * Ny);
                }
                case Kind.Circle:
                {
                    double vx = x - Ox, vy = y - Oy, m = Math.Sqrt(vx * vx + vy * vy);
                    return (Ox + vx * Rho / m, Oy + vy * Rho / m);
                }
                default:
                    return frame.Local(Edge.DistanceToWithClosestPoints(frame.World(x, y)).OnThis);
            }
        }
    }

    /// <summary>
    /// The circle touching <paramref name="edge"/> and its neighbours <paramref name="first"/> and
    /// <paramref name="second"/>, all three as <paramref name="face"/> holds them; or a failure,
    /// <see cref="ModelingDiagnostics.NoSolution"/>, saying why there is none.
    /// </summary>
    internal static Found Find(Face face, Edge edge, Edge first, Edge second, bool invert, int seedPointCount)
    {
        if (face.GeometryKind != GeometryKind.Plane)
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                $"A full round is made in a flat face, and this edge's face is a {face.GeometryKind.ToString().ToLowerInvariant()}.",
                shapes: edge);
        var normal = face.NormalAt();
        var start = edge.PositionAt(0);
        var along = edge.PositionAt(1) - start;
        if (along.Magnitude < Constants.Tolerance)
            along = edge.TangentAt(0);
        var x = (along - normal * along.Dot(normal)).Normalized();
        var frame = new Frame(start, x, normal.Cross(x));

        Edge[] edges = [edge, first, second];
        var sides = edges.Select(e => SideOf(e, frame)).ToArray();
        double size = edges.Sum(e => e.Length);
        // The size the arithmetic's rounding is measured against: a neighbour's circle may be far larger than the edges
        // (a side of radius 1e5 on a slot 0.1 wide), and its distances carry that circle's rounding
        double scale = Math.Max(size, sides.Where(s => s.Kind == Kind.Circle).Select(s => s.Rho).DefaultIfEmpty(0).Max());

        bool analytic = sides.All(s => s.Kind != Kind.Curve);
        // Where the algebra can't separate the solutions (two concentric arcs, say), Newton's method is started from
        // build123d's estimate instead
        var candidates = (analytic ? ClosedForm(sides) : null) ?? [VoronoiSeed(edges, frame, seedPointCount)];

        // Newton's steps from each: they leave a closed-form solution where it is, to the last bits, and bring a seed onto
        // the curves
        var polished = new List<(double X, double Y, double R, double Residual)>();
        foreach (var c in candidates)
            if (Newton(sides, c, scale) is { } p)
                polished.Add(p);

        // The largest of the circles that pass every check is the round: "the largest empty circle" that touches the three.
        // Where none does, the reason quoted is the one of the circle that came nearest, by how many checks it passed
        (int Stage, string Why, Edge? Blame)? nearest = null;
        foreach (var (cx, cy, r, residual) in polished.OrderByDescending(p => p.R))
        {
            var (stage, why, culprit, found) = Check(face, sides, frame, edges, cx, cy, r, residual, scale, analytic, invert);
            if (found is { } done)
                return done;
            if (nearest is null || stage > nearest.Value.Stage)
                nearest = (stage, why!, culprit);
        }
        throw Failures.Expected(ModelingDiagnostics.NoSolution,
            nearest?.Why ?? "No circle touches this edge and both its neighbours from inside the face: there is no full round here.",
            shapes: nearest?.Blame ?? edge);
    }

    private static Side SideOf(Edge edge, Frame frame)
    {
        switch (edge.GeometryKind)
        {
            case GeometryKind.Line:
            {
                var (px, py) = frame.Local(edge.PositionAt(0));
                var (nx, ny) = InwardNormal(edge, edge.PositionAt(0.5), frame);
                return new Side(edge, Kind.Line, frame) { Px = px, Py = py, Nx = nx, Ny = ny };
            }
            case GeometryKind.Circle when edge.ArcCenter is { } centre && edge.Radius is { } radius:
            {
                var (ox, oy) = frame.Local(centre);
                var middle = edge.PositionAt(0.5);
                var (mx, my) = frame.Local(middle);
                var (nx, ny) = InwardNormal(edge, middle, frame);
                // The face's side of the arc faces the centre where the face is inside the circle
                int kappa = nx * (ox - mx) + ny * (oy - my) > 0 ? -1 : 1;
                return new Side(edge, Kind.Circle, frame) { Ox = ox, Oy = oy, Rho = radius, Kappa = kappa };
            }
            default:
                return new Side(edge, Kind.Curve, frame);
        }
    }

    /// <summary>The unit normal into the face at a point of an edge: its tangent, as the face holds it, turned left.</summary>
    private static (double X, double Y) InwardNormal(Edge edge, Point3D at, Frame frame)
    {
        var (tx, ty) = frame.Local(edge.TangentAt(at));
        double m = Math.Sqrt(tx * tx + ty * ty);
        return (-ty / m, tx / m);
    }

    /// <summary>
    /// The circles touching three lines or circles from their inner sides, by algebra. Each line gives an equation linear in
    /// the centre and radius, n·c − n·p = r; each circle a quadratic, |c − o|² = (ρ + κr)², and the difference of two
    /// circles' is linear. That makes two linear equations and one quadratic: the linear ones leave a line of solutions in
    /// (x, y, r), and the quadratic picks up to two points on it. Three lines are three linear equations, one solution:
    /// the incentre or an excentre of the triangle they make, whichever the inner sides choose.
    /// </summary>
    /// <remarks>Null where the equations leave more than a line of solutions; empty where there is no real one.</remarks>
    private static List<(double X, double Y, double R)>? ClosedForm(Side[] sides)
    {
        var circles = sides.Where(s => s.Kind == Kind.Circle).ToList();
        var rows = new List<(double A, double B, double C, double Rhs)>();
        foreach (var s in sides.Where(s => s.Kind == Kind.Line))
            rows.Add((s.Nx, s.Ny, -1, s.Nx * s.Px + s.Ny * s.Py));
        if (circles.Count == 0)
            return Solve3(rows) is { } only ? [only] : null;

        var c0 = circles[0];
        foreach (var c in circles.Skip(1))
            rows.Add((-2 * (c.Ox - c0.Ox), -2 * (c.Oy - c0.Oy), -2 * (c.Kappa * c.Rho - c0.Kappa * c0.Rho),
                      -((c.Ox * c.Ox + c.Oy * c.Oy - c.Rho * c.Rho) - (c0.Ox * c0.Ox + c0.Oy * c0.Oy - c0.Rho * c0.Rho))));
        var (a1, a2) = (rows[0], rows[1]);
        // The line of solutions: along the cross product of the two rows, through their least-norm solution
        double dx = a1.B * a2.C - a1.C * a2.B, dy = a1.C * a2.A - a1.A * a2.C, dr = a1.A * a2.B - a1.B * a2.A;
        double n1 = Math.Sqrt(a1.A * a1.A + a1.B * a1.B + a1.C * a1.C), n2 = Math.Sqrt(a2.A * a2.A + a2.B * a2.B + a2.C * a2.C);
        double dm = Math.Sqrt(dx * dx + dy * dy + dr * dr);
        if (dm <= 1e-12 * n1 * n2)
            return null;
        (dx, dy, dr) = (dx / dm, dy / dm, dr / dm);
        double g11 = n1 * n1, g22 = n2 * n2, g12 = a1.A * a2.A + a1.B * a2.B + a1.C * a2.C, det = g11 * g22 - g12 * g12;
        double l1 = (a1.Rhs * g22 - a2.Rhs * g12) / det, l2 = (a2.Rhs * g11 - a1.Rhs * g12) / det;
        double x0 = l1 * a1.A + l2 * a2.A, y0 = l1 * a1.B + l2 * a2.B, r0 = l1 * a1.C + l2 * a2.C;

        // |c − o|² − (ρ + κr)² = 0 along X0 + tD, measured from the circle's centre
        double ux = x0 - c0.Ox, uy = y0 - c0.Oy, w = c0.Rho + c0.Kappa * r0;
        double alpha = dx * dx + dy * dy - dr * dr;
        double beta = 2 * (ux * dx + uy * dy - w * c0.Kappa * dr);
        double gamma = ux * ux + uy * uy - w * w;
        var ts = new List<double>();
        double scale = Math.Max(Math.Abs(beta), Math.Sqrt(Math.Abs(alpha * gamma)));
        if (Math.Abs(alpha) <= 1e-14 * Math.Max(1, scale))
        {
            if (beta != 0)
                ts.Add(-gamma / beta);
        }
        else
        {
            double disc = beta * beta - 4 * alpha * gamma;
            // A double root (the circle touching at one point both ways) comes out a hair either side of zero
            if (disc < 0 && disc >= -1e-12 * (beta * beta + Math.Abs(4 * alpha * gamma)))
                disc = 0;
            if (disc >= 0)
            {
                double q = -0.5 * (beta + Math.CopySign(Math.Sqrt(disc), beta));
                ts.Add(q / alpha);
                if (q != 0)
                    ts.Add(gamma / q);
            }
        }
        // Squaring |c − o| = ρ + κr lets in roots where ρ + κr is negative: no circle touches there, so they go now,
        // before Newton's method could carry one somewhere else
        var roots = ts.Select(t => (X: x0 + t * dx, Y: y0 + t * dy, R: r0 + t * dr));
        return [.. roots.Where(c => c.R > 0 && circles.All(k => k.Rho + k.Kappa * c.R >= -1e-12 * (k.Rho + Math.Abs(c.R))))];
    }

    /// <summary>The solution of three linear equations in (x, y, r), by elimination with partial pivoting; null if singular.</summary>
    private static (double X, double Y, double R)? Solve3(IReadOnlyList<(double A, double B, double C, double Rhs)> rows)
    {
        var m = new double[3, 4];
        for (int i = 0; i < 3; i++)
            (m[i, 0], m[i, 1], m[i, 2], m[i, 3]) = rows[i];
        var x = Solve(m);
        return x is null ? null : (x[0], x[1], x[2]);
    }

    private static double[]? Solve(double[,] m)
    {
        double largest = 0;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                largest = Math.Max(largest, Math.Abs(m[i, j]));
        for (int col = 0; col < 3; col++)
        {
            int pivot = col;
            for (int i = col + 1; i < 3; i++)
                if (Math.Abs(m[i, col]) > Math.Abs(m[pivot, col]))
                    pivot = i;
            if (Math.Abs(m[pivot, col]) <= 1e-14 * largest)
                return null;
            if (pivot != col)
                for (int j = 0; j < 4; j++)
                    (m[col, j], m[pivot, j]) = (m[pivot, j], m[col, j]);
            for (int i = col + 1; i < 3; i++)
            {
                double f = m[i, col] / m[col, col];
                for (int j = col; j < 4; j++)
                    m[i, j] -= f * m[col, j];
            }
        }
        var x = new double[3];
        for (int i = 2; i >= 0; i--)
        {
            double s = m[i, 3];
            for (int j = i + 1; j < 3; j++)
                s -= m[i, j] * x[j];
            x[i] = s / m[i, i];
        }
        return x;
    }

    /// <summary>
    /// Newton's method on the three signed distances less the radius, from a start; the solution and the largest residual
    /// left, or null where a step is singular.
    /// </summary>
    private static (double X, double Y, double R, double Residual)? Newton(Side[] sides, (double X, double Y, double R) start, double size)
    {
        var (x, y, r) = start;
        for (int iteration = 0; iteration < 50; iteration++)
        {
            var m = new double[3, 4];
            double residual = 0;
            for (int i = 0; i < 3; i++)
            {
                var (d, gx, gy) = sides[i].Distance(x, y);
                (m[i, 0], m[i, 1], m[i, 2], m[i, 3]) = (gx, gy, -1, -(d - r));
                residual = Math.Max(residual, Math.Abs(d - r));
            }
            var step = Solve(m);
            if (step is null)
                return null;
            x += step[0];
            y += step[1];
            r += step[2];
            double moved = Math.Sqrt(step[0] * step[0] + step[1] * step[1] + step[2] * step[2]);
            if (moved <= 1e-15 * size || iteration > 0 && moved <= 1e-13 * size && residual <= 1e-15 * size)
                break;
        }
        // Where the steps never settle below the rounding of a curve's projection, the residual left says how near the
        // circle came, and the check that follows decides
        return (x, y, r, sides.Max(s => Math.Abs(s.Distance(x, y).D - r)));
    }

    /// <summary>
    /// The round, or why the circle isn't it and how far it got (a stage, ten for each check passed, and one more for each
    /// edge that passed the check that failed). The circle must be a
    /// circle, near enough touching by its own equations; touch each edge's curve at a point of the edge where the radius
    /// is square to the curve (a curve's end isn't a touching point unless it is); be its radius from each edge by the
    /// kernel's measure; give an arc, its ends at the neighbours' far ends where it touches within <see cref="Touch"/> of
    /// them, that keeps clear of the face's other edges; and lie on the face's side of the edges, the arc's middle too.
    /// </summary>
    private static (int Stage, string? Why, Edge? Culprit, Found? Found) Check(Face face, Side[] sides, Frame frame, Edge[] edges,
        double cx, double cy, double r, double residual, double size, bool analytic, bool invert)
    {
        var inv = CultureInfo.InvariantCulture;
        string[] names = ["this edge", "its first neighbour", "its second neighbour"];
        if (!(r > 0) || !double.IsFinite(cx + cy + r))
            return (0, "No circle touches this edge and both its neighbours from inside the face: there is no full round here.", null, null);
        var centre = frame.World(cx, cy);
        string circle = string.Create(inv, $"The circle touching this edge and both its neighbours (radius {r:G9}, centre ({centre.X:G9}, {centre.Y:G9}, {centre.Z:G9}))");
        if (residual > (analytic ? ResidualAnalytic : ResidualCurve) * size)
            return (1, string.Create(inv, $"{circle} couldn't be found to touch them: it is {residual:G3} from touching after Newton's method."), null, null);

        var feet = new Point3D[3];
        var positions = new double[3];
        for (int i = 0; i < 3; i++)
        {
            // The foot of the normal from the centre to the edge's curve, run on past the edge's ends if need be: for a line
            // or circle by construction, for a general curve found along it (its nearest point on the edge may be an end
            // the circle passes through at an angle). It touches where that foot is on the edge, as near as the tolerance
            var (fx, fy) = sides[i].Foot(cx, cy);
            var normal = sides[i].Kind == Kind.Curve ? NormalFoot(edges[i], centre, size) : null;
            Point3D? foot = sides[i].Kind == Kind.Curve ? normal?.Point : frame.World(fx, fy);
            positions[i] = normal?.Position ?? double.NaN;
            double off = foot is { } f ? edges[i].DistanceTo(f) : double.PositiveInfinity;
            if (off > Touch)
            {
                string why = i == 0
                    ? "it touches the edge's line or circle off the edge itself (a corner at the edge's end turning back, or an arc too short)"
                    : "the neighbour is too short for a full round, or the edges open away from each other";
                return (20 + i, double.IsFinite(off)
                    ? string.Create(inv, $"{circle} touches the curve of {names[i]} beyond its end, {off:G3} from it: {why}.")
                    : $"{circle} touches the curve of {names[i]} beyond its end, so far that the foot of its normal couldn't be followed there: {why}.", edges[i], null);
            }
            // The kernel's own measure, to its precision at this size
            double distance = edges[i].DistanceTo(centre);
            if (Math.Abs(distance - r) > Math.Max(Touch, 1e-11 * size))
                return (20 + i, string.Create(inv, $"{circle} is {distance:G9} from {names[i]}, not its radius."), edges[i], null);
            feet[i] = foot!.Value;
        }

        // Where the circle touches a neighbour within the tolerance of its far end, the arc ends at that vertex and the
        // neighbour goes; where it touches within the tolerance of the corner it shares with the edge, there is no round
        var ends = new Point3D[2];
        var kept = new List<(Edge Original, Edge? Trimmed)>();
        var dropped = new List<Point3D>();
        for (int i = 1; i < 3; i++)
        {
            var neighbour = edges[i];
            var shared = (edges[0].FindCommonVertex(neighbour) ?? default).Point;
            Point3D first = neighbour.PositionAt(0), last = neighbour.PositionAt(1);
            bool sharedAtStart = first.DistanceTo(shared) <= last.DistanceTo(shared);
            var far = sharedAtStart ? last : first;
            if (feet[i].DistanceTo(shared) <= Touch || feet[0].DistanceTo(shared) <= Touch)
                return (30, $"{circle} touches the edge and {names[i]} at the corner between them: there is no room for an arc.", neighbour, null);
            if (feet[i].DistanceTo(far) <= Touch)
            {
                ends[i - 1] = far;
                kept.Add((neighbour, null));
                dropped.Add(far);
            }
            else
            {
                ends[i - 1] = feet[i];
                // Cut back by position along the edge; a piece of a periodic curve spanning less of its parameter than
                // the kernel resolves (Tolerances.Parametric, 1e-9, below which the edge builder refuses it, decision
                // 2859) is refused here in the round's words, not dropped. Pieces just above the limit make valid
                // rounds. A curve that isn't periodic (a line, an open spline) has no such limit: its piece is longer
                // than the tolerance, which is all it needs
                double u = PositionAlong(sides[i], neighbour, feet[i], positions[i], frame);
                double span = Math.Abs(neighbour.ParameterAt(u) - neighbour.ParameterAt(sharedAtStart ? 1.0 : 0.0));
                if (neighbour.TryGetCurve(out var curve, out _) && curve!.IsPeriodic && span < Tolerances.Parametric)
                    return (35, string.Create(inv, $"{circle} touches {names[i]} {feet[i].DistanceTo(far):G3} from its far end: the piece of it left beyond the round spans {span:G3} of its curve's parameter, too short for the kernel to keep in a face."), neighbour, null);
                kept.Add((neighbour, sharedAtStart ? neighbour.Trim(u, 1.0) : neighbour.Trim(0.0, u)));
            }
        }
        var through = invert ? centre + (centre - feet[0]) : feet[0];
        var arc = ShapeBuilders.ThreePointArcEdge(ends[0], through, ends[1]);

        // The arc, not the whole circle, must keep clear of the face's other edges: the circle may reach past the far end of
        // a slender face where the arc doesn't. An edge from a vertex the arc ends at meets it there; it must meet it
        // nowhere else, which the arc shortened at that end tells
        foreach (var other in face.Edges())
        {
            if (edges.Any(e => e.IsSame(other)))
                continue;
            var atVertex = dropped.Where(v => other.DistanceTo(v) <= Touch).ToList();
            var probe = arc;
            if (atVertex.Count > 0)
            {
                // Shortened by enough that a meeting at the vertex itself, square or slanting, is well clear of it; a
                // crossing that near the vertex is left to the check of the face made
                double cut = Math.Min(0.25, Math.Max(1e-3, 100 * Touch / arc.Length));
                double from = atVertex.Any(v => v.DistanceTo(ends[0]) <= Touch) ? cut : 0, to = atVertex.Any(v => v.DistanceTo(ends[1]) <= Touch) ? 1 - cut : 1;
                probe = arc.Trim(from, to);
            }
            if (probe.DistanceTo(other) <= Touch)
                return (40, $"{circle} crosses another edge of the face, {(invert ? "hollowed" : "rounded")}: there is no room for a full round.", other, null);
        }

        // The face's side of each edge was taken from the edge's direction in the face: a point just inside the circle
        // where it touches the edge must be in the face, and so must a point beside the arc's middle on the side kept
        var inside = feet[0] + (centre - feet[0]) * 1e-3;
        var middle = arc.PositionAt(0.5);
        // The tolerance off the arc, not a share of the radius, so a face that clears the arc by more than that passes
        var beside = middle + (centre - middle).Normalized() * (invert ? -Touch : Touch);
        if (!face.IsInside(inside) || !face.IsInside(beside))
            return (50, invert
                ? $"{circle}, hollowed, runs outside the face: the hollow would be deeper than the face."
                : $"{circle} lies outside the face: the round would be on the wrong side of the edges.", null, null);
        return (60, null, null, new Found(centre, r, arc, kept));
    }

    /// <summary>
    /// Where the circle touches a neighbour, as a position along it (0 at its start, 1 at its end), worked out from the
    /// geometry: for a line the distance from its start, for a circle the angle from its start times the radius, for
    /// another curve the position the foot was found at. Positions, not the point, cut the piece kept: <c>Edge.Trim</c>
    /// given the point projects it, which on a circle near its seam gives a whole turn too many.
    /// </summary>
    private static double PositionAlong(Side side, Edge neighbour, Point3D touch, double position, Frame frame)
    {
        double length = neighbour.Length;
        var start = neighbour.PositionAt(0);
        double u;
        switch (side.Kind)
        {
            case Kind.Line:
                u = (touch - start).Dot(neighbour.TangentAt(0)) / length;
                break;
            case Kind.Circle:
            {
                var (sx, sy) = frame.Local(start);
                var (tx, ty) = frame.Local(touch);
                double ax = sx - side.Ox, ay = sy - side.Oy, bx = tx - side.Ox, by = ty - side.Oy;
                // The angle from the start to the touch, the way the edge runs (its tangent at the start says which way)
                var (dx, dy) = frame.Local(neighbour.TangentAt(0));
                double turn = Math.Sign(ax * dy - ay * dx);
                double angle = Math.Atan2(turn * (ax * by - ay * bx), ax * bx + ay * by);
                if (angle < 0)
                    angle += 2 * Math.PI;
                u = side.Rho * angle / length;
                break;
            }
            default:
                u = position;
                break;
        }
        return Math.Clamp(u, 0, 1);
    }

    /// <summary>
    /// The foot of the normal from <paramref name="centre"/> to an edge's curve, run on past the edge's ends where the curve
    /// allows: the point where the curve's tangent is square to the line to the centre, found by the secant method along
    /// the curve from the edge's nearest point, with its position along the edge (0 to 1, beyond where run on). Null where
    /// it doesn't settle.
    /// </summary>
    private static (Point3D Point, double Position)? NormalFoot(Edge edge, Point3D centre, double size)
    {
        double Along(double u) => (edge.PositionAt(u) - centre).Dot(edge.TangentAt(u));
        double length = edge.Length;
        double u0 = edge.ParameterAtPoint(edge.DistanceToWithClosestPoints(centre).OnThis), u1 = u0 + 1e-6;
        double g0 = Along(u0), g1 = Along(u1);
        for (int i = 0; i < 60; i++)
        {
            if (Math.Abs(g1) <= 1e-14 * size)
                return (edge.PositionAt(u1), u1);
            if (g1 == g0)
                break;
            double u2 = u1 - g1 * (u1 - u0) / (g1 - g0);
            (u0, g0, u1) = (u1, g1, u2);
            g1 = Along(u1);
            if (Math.Abs(u1 - u0) * length <= 1e-13 * size)
                return (edge.PositionAt(u1), u1);
        }
        return Math.Abs(g1) <= 1e-12 * size ? (edge.PositionAt(u1), u1) : null;
    }

    /// <summary>
    /// A start for Newton's method where a curve isn't a line or circle: build123d's estimate, the Voronoi vertex of points
    /// along the three edges nearest to being equally far from them (the best three, averaged).
    /// </summary>
    private static (double X, double Y, double R) VoronoiSeed(Edge[] edges, Frame frame, int pointCount)
    {
        var fractions = Enumerable.Range(0, pointCount + 1).Select(i => i / (double)pointCount).ToList();
        var points = edges.SelectMany(e => e.Positions(fractions)).Select(frame.Local).ToList();
        var vertices = Operations.VoronoiVertices(points);
        var best = vertices
            .Select(v =>
            {
                var world = frame.World(v.X, v.Y);
                var distances = edges.Select(e => e.DistanceTo(world)).ToArray();
                double mean = distances.Average();
                return (v, mean, spread: distances.Max(d => Math.Abs(d - mean)));
            })
            .OrderBy(c => c.spread)
            .Take(3)
            .ToList();
        if (best.Count == 0)
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                "No start could be found for the full round's circle: the edges' points have no Voronoi vertex.", shapes: edges[0]);
        return (best.Average(b => b.v.X), best.Average(b => b.v.Y), best.Average(b => b.mean));
    }
}
