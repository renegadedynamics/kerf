using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// The circle of a full round (decision 11701): the circle that touches an edge of a flat face and both its neighbours,
/// each from the face's side and within the edge's extent, and lies inside the face. For lines and circular arcs it is
/// found in closed form; for other curves by Newton's method from the Voronoi estimate build123d uses. Either way the
/// circle is checked against the edges themselves before it is used, and where no such circle exists the round is refused.
/// </summary>
internal static class FullRoundCircle
{
    /// <summary>
    /// The circle, where it touches the edge being replaced and its two neighbours, and the arc from the first neighbour to
    /// the second through where it touches the edge (or, hollowed, through the point opposite).
    /// </summary>
    internal readonly record struct Found(Point3D Centre, double Radius, Point3D OnEdge, Point3D OnFirst, Point3D OnSecond, Edge Arc);

    private enum Kind { Line, Circle, Curve }

    // Solutions closer than this (of the edges' size) to touching are the rounding of the arithmetic; the closed form and
    // the Newton steps after it reach about 1e-16
    private const double ResidualAnalytic = 1e-12;
    // The kernel's projection onto a general curve converges to about 1e-12 of its size
    private const double ResidualCurve = 1e-10;
    // How far (of the edges' size) a point may be from an edge and still count as on it
    private const double OnEdge = 1e-9;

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
        if (face.GeomType != GeomType.Plane)
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                $"A full round is made in a flat face, and this edge's face is a {face.GeomType.ToString().ToLowerInvariant()}.",
                shapes: edge);
        var normal = face.NormalAt();
        var start = edge.PositionAt(0);
        var along = edge.PositionAt(1) - start;
        if (along.Magnitude < Constants.Tolerance)
            along = edge.TangentAt(0);
        var x = (along - normal * along.Dot(normal)).Normalized();
        var frame = new Frame(start, x, normal.Crossed(x));

        Edge[] edges = [edge, first, second];
        var sides = edges.Select(e => SideOf(e, frame)).ToArray();
        double size = edges.Sum(e => e.Length);

        bool analytic = sides.All(s => s.Kind != Kind.Curve);
        // Where the algebra can't separate the solutions (two concentric arcs, say), Newton's method is started from
        // build123d's estimate instead
        var candidates = (analytic ? ClosedForm(sides) : null) ?? [VoronoiSeed(edges, frame, seedPointCount)];

        // Newton's steps from each: they leave a closed-form solution where it is, to the last bits, and bring a seed onto
        // the curves
        var polished = new List<(double X, double Y, double R, double Residual)>();
        foreach (var c in candidates)
            if (Newton(sides, c, size) is { } p)
                polished.Add(p);

        // The largest of the circles that pass every check is the round: "the largest empty circle" that touches the three
        string? reason = null;
        Edge? blame = null;
        foreach (var (cx, cy, r, residual) in polished.OrderByDescending(p => p.R))
        {
            var why = Check(face, sides, frame, edges, cx, cy, r, residual, size, analytic, invert, out var culprit, out var arc, out var feet);
            if (why is null)
                return new Found(frame.World(cx, cy), r, feet[0], feet[1], feet[2], arc!.Value);
            if (reason is null)
                (reason, blame) = (why, culprit);
        }
        throw Failures.Expected(ModelingDiagnostics.NoSolution,
            reason ?? "No circle touches this edge and both its neighbours from inside the face: there is no full round here.",
            shapes: blame ?? edge);
    }

    private static Side SideOf(Edge edge, Frame frame)
    {
        switch (edge.GeomType)
        {
            case GeomType.Line:
            {
                var (px, py) = frame.Local(edge.PositionAt(0));
                var (nx, ny) = InwardNormal(edge, edge.PositionAt(0.5), frame);
                return new Side(edge, Kind.Line, frame) { Px = px, Py = py, Nx = nx, Ny = ny };
            }
            case GeomType.Circle when edge.ArcCenter is { } centre && edge.Radius is { } radius:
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
        return [.. ts.Select(t => (x0 + t * dx, y0 + t * dy, r0 + t * dr))];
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
    /// Why the circle isn't the round, or null where it is: it must be a circle, touch each edge's curve within the edge,
    /// be as far from each edge as its radius by the kernel's own measure, its arc (convex, or hollowed with
    /// <paramref name="invert"/>) must keep clear of the face's other edges, and it must lie on the face's side.
    /// </summary>
    private static string? Check(Face face, Side[] sides, Frame frame, Edge[] edges, double cx, double cy, double r, double residual,
                                 double size, bool analytic, bool invert, out Edge? culprit, out Edge? arc,
                                 out Point3D[] feet)
    {
        culprit = null;
        arc = null;
        feet = [];
        var inv = CultureInfo.InvariantCulture;
        string[] names = ["this edge", "its first neighbour", "its second neighbour"];
        if (!(r > 0) || !double.IsFinite(cx + cy + r))
            return "No circle touches this edge and both its neighbours from inside the face: there is no full round here.";
        var centre = frame.World(cx, cy);
        string circle = string.Create(inv, $"The circle touching this edge and both its neighbours (radius {r:G9}, centre ({centre.X:G9}, {centre.Y:G9}, {centre.Z:G9}))");
        if (residual > (analytic ? ResidualAnalytic : ResidualCurve) * size)
            return string.Create(inv, $"{circle} couldn't be found to touch them: it is {residual:G3} from touching after Newton's method.");
        double onEdge = OnEdge * size;
        for (int i = 0; i < 3; i++)
        {
            var (fx, fy) = sides[i].Foot(cx, cy);
            var foot = frame.World(fx, fy);
            double off = edges[i].DistanceTo(foot);
            if (off > onEdge)
            {
                culprit = edges[i];
                string why = i == 0
                    ? "a corner at its end turns back into the face"
                    : "the neighbour is too short for a full round, or the edges open away from each other";
                return string.Create(inv, $"{circle} touches the curve of {names[i]} beyond its end, {off:G3} from it: {why}.");
            }
            double distance = edges[i].DistanceTo(centre);
            if (Math.Abs(distance - r) > onEdge)
            {
                culprit = edges[i];
                return string.Create(inv, $"{circle} is {distance:G9} from {names[i]}, not its radius.");
            }
        }
        // The arc that will be built, not the whole circle, must keep clear of the face's other edges: the circle may reach
        // past the far end of a slender face where the arc, above its tangent points, doesn't
        feet = [.. sides.Select(s => s.Foot(cx, cy)).Select(f => frame.World(f.X, f.Y))];
        var through = invert ? centre + (centre - feet[0]) : feet[0];
        var made = Edge.MakeThreePointArc(feet[1], through, feet[2]);
        // A neighbour touched at its far end is replaced by the arc whole, which there meets the next edge on
        var farEnds = new List<Point3D>();
        for (int i = 1; i < 3; i++)
            foreach (var end in new[] { edges[i].PositionAt(0), edges[i].PositionAt(1) })
                if (end.DistanceTo(feet[i]) <= onEdge && edges[0].DistanceTo(end) > onEdge)
                    farEnds.Add(end);
        foreach (var other in face.Edges())
        {
            if (edges.Any(e => e.IsSame(other)))
                continue;
            var (gap, onArc, _) = made.DistanceToWithClosestPoints(other);
            if (gap <= onEdge && !farEnds.Any(f => f.DistanceTo(onArc) <= onEdge))
            {
                culprit = other;
                return $"{circle} crosses another edge of the face, {(invert ? "hollowed" : "rounded")}: there is no room for a full round.";
            }
        }
        // The face's side of each edge was taken from the edge's direction in the face; a point just inside the circle where
        // it touches the edge must be in the face, or that was wrong
        var inside = feet[0] + (centre - feet[0]) * 1e-3;
        if (!face.IsInside(inside))
            return $"{circle} lies outside the face: the round would be on the wrong side of the edges.";
        arc = made;
        return null;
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
