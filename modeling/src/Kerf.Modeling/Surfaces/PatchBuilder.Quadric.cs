using System.Globalization;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// A loop on a quadric: asked tangent all round to faces on one sphere, cylinder, cone or torus, or with nothing asked
/// tangent on one sphere; the patch is that surface trimmed by the loop (decision 3323). Exact, and as smooth across the
/// loop as the surface itself.
/// </summary>
internal static partial class PatchBuilder
{
    // The quadric the faces asked tangent lie on: its surface and its distance and normal, signed, computed directly
    // Its surfaces are the same quadric in frames turned about its axis (and, for a sphere, about other axes), tried in turn:
    // the kernel's split keeps a surface's seam as an edge, so a region the seam crosses comes in two pieces
    private sealed record Quadric(SurfaceKind Kind, IReadOnlyList<Surface> Surfaces, Func<Point3D, double> Distance, Func<Point3D, Vector3D> Normal,
                                  Func<Loop, Surface, (Interval U, Interval V)?> Bounds)
    {
        public Point3D Project(Point3D p) => p - Normal(p) * Distance(p);
    }

    // The patch on the quadric the loop lies on, or null where there isn't one, Coons or the plate then made. Two cases
    // (decision 3323): every edge asked tangent to faces on one sphere, cylinder, cone or torus, the region the loop bounds
    // away from them; or nothing asked tangent and the loop on one sphere (fitted to its points), the smaller of the two
    // regions it divides the sphere into. Points asked, or tangency along some edges only, leave it to the others. Refused
    // only where the region is truly ambiguous: away from the faces along one edge and towards them along another, or two
    // regions of nearly one size with no face to choose between them. Anything else that stops the quadric (no region, a
    // cap that can't be made or measures past its tolerance) leaves the loop to Coons or the plate (decision 3324)
    private static (Face, PatchReport)? OnQuadric(Loop given)
    {
        var runs = given.Runs;
        if (!given.Options.Points.IsEmpty)
            return null;
        bool tangent = runs.All(r => r.Support is not null);
        if (!tangent && runs.Any(r => r.Support is not null))
            return null;
        // On the quadric, the loop is held to its edges' own tolerance where that is coarser than the patch's: an exact cap
        // can't meet edges better than they lie on their faces (a Boolean's rim 6e-8 off a sphere of radius 0.01, whose T is
        // 4e-8). The report says the tolerance used (decision 3324)
        double own = runs.Max(r => r.Given.Tolerance);
        var loop = own > given.Tolerance ? given with { Tolerance = own, Term = ToleranceTerm.Inputs } : given;
        double tolerance = loop.Tolerance;
        Quadric? found = tangent ? QuadricOf(runs[0].Support!.Value, loop) : SphereThrough(loop);
        if (found is not { } quadric)
            return null;
        if (tangent)
        {
            // Every face asked tangent on the same quadric
            foreach (var support in runs.Select(r => r.Support!.Value).Distinct(ShapeComparer<Face>.Same))
            {
                if (!support.ToSurface().TryGetValue(out var surface) || surface.Kind != quadric.Kind)
                    return null;
                var (us, vs) = surface.Bounds;
                for (int i = 0; i <= 4; i++)
                    for (int j = 0; j <= 4; j++)
                        if (Math.Abs(quadric.Distance(surface.Evaluate(us.Minimum + (us.Maximum - us.Minimum) * i / 4, vs.Minimum + (vs.Maximum - vs.Minimum) * j / 4))) > tolerance)
                            return null;
            }
        }
        // The loop on it
        double off = runs.Max(r => r.Points.Max(p => Math.Abs(quadric.Distance(p))));
        if (off > tolerance)
            return null;
        // Which side of each edge its face lies on, once: where that can't be told, no region is away from it
        List<List<(Point3D At, Vector3D Across)>>? sides = null;
        if (tangent && (sides = Sides(loop, quadric)) is null)
            return null;

        Shape[] edges = [.. runs.Select(r => (Shape)r.Given)];
        var options = off > 1e-7 ? BooleanOptions.Default with { FuzzyTolerance = 2 * off } : null;
        ModelingException? ambiguous = null;
        Face? cap = null;
        foreach (var surface in quadric.Surfaces)
        {
            // The whole quadric (a band of a cylinder or a cone, as far as the loop and its size again, to the apex at most),
            // split along the loop, and its pieces joined across the edges that aren't the loop's (the surface's seams):
            // the regions the loop divides it into
            if (quadric.Bounds(loop, surface) is not { } bounds || !ShapeFactory.FromSurface(surface, bounds).TryGetValue(out var whole))
                continue;
            var splitting = BooleanOperations.Split([whole], [.. runs.Select(r => (Shape)r.Edge)], options);
            // A surface the loop doesn't split is passed for the next, a bug met in the split itself too; a bug met turning
            // its seams before the split (kerf.engine-fault carrying turning) fails the patch, never read as "try the next
            // surface" (the split lane's review 5, M1; review 6, S1)
            if (Failures.Faulted(splitting, () => "The patch's split of its quadric along the loop") is { } fault)
                throw fault;
            if (!splitting.TryGetValue(out var split))
                continue;
            var pieces = split.Shape.SubShapes<Face>().ToList();
            var (region, bounded) = Regions(pieces, loop);
            int chosen;
            if (tangent)
            {
                int? away;
                try
                {
                    away = Away(loop, quadric, sides!, pieces, region, edges);
                }
                catch (ModelingException e)
                {
                    // Sides that disagree are said only if no frame agrees
                    ambiguous ??= e;
                    continue;
                }
                if (away is not int c || !bounded[c])
                    continue;
                chosen = c;
            }
            else
            {
                // A sphere divided by the loop: two regions, each bounded by it (Jordan's theorem on the sphere), the patch
                // the smaller; of nearly one size, nothing says which
                if (bounded.Length != 2 || !bounded[0] || !bounded[1])
                    continue;
                var areas = new double[2];
                for (int k = 0; k < pieces.Count; k++)
                    areas[region[k]] += AreaOf(pieces[k]);
                if (!(areas[0] > 0) || !(areas[1] > 0))
                    continue;
                int small = areas[0] <= areas[1] ? 0 : 1;
                if (areas[small] > AmbiguousAreas * areas[1 - small])
                    throw Ambiguous(runs[0], string.Create(CultureInfo.InvariantCulture,
                        $"it divides the sphere into two regions of nearly one size ({areas[small]:G4} and {areas[1 - small]:G4} mm²), and no face asked tangent says which"), edges, tangent: false);
                chosen = small;
            }
            if ((cap = Joined(surface, pieces, region, chosen, loop)) is not null)
                break;
        }
        if (cap is not { } patch)
            return ambiguous is null ? null : throw ambiguous;
        if (tangent && patch.ToSurface().TryGetValue(out var capSurface))
        {
            // Not over the faces asked tangent: a region the loop bounds that they partly cover isn't away from them
            foreach (var (_, _, q) in Inside(patch, capSurface))
                foreach (var support in runs.Select(r => r.Support!.Value).Distinct(ShapeComparer<Face>.Same))
                {
                    var (uv, gap) = support.ParametersOf(q);
                    if (gap <= tolerance && support.Classify(uv).TryGetValue(out var where) && where == Containment.In)
                        return null;
                }
        }
        // Exact by construction, so measured past its tolerance or its angle it is the cap made, not the loop, that is
        // wrong: left to Coons or the plate, as is a cap that isn't valid (decision 3324)
        if (Measured(PatchConstruction.Quadric, patch, loop) is not { } measure || !Within(measure.Report, loop))
            return null;
        try
        {
            return Finished(measure, patch, loop);
        }
        catch (ModelingException)
        {
            return null;
        }
    }

    // Two regions a loop divides a sphere into are of nearly one size, and neither is chosen, past this ratio of their areas
    // (decision 3323)
    private const double AmbiguousAreas = 0.9;

    // A face's area, or NaN where it can't be measured
    private static double AreaOf(Face face)
    {
        try
        {
            return face.Area;
        }
        catch (ModelingException)
        {
            return double.NaN;
        }
    }

    // Whether an edge runs along the loop
    private static bool OnLoop(Edge edge, Loop loop)
    {
        if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
            return false;
        for (int k = 0; k <= 4; k++)
        {
            var q = curve.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * k / 4);
            if (loop.Runs.Min(r => Distance(r.Curve, r.Range, q)) > Math.Max(loop.Tolerance, 10 * edge.Tolerance))
                return false;
        }
        return true;
    }

    // The regions the pieces of a split make: pieces meeting along an edge that isn't the loop's (a piece of the surface's
    // seam, which the split keeps as an edge and which no frame turns away from a torus's outer equator) are one region
    // (decision 3324). And whether each region is bounded by the loop alone: an edge of the band's own ends, which only one
    // piece has and not as its seam, isn't (a cylinder's rim)
    private static (int[] Region, bool[] Bounded) Regions(List<Face> pieces, Loop loop)
    {
        var parent = Enumerable.Range(0, pieces.Count).ToArray();
        int Root(int k)
        {
            while (parent[k] != k)
                k = parent[k] = parent[parent[k]];
            return k;
        }
        // A seam piece reads as a seam of each piece it bounds, as they share the surface: so pieces are joined by the edges
        // they share, and an edge one piece has alone bounds the region unless it is that piece's own seam
        var users = new Dictionary<Edge, List<int>>(ShapeComparer<Edge>.Same);
        var inner = new HashSet<Edge>(ShapeComparer<Edge>.Same);
        for (int k = 0; k < pieces.Count; k++)
            foreach (var edge in pieces[k].Edges())
            {
                if (edge.IsDegenerate || OnLoop(edge, loop))
                    continue;
                if (!users.TryGetValue(edge, out var list))
                    users[edge] = list = [];
                if (!list.Contains(k))
                    list.Add(k);
                if (edge.IsSeam(pieces[k]))
                    inner.Add(edge);
            }
        foreach (var list in users.Values)
            for (int j = 1; j < list.Count; j++)
                parent[Root(list[j])] = Root(list[0]);
        var ids = new Dictionary<int, int>();
        var region = new int[pieces.Count];
        for (int k = 0; k < pieces.Count; k++)
        {
            int root = Root(k);
            if (!ids.TryGetValue(root, out int id))
                ids[root] = id = ids.Count;
            region[k] = id;
        }
        var bounded = Enumerable.Repeat(true, ids.Count).ToArray();
        foreach (var (edge, list) in users)
            if (list.Count < 2 && !inner.Contains(edge))
                bounded[region[list[0]]] = false;
        return (region, bounded);
    }

    // The region as one face: its piece, or where a seam divides it into several, the pieces merged, or else the quadric inside
    // the loop's wire made either way round; kept where it is valid, of the pieces' area, and holding a point of theirs. Null
    // if none is
    private static Face? Joined(Surface surface, List<Face> pieces, int[] region, int chosen, Loop loop)
    {
        var mine = Enumerable.Range(0, pieces.Count).Where(k => region[k] == chosen).Select(k => pieces[k]).ToList();
        if (mine.Count == 1)
            return mine[0];
        double area = mine.Sum(AreaOf);
        if (!(area > 0) || !mine[0].ToSurface().TryGetValue(out var first) || Inside(mine[0], first) is not [var (_, _, point), ..])
            return null;
        bool Holds(Face face)
        {
            if (!(Math.Abs(AreaOf(face) - area) <= 1e-5 * area))
                return false;
            var (uv, gap) = face.ParametersOf(point);
            return gap <= loop.Tolerance && face.Classify(uv).TryGetValue(out var where) && where == Containment.In;
        }
        // The pieces merged across the seams between them, keeping their edges along the loop and the curves on the surface
        // the split gave them (review 5, S2)
        if (TopoUtil.MakeCompound(mine.Select(f => (Shape)f)).Simplify(Merging).TryGetValue(out var merged)
            && merged.Shape.Faces() is [var one] && Holds(one))
            return one;
        // Else the quadric inside the loop's wire, its curves on the surface fitted
        if (!ShapeFactory.FromEdgesInAnyOrder(loop.Runs.Select(r => r.Edge)).TryGetValue(out var wire))
            return null;
        foreach (var boundary in (ReadOnlySpan<Wire>)[wire, wire.Reversed()])
        {
            if (!ShapeFactory.FromSurface(surface, boundary: boundary, checkResult: false).TryGetValue(out var raw)
                || !raw.FixFace().TryGetValue(out var fixedFace) || fixedFace.Shape.Type != ShapeKind.Face)
                continue;
            var face = (Face)fixedFace.Shape;
            if (Holds(face))
                return face;
        }
        return null;
    }

    // Faces merged, edges left as they are: the loop's edges stay the split's
    private static readonly SimplifyOptions Merging = new() { MergeEdges = false, MergeFaces = true, ConcatBSplines = false, AllowInternalEdges = false, CheckResult = true };

    // At each edge, the points to probe from and the step across it away from its face: its middle, or near it where that is
    // on the quadric's seam or pole. Null where the face's side can't be told along some edge
    private static List<List<(Point3D At, Vector3D Across)>>? Sides(Loop loop, Quadric quadric)
    {
        var sides = new List<List<(Point3D, Vector3D)>>();
        foreach (var run in loop.Runs)
        {
            var found = new List<(Point3D, Vector3D)>();
            foreach (var at in (ReadOnlySpan<double>)[0.5, 0.31, 0.69, 0.17, 0.83])
            {
                var p = run.At(at);
                var n = quadric.Normal(p);
                var t = run.DirectionAt(at);
                if (Inward(run.Support!.Value, p, n, t, loop.Diagonal) is int inward)
                    found.Add((p, n.Cross(t).Normalized() * -inward));
            }
            if (found.Count == 0)
                return null;
            sides.Add(found);
        }
        return sides;
    }

    // The region across the loop from the faces asked tangent, the same along every edge; null where the loop doesn't divide
    // the quadric (a cylinder's rim, a torus's meridian)
    private static int? Away(Loop loop, Quadric quadric, List<List<(Point3D At, Vector3D Across)>> sides, List<Face> pieces, int[] region, Shape[] edges)
    {
        double tolerance = loop.Tolerance;
        int? RegionOf(Point3D q)
        {
            for (int k = 0; k < pieces.Count; k++)
            {
                var (uv, gap) = pieces[k].ParametersOf(q);
                if (gap <= tolerance && pieces[k].Classify(uv).TryGetValue(out var where) && where == Containment.In)
                    return region[k];
            }
            return null;
        }
        int? away = null;
        bool separates = false;
        for (int i = 0; i < loop.Runs.Count; i++)
        {
            int? far = null, near = null;
            foreach (var (p, across) in sides[i])
            {
                for (double h = 1e-3 * loop.Diagonal; h >= 1e-7 * loop.Diagonal && (far is null || near is null); h /= 10)
                {
                    far ??= RegionOf(quadric.Project(p + across * h));
                    near ??= RegionOf(quadric.Project(p - across * h));
                }
                if (far is not null && near is not null)
                    break;
                (far, near) = (null, null);
            }
            if (far is not int f || near is not int s)
                return null;
            if (f == s)
                continue; // the loop doesn't divide the quadric here
            separates = true;
            if (away is int a && a != f)
                throw Ambiguous(loop.Runs[i], "its face lies on the side the other edges' faces leave free", edges);
            away = f;
        }
        return separates ? away : null;
    }

    // The sphere a loop with nothing asked tangent lies on: fitted to its points by least squares (|p|^2 + D.p + F = 0, over
    // the points centered and scaled), or null if there is none to speak of (the loop then within T of it is checked after)
    private static Quadric? SphereThrough(Loop loop)
    {
        var points = loop.Runs.SelectMany(r => r.Points).ToList();
        var center = new Point3D(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
        double scale = loop.Diagonal;
        if (!(scale > 0))
            return null;
        var m = new double[4, 5];
        foreach (var p in points)
        {
            double x = (p.X - center.X) / scale, y = (p.Y - center.Y) / scale, z = (p.Z - center.Z) / scale;
            Span<double> row = [x, y, z, 1];
            double rhs = -(x * x + y * y + z * z);
            for (int i = 0; i < 4; i++)
            {
                for (int j = 0; j < 4; j++)
                    m[i, j] += row[i] * row[j];
                m[i, 4] += row[i] * rhs;
            }
        }
        if (Solved(m) is not { } d)
            return null;
        double cx = -d[0] / 2, cy = -d[1] / 2, cz = -d[2] / 2, r2 = cx * cx + cy * cy + cz * cz - d[3];
        if (!(r2 > 0) || Math.Sqrt(r2) > MaxSphereRadius)
            return null;
        var sphereCenter = new Point3D(center.X + cx * scale, center.Y + cy * scale, center.Z + cz * scale);
        return SphereQuadric(new Sphere3D(new CoordinateSystem(sphereCenter, new Direction3D(0, 0, 1)), Math.Sqrt(r2) * scale), loop);
    }

    // A sphere larger than this many times the loop's size is a plane to rounding, not a sphere the loop was drawn on
    private const double MaxSphereRadius = 1e4;

    // Gaussian elimination with partial pivoting of an n x (n + 1) system; null where it is singular
    private static double[]? Solved(double[,] a)
    {
        int n = a.GetLength(0);
        double largest = 0;
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
                largest = Math.Max(largest, Math.Abs(a[i, j]));
        for (int c = 0; c < n; c++)
        {
            int pivot = c;
            for (int r = c + 1; r < n; r++)
                if (Math.Abs(a[r, c]) > Math.Abs(a[pivot, c]))
                    pivot = r;
            if (!(Math.Abs(a[pivot, c]) > 1e-12 * largest))
                return null;
            for (int k = 0; k <= n; k++)
                (a[c, k], a[pivot, k]) = (a[pivot, k], a[c, k]);
            for (int r = 0; r < n; r++)
            {
                if (r == c)
                    continue;
                double f = a[r, c] / a[c, c];
                for (int k = c; k <= n; k++)
                    a[r, k] -= f * a[c, k];
            }
        }
        var x = new double[n];
        for (int i = 0; i < n; i++)
            x[i] = a[i, n] / a[i, i];
        return x;
    }

    // Tangent: the faces asked tangent leave the region open; else the loop lies on a sphere and halves it near enough
    private static ModelingException Ambiguous(Run run, string why, Shape[] edges, bool tangent = true) =>
        Refusal(ModelingDiagnostics.PatchRegionAmbiguous, tangent
            ? string.Create(CultureInfo.InvariantCulture,
                $"The patch's faces asked tangent lie on one surface, but which region of it the loop bounds away from them is ambiguous at edge {run.Index + 1}: {why}. Ask fewer faces tangent, or patch the loop in parts.")
            : string.Create(CultureInfo.InvariantCulture,
                $"The loop lies on a sphere, but which region of it the patch is to be is ambiguous at edge {run.Index + 1}: {why}. Ask the patch tangent to a face along the loop, or patch the loop in parts."),
            [("edge", run.Index + 1)], edges);

    // A frame turned about its axis so that its seam lies opposite the loop: the kernel's split keeps a seam as an edge, so
    // a region across it would come in two pieces
    private static CoordinateSystem TurnedAway(CoordinateSystem frame, Loop loop)
    {
        var centroid = new Point3D(loop.Points.Average(p => p.X), loop.Points.Average(p => p.Y), loop.Points.Average(p => p.Z));
        var axis = (Vector3D)frame.Axis.Direction;
        var w = centroid - frame.Origin;
        var radial = w - axis * w.Dot(axis);
        if (!(radial.Magnitude > 1e-9 * Math.Max(1, loop.Diagonal)))
            return frame;
        var x = radial.Normalized().Reversed();
        return new CoordinateSystem(frame.Origin, frame.Axis.Direction, new Direction3D(x.X, x.Y, x.Z));
    }

    // The frames to try: turned away from the loop, then a quarter turn at a time about the axis; for a sphere, about its
    // other two axes as well
    private static List<CoordinateSystem> Frames(CoordinateSystem frame, Loop loop, bool otherAxes)
    {
        var axes = new List<CoordinateSystem> { frame };
        if (otherAxes)
        {
            axes.Add(new CoordinateSystem(frame.Origin, frame.XDirection, frame.YDirection));
            axes.Add(new CoordinateSystem(frame.Origin, frame.YDirection, frame.ZDirection));
        }
        var frames = new List<CoordinateSystem>();
        foreach (var axis in axes)
        {
            var away = TurnedAway(axis, loop);
            var z = (Vector3D)away.Axis.Direction;
            var x = (Vector3D)away.XDirection;
            foreach (var quarter in (ReadOnlySpan<int>)[0, 1, 2, 3])
            {
                double angle = quarter * Math.PI / 2;
                var turned = x * Math.Cos(angle) + z.Cross(x) * Math.Sin(angle);
                frames.Add(new CoordinateSystem(away.Origin, away.Axis.Direction, new Direction3D(turned.X, turned.Y, turned.Z)));
            }
        }
        return frames;
    }

    private static Quadric SphereQuadric(Sphere3D sphere, Loop loop)
    {
        var c = sphere.Origin;
        double r = sphere.Radius;
        return new Quadric(SurfaceKind.Sphere, [.. Frames(sphere.CoordinateSystem, loop, otherAxes: true).Select(f => (Surface)new SphericalSurface(new Sphere3D(f, r)))],
            p => (p - c).Magnitude - r, p => (p - c).Normalized(), (_, full) => full.Bounds);
    }

    // The face's quadric
    private static Quadric? QuadricOf(Face face, Loop loop)
    {
        if (!face.ToSurface().TryGetValue(out var surface))
            return null;

        if (surface.TryGetSphere(out var sphere))
            return SphereQuadric(sphere, loop);
        if (surface.TryGetCylinder(out var cylinder))
        {
            var o = cylinder.Origin;
            var d = (Vector3D)cylinder.Axis.Direction;
            double r = cylinder.Radius;
            Vector3D Radial(Point3D p) { var w = p - o; return w - d * w.Dot(d); }
            Surface[] surfaces = [.. Frames(cylinder.CoordinateSystem, loop, otherAxes: false).Select(f => (Surface)new CylindricalSurface(new Cylinder3D(f, r)))];
            return new Quadric(SurfaceKind.Cylinder, surfaces, p => Radial(p).Magnitude - r, p => Radial(p).Normalized(), (loop, full) =>
            {
                double lo = loop.Points.Min(p => (p - o).Dot(d)) - loop.Diagonal, hi = loop.Points.Max(p => (p - o).Dot(d)) + loop.Diagonal;
                return (full.Bounds.U, new Interval(lo, hi));
            });
        }
        if (surface.TryGetCone(out var cone))
        {
            double alpha = cone.SemiAngle.Radians, radius = cone.ReferenceRadius;
            var o = cone.Origin;
            var z = (Vector3D)cone.Axis.Direction;
            // The nappe the cone's surface is: its axis the way its radius grows, from the apex
            var d = alpha > 0 ? z : z.Reversed();
            double a = Math.Abs(alpha);
            var apex = cone.Apex;
            (Vector3D E, double Rho, double H) Polar(Point3D p) { var w = p - apex; double h = w.Dot(d); var radial = w - d * h; return (radial.Normalized(), radial.Magnitude, h); }
            Surface[] surfaces = [.. Frames(cone.CoordinateSystem, loop, otherAxes: false).Select(f => (Surface)new ConicalSurface(new Cone3D(f, cone.SemiAngle, radius)))];
            return new Quadric(SurfaceKind.Cone, surfaces, p => { var (_, rho, h) = Polar(p); return rho * Math.Cos(a) - h * Math.Sin(a); },
                p => { var (e, _, _) = Polar(p); return e * Math.Cos(a) - d * Math.Sin(a); }, (loop, full) =>
                {
                    // The surface's v runs along the generator: P = O + (R + v sin α)(cos u X + sin u Y) + v cos α Z
                    var vs = loop.Points.Select(p => (p - o).Dot(z) / Math.Cos(alpha)).ToList();
                    double lo = vs.Min() - loop.Diagonal, hi = vs.Max() + loop.Diagonal, at = -radius / Math.Sin(alpha);
                    if (Math.Sin(alpha) > 0)
                        lo = Math.Max(lo, at);
                    else
                        hi = Math.Min(hi, at);
                    return lo < hi ? (full.Bounds.U, new Interval(lo, hi)) : null;
                });
        }
        if (surface.TryGetTorus(out var torus))
        {
            var c = torus.Origin;
            var d = (Vector3D)torus.Axis.Direction;
            double big = torus.MajorRadius, small = torus.MinorRadius;
            Vector3D Tube(Point3D p) { var w = p - c; double h = w.Dot(d); var radial = w - d * h; var e = radial.Normalized(); return w - e * big; }
            Surface[] surfaces = [.. Frames(torus.CoordinateSystem, loop, otherAxes: false).Select(f => (Surface)new ToroidalSurface(new Torus3D(f, big, small)))];
            return new Quadric(SurfaceKind.Torus, surfaces, p => Tube(p).Magnitude - small, p => Tube(p).Normalized(), (_, full) => full.Bounds);
        }
        return null;
    }
}
