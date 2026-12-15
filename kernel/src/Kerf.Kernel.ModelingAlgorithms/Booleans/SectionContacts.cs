// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// Whether a section of faces one of which isn't elementary (a B-spline, Bezier, offset, extruded or revolved surface) is
/// proved incomplete near a tangential contact (decision 91201, placeholder). The
/// intersector traces a tangential contact on such faces only where it crosses their edges, if at all: a curve along which
/// a NURBS cylinder lies on a plane came back as its two ends, a paraboloid touching a plane at its apex as nothing, each a
/// success (the 17 tangential cases of jyviko's SSI corpus). This proves a miss, never suspects one: it finds a point where
/// the faces are within their tolerances of each other, their normals parallel within <see cref="LeastSine"/>, inside both
/// faces and clear of their edges, where they don't coincide around it, and that no edge or vertex of the section comes
/// near; a contact the section has, or one at the faces' edges (a fillet meeting its face), is never one.
/// </summary>
internal static class SectionContacts
{
    // Samples of each face's surface, each way, from which a contact is sought: the minima of the distance between the
    // two grids, refined
    internal const int Samples = 24;

    // The most minima refined for a pair of faces, the nearest first
    internal const int MostStarts = 32;

    // How many samples apart, either way, the starts spread over the grid are
    internal const int Spacing = 3;

    // The steps of one refinement, at most
    internal const int MostSteps = 100;

    // The sine of the angle between the normals below which a contact is tangential (SectionEdgesLost's LeastSine)
    internal const double LeastSine = SectionEdgesLost.LeastSine;

    // How far, as a share of the smaller face's size, a contact must be from the section, from the faces' edges, and how
    // far around it the faces must part, for it to be a miss: near a tangency a distance within tolerance fixes where the
    // contact is only to about the root of that tolerance, so this is wide on purpose
    internal const double Reach = 1e-2;

    // How many tolerances apart the faces must be, around a contact, for them not to coincide there
    internal const double Parting = 1;

    /// <summary>The error if the section of <paramref name="arguments"/> by <paramref name="tools"/>, <paramref name="section"/>, is
    /// proved incomplete near a tangential contact; otherwise null.</summary>
    internal static Diagnostic? Find(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape section, double fuzzyValue)
    {
        List<Face> objects = Faces(arguments), others = Faces(tools);
        var walking = new HashSet<Shape>(objects.Concat(others).Where(Parametric).Select(f => (Shape)f), ShapeHasher.Instance);
        if (walking.Count == 0)
        {
            // No intersection here walks: none of this costs anything
            return null;
        }
        var context = new IntersectionContext();
        var grids = new Dictionary<Shape, Grid>(ShapeHasher.Instance);
        Grid GridOf(Face face)
        {
            if (!grids.TryGetValue(face, out Grid? grid))
            {
                grid = new Grid(face, context);
                grids[face] = grid;
            }
            return grid;
        }

        // Each face's box, as the Booleans bound it, so that faces far apart are never sampled
        var boxes = new Dictionary<Shape, Box>(ShapeHasher.Instance);
        Box BoxOf(Face face)
        {
            if (!boxes.TryGetValue(face, out Box box))
            {
                box = new Box();
                Bounds.Add(face, ref box, false);
                boxes[face] = box;
            }
            return box;
        }

        var missed = new List<Point3D>();
        (Face Object, Face Tool, Point3D Where, double Gap)? first = null;
        foreach (Face f1 in objects)
        {
            foreach (Face f2 in others)
            {
                Cancellation.Current.ThrowIfCancellationRequested();
                if (!walking.Contains(f1) && !walking.Contains(f2))
                {
                    continue;
                }
                double touching = Tool.Tolerance(f1) + Tool.Tolerance(f2) + fuzzyValue;
                if (BoxOf(f1).IsOut(BoxOf(f2).Enlarged(touching)))
                {
                    continue;
                }
                Grid g1 = GridOf(f1), g2 = GridOf(f2);
                if (g1.Empty || g2.Empty || g1.Box.IsOut(g2.Box.Enlarged(touching + g1.Step + g2.Step)))
                {
                    continue;
                }
                double reach = Math.Max(Reach * Math.Min(g1.Size, g2.Size), 100 * touching);
                foreach (Point3D p in Contacts(g1, g2, touching))
                {
                    if (missed.Exists(q => q.DistanceTo(p) <= reach)
                        || !Clear(p, section, reach) || !Clear(p, Boundary(f1), reach) || !Clear(p, Boundary(f2), reach)
                        || Coincide(g1, g2, p, reach, touching))
                    {
                        continue;
                    }
                    missed.Add(p);
                    first ??= (f1, f2, p, Clear(p, section, double.MaxValue, out double gap) ? double.PositiveInfinity : gap);
                }
            }
        }
        if (first is { } one)
        {
            string near = double.IsPositiveInfinity(one.Gap) ? "the section is empty" : string.Create(CultureInfo.InvariantCulture, $"the section's nearest edge or vertex is {one.Gap:G3} from it");
            string message = string.Create(CultureInfo.InvariantCulture,
                $"The section is incomplete near a tangential contact: the faces touch at ({one.Where.X:G6}, {one.Where.Y:G6}, {one.Where.Z:G6}), inside both, and {near}{(missed.Count > 1 ? $" ({missed.Count} such contacts)" : "")}."
                + $" Kerf doesn't yet trace where a {Kind(one.Object)} and a {Kind(one.Tool)} touch tangentially: the section may lack a curve or a point there.");
            return Diagnostic.Error(BooleanDiagnostics.SectionContactMissed, message).WithShapes(one.Object, one.Tool).WithValue("contacts", missed.Count);
        }
        return null;
    }

    // The points where the two faces' surfaces touch tangentially, within the touching distance, inside both faces
    private static List<Point3D> Contacts(Grid g1, Grid g2, double touching)
    {
        int n = Samples;
        var nearest = new double[n * n];
        var partner = new int[n * n];
        for (int i = 0; i < n * n; i++)
        {
            double best = double.MaxValue;
            int at = 0;
            Point3D p = g1.Points[i];
            // The other grid's rows by their boxes: a row whose box is farther than the best so far has nothing nearer
            for (int row = 0; row < n; row++)
            {
                if (g2.RowDistanceSquared(row, p) >= best)
                {
                    continue;
                }
                for (int j = row * n; j < (row + 1) * n; j++)
                {
                    double d = p.DistanceSquaredTo(g2.Points[j]);
                    if (d < best)
                    {
                        best = d;
                        at = j;
                    }
                }
            }
            nearest[i] = Math.Sqrt(best);
            partner[i] = at;
        }
        // The grid's local minima of the distance near enough to hide a contact between samples, first
        double gate = g1.Step + g2.Step + touching;
        var starts = new List<int>();
        for (int a = 0; a < n; a++)
        {
            for (int b = 0; b < n; b++)
            {
                int i = a * n + b;
                if (nearest[i] > gate)
                {
                    continue;
                }
                bool least = true;
                for (int da = -1; da <= 1 && least; da++)
                {
                    for (int db = -1; db <= 1 && least; db++)
                    {
                        int aa = a + da, bb = b + db;
                        if ((da != 0 || db != 0) && aa >= 0 && aa < n && bb >= 0 && bb < n && nearest[aa * n + bb] < nearest[i])
                        {
                            least = false;
                        }
                    }
                }
                if (least)
                {
                    starts.Add(i);
                }
            }
        }
        starts.Sort((x, y) => nearest[x].CompareTo(nearest[y]));
        // Then the other samples near enough, spread over the grid: along a tangential contact the distance is flat, its
        // samples' minima only where the grid happens to fall nearest, often at the contact's ends, which the section has
        var near = new List<int>();
        for (int i = 0; i < n * n; i++)
        {
            if (nearest[i] <= gate)
            {
                near.Add(i);
            }
        }
        near.Sort((x, y) => nearest[x].CompareTo(nearest[y]));
        var chosen = new List<int>(starts.Take(MostStarts));
        foreach (int i in near)
        {
            if (chosen.Count >= MostStarts)
            {
                break;
            }
            if (!chosen.Exists(k => Math.Max(Math.Abs(k / n - i / n), Math.Abs(k % n - i % n)) < Spacing))
            {
                chosen.Add(i);
            }
        }
        var found = new List<Point3D>();
        foreach (int i in chosen)
        {
            Cancellation.Current.ThrowIfCancellationRequested();
            int j = partner[i];
            var (u1, v1) = g1.Uv(i);
            var (u2, v2) = g2.Uv(j);
            if (!Refine(g1, g2, ref u1, ref v1, ref u2, ref v2, touching, out Point3D p, out double sine)
                || sine >= LeastSine
                || !g1.Inside(u1, v1) || !g2.Inside(u2, v2))
            {
                continue;
            }
            found.Add(p);
        }
        return found;
    }

    // Levenberg-Marquardt on S1(u1, v1) - S2(u2, v2) from the start, kept within the faces' parameter ranges: true where it
    // ends within the touching distance, not on a range's end, with the midpoint and the sine of the normals' angle there
    private static bool Refine(Grid g1, Grid g2, ref double u1, ref double v1, ref double u2, ref double v2, double touching,
                               out Point3D at, out double sine)
    {
        at = default;
        sine = 1;
        double[] x = [u1, v1, u2, v2];
        double f = Residual(g1, g2, x, out Vector3D r, out Vector3D a, out Vector3D b, out Vector3D c, out Vector3D d);
        double lambda = 1e-6;
        Span<double> m = stackalloc double[16];
        Span<double> g = stackalloc double[4];
        Span<double> step = stackalloc double[4];
        double[] trial = new double[4];
        Span<double> s = stackalloc double[16];
        for (int k = 0; k < MostSteps && f > 1e-6 * touching * touching; k++)
        {
            // Within the touching distance at an angle: a crossing, which the intersector traces, and never a contact
            if (f <= touching * touching && Sine(a, b, c, d) >= LeastSine)
            {
                return false;
            }
            Vector3D[] columns = [a, b, -c, -d];
            for (int p = 0; p < 4; p++)
            {
                g[p] = columns[p].Dot(r);
                for (int q = 0; q < 4; q++)
                {
                    m[p * 4 + q] = columns[p].Dot(columns[q]);
                }
            }
            bool moved = false;
            for (int tries = 0; tries < 12 && !moved; tries++)
            {
                m.CopyTo(s);
                for (int p = 0; p < 4; p++)
                {
                    s[p * 4 + p] += lambda * (m[p * 4 + p] + 1e-12);
                    step[p] = -g[p];
                }
                if (!Solve(s, step))
                {
                    lambda *= 10;
                    continue;
                }
                for (int p = 0; p < 4; p++)
                {
                    trial[p] = x[p] + step[p];
                }
                g1.Clamp(ref trial[0], ref trial[1]);
                g2.Clamp(ref trial[2], ref trial[3]);
                double ft = Residual(g1, g2, trial, out Vector3D rt, out Vector3D at1, out Vector3D bt, out Vector3D ct, out Vector3D dt);
                if (ft < f)
                {
                    bool still = Math.Abs(trial[0] - x[0]) + Math.Abs(trial[1] - x[1]) + Math.Abs(trial[2] - x[2]) + Math.Abs(trial[3] - x[3]) == 0;
                    trial.CopyTo(x, 0);
                    (f, r, a, b, c, d) = (ft, rt, at1, bt, ct, dt);
                    lambda = Math.Max(lambda / 3, 1e-12);
                    moved = !still;
                }
                else
                {
                    lambda *= 4;
                }
            }
            if (!moved)
            {
                break;
            }
        }
        (u1, v1, u2, v2) = (x[0], x[1], x[2], x[3]);
        if (Math.Sqrt(f) > touching || g1.OnEnd(u1, v1) || g2.OnEnd(u2, v2))
        {
            return false;
        }
        sine = Sine(a, b, c, d);
        if (double.IsNaN(sine))
        {
            return false;
        }
        g1.Surface.D0(u1, v1, out Point3D p1);
        at = new Point3D(p1.X - 0.5 * r.X, p1.Y - 0.5 * r.Y, p1.Z - 0.5 * r.Z);
        return true;
    }

    // The sine of the angle between the normals of the two surfaces' tangent planes, NaN where either has none
    private static double Sine(Vector3D a, Vector3D b, Vector3D c, Vector3D d)
    {
        Vector3D n1 = a.Cross(b), n2 = c.Cross(d);
        double l1 = n1.Magnitude, l2 = n2.Magnitude;
        return l1 < 1e-12 || l2 < 1e-12 ? double.NaN : n1.Cross(n2).Magnitude / (l1 * l2);
    }

    private static double Residual(Grid g1, Grid g2, double[] x, out Vector3D r, out Vector3D a, out Vector3D b, out Vector3D c, out Vector3D d)
    {
        g1.Surface.D1(x[0], x[1], out Point3D p1, out a, out b);
        g2.Surface.D1(x[2], x[3], out Point3D p2, out c, out d);
        r = new Vector3D(p1.X - p2.X, p1.Y - p2.Y, p1.Z - p2.Z);
        return r.Dot(r);
    }

    // Gaussian elimination with partial pivoting of the 4x4 system, the solution left in rhs; false where singular
    private static bool Solve(Span<double> m, Span<double> rhs)
    {
        const int n = 4;
        double scale = 0;
        for (int i = 0; i < n * n; i++)
        {
            scale = Math.Max(scale, Math.Abs(m[i]));
        }
        if (!(scale > 0) || !double.IsFinite(scale))
        {
            return false;
        }
        for (int col = 0; col < n; col++)
        {
            int pivot = col;
            for (int row = col + 1; row < n; row++)
            {
                if (Math.Abs(m[row * n + col]) > Math.Abs(m[pivot * n + col]))
                {
                    pivot = row;
                }
            }
            if (Math.Abs(m[pivot * n + col]) <= 1e-300 + 1e-15 * scale)
            {
                return false;
            }
            if (pivot != col)
            {
                for (int k = 0; k < n; k++)
                {
                    (m[col * n + k], m[pivot * n + k]) = (m[pivot * n + k], m[col * n + k]);
                }
                (rhs[col], rhs[pivot]) = (rhs[pivot], rhs[col]);
            }
            for (int row = col + 1; row < n; row++)
            {
                double factor = m[row * n + col] / m[col * n + col];
                for (int k = col; k < n; k++)
                {
                    m[row * n + k] -= factor * m[col * n + k];
                }
                rhs[row] -= factor * rhs[col];
            }
        }
        for (int row = n - 1; row >= 0; row--)
        {
            double sum = rhs[row];
            for (int k = row + 1; k < n; k++)
            {
                sum -= m[row * n + k] * rhs[k];
            }
            rhs[row] = sum / m[row * n + row];
        }
        for (int i = 0; i < n; i++)
        {
            if (!double.IsFinite(rhs[i]))
            {
                return false;
            }
        }
        return true;
    }

    // Whether the faces stay within the touching distance of each other all around p, as far as the reach: they coincide
    // there, which the section gives as a region's boundary, not a contact
    private static bool Coincide(Grid g1, Grid g2, Point3D p, double reach, double touching)
    {
        if (!g1.Nearest(p, out double u, out double v))
        {
            return false;
        }
        g1.Surface.D1(u, v, out _, out Vector3D du, out Vector3D dv);
        double lu = du.Magnitude, lv = dv.Magnitude;
        if (lu < 1e-12 || lv < 1e-12)
        {
            return false;
        }
        int within = 0, tried = 0;
        foreach (var (su, sv) in new[] { (1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0), (0.7, 0.7), (-0.7, 0.7), (0.7, -0.7), (-0.7, -0.7) })
        {
            double uu = u + su * reach / lu, vv = v + sv * reach / lv;
            if (!g1.Within(uu, vv))
            {
                continue;
            }
            g1.Surface.D0(uu, vv, out Point3D q);
            tried++;
            if (g2.Nearest(q, out double u2, out double v2))
            {
                g2.Surface.D0(u2, v2, out Point3D q2);
                if (q.DistanceTo(q2) <= Parting * touching)
                {
                    within++;
                }
            }
        }
        return tried > 0 && within == tried;
    }

    // Whether p is farther than reach from the shape (true where the shape is empty or the distance can't be had)
    private static bool Clear(Point3D p, Shape shape, double reach) => Clear(p, shape, reach, out _);

    private static bool Clear(Point3D p, Shape shape, double reach, out double distance)
    {
        distance = double.PositiveInfinity;
        if (shape.IsDefault || !new Explorer(shape, ShapeKind.Vertex).More())
        {
            return true;
        }
        Shape vertex = new MakeVertex(p).InternalVertex();
        if (vertex.Distance(shape) is { IsSuccess: true } measured)
        {
            distance = measured.Value.Value;
            return distance > reach;
        }
        return true;
    }

    // The face's edges, as one shape
    private static Shape Boundary(Face face)
    {
        var edges = new List<Shape>();
        for (var each = new Explorer(face, ShapeKind.Edge); each.More(); each.Next())
        {
            edges.Add(each.Current());
        }
        return Compound.Create(edges);
    }

    private static List<Face> Faces(IReadOnlyList<Shape> shapes)
    {
        var faces = new List<Face>();
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Shape shape in shapes)
        {
            for (var each = new Explorer(shape, ShapeKind.Face); each.More(); each.Next())
            {
                if (seen.Add(each.Current()))
                {
                    faces.Add(ShapeCasts.Face(each.Current()));
                }
            }
        }
        return faces;
    }

    // A face whose intersections walk, not one of the elementary surfaces, whose pairs are solved in closed form
    private static bool Parametric(Face face) => new FaceSurfaceAdaptor(face, false).GetType() switch
    {
        SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus => false,
        _ => true,
    };

    private static string Kind(Face face) => new FaceSurfaceAdaptor(face, false).GetType() switch
    {
        SurfaceKind.Plane => "plane",
        SurfaceKind.Cylinder => "cylinder",
        SurfaceKind.Cone => "cone",
        SurfaceKind.Sphere => "sphere",
        SurfaceKind.Torus => "torus",
        SurfaceKind.BezierSurface => "Bezier surface",
        SurfaceKind.BSplineSurface => "B-spline surface",
        SurfaceKind.SurfaceOfRevolution => "surface of revolution",
        SurfaceKind.SurfaceOfExtrusion => "surface of extrusion",
        SurfaceKind.OffsetSurface => "offset surface",
        _ => "surface",
    };

    // A face's surface sampled on a grid over its parameter ranges
    private sealed class Grid
    {
        internal FaceSurfaceAdaptor Surface { get; }
        internal Point3D[] Points { get; } = new Point3D[Samples * Samples];
        internal Box Box { get; }
        internal double Size { get; }
        internal double Step { get; }
        internal bool Empty { get; }
        private readonly Face _face;
        private readonly IntersectionContext _context;
        private readonly double _u0, _u1, _v0, _v1;
        private readonly (Point3D Low, Point3D High)[] _rows = new (Point3D, Point3D)[Samples];

        internal Grid(Face face, IntersectionContext context)
        {
            _face = face;
            _context = context;
            Surface = new FaceSurfaceAdaptor(face, false);
            context.UVBounds(face, out _u0, out _u1, out _v0, out _v1);
            var box = new Box();
            Box = box;
            if (!(double.IsFinite(_u0) && double.IsFinite(_u1) && double.IsFinite(_v0) && double.IsFinite(_v1)) || _u1 <= _u0 || _v1 <= _v0)
            {
                Empty = true;
                return;
            }
            int n = Samples;
            double step = 0;
            for (int a = 0; a < n; a++)
            {
                for (int b = 0; b < n; b++)
                {
                    var (u, v) = Uv(a * n + b);
                    Surface.D0(u, v, out Point3D p);
                    Points[a * n + b] = p;
                    box.Add(p);
                    if (a > 0)
                    {
                        step = Math.Max(step, p.DistanceTo(Points[(a - 1) * n + b]));
                    }
                    if (b > 0)
                    {
                        step = Math.Max(step, p.DistanceTo(Points[a * n + b - 1]));
                    }
                }
            }
            for (int a = 0; a < n; a++)
            {
                double lx = double.MaxValue, ly = double.MaxValue, lz = double.MaxValue, hx = double.MinValue, hy = double.MinValue, hz = double.MinValue;
                for (int b = 0; b < n; b++)
                {
                    Point3D p = Points[a * n + b];
                    (lx, ly, lz) = (Math.Min(lx, p.X), Math.Min(ly, p.Y), Math.Min(lz, p.Z));
                    (hx, hy, hz) = (Math.Max(hx, p.X), Math.Max(hy, p.Y), Math.Max(hz, p.Z));
                }
                _rows[a] = (new Point3D(lx, ly, lz), new Point3D(hx, hy, hz));
            }
            Box = box;
            Step = step;
            box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
            Size = Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
        }

        // The squared distance from p to the box of the grid's row (its samples at one u)
        internal double RowDistanceSquared(int row, Point3D p)
        {
            var (lo, hi) = _rows[row];
            double dx = Math.Max(0, Math.Max(lo.X - p.X, p.X - hi.X)), dy = Math.Max(0, Math.Max(lo.Y - p.Y, p.Y - hi.Y)),
                   dz = Math.Max(0, Math.Max(lo.Z - p.Z, p.Z - hi.Z));
            return dx * dx + dy * dy + dz * dz;
        }

        internal (double U, double V) Uv(int index)
        {
            int a = index / Samples, b = index % Samples;
            return (_u0 + (_u1 - _u0) * a / (Samples - 1), _v0 + (_v1 - _v0) * b / (Samples - 1));
        }

        internal void Clamp(ref double u, ref double v)
        {
            u = Math.Clamp(u, _u0, _u1);
            v = Math.Clamp(v, _v0, _v1);
        }

        internal bool Within(double u, double v) => u >= _u0 && u <= _u1 && v >= _v0 && v <= _v1;

        // On an end of either range, to 1e-9 of it
        internal bool OnEnd(double u, double v)
        {
            double eu = 1e-9 * (_u1 - _u0), ev = 1e-9 * (_v1 - _v0);
            return u - _u0 <= eu || _u1 - u <= eu || v - _v0 <= ev || _v1 - v <= ev;
        }

        internal bool Inside(double u, double v) => _context.IsPointInFace(_face, new Point2D(u, v));

        // The parameters of the face's surface's point nearest p
        internal bool Nearest(Point3D p, out double u, out double v)
        {
            u = v = 0;
            var projector = _context.ProjPS(_face);
            projector.Perform(p);
            if (!projector.IsDone || projector.NbPoints() == 0)
            {
                return false;
            }
            projector.LowerDistanceParameters(out u, out v);
            return true;
        }
    }
}
