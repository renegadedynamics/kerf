// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Library;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// The inputs of a split with each periodic face whose seam lies near the other side, within a hundred times their
/// tolerances and not crossing it, given its seam again where it lies far from them (decision 3350). A
/// periodic face's seam is only where its parameters close, not a feature of the solid: the face on the same surface,
/// bounded by the same edges, with its seam elsewhere, is the same face. A plane a few tolerances from a seam leaves a sliver
/// between them narrower than a tolerance, which the pave filler can't hold: it grows the seam's vertices onto the plane, or
/// takes the seam for a common part of the two, and the split comes out wrong (decision 3346). The seam moved away, the
/// plane crosses an ordinary face.
/// </summary>
/// <remarks>
/// Any surface periodic in u or v: a cylinder, cone, sphere, torus, surface of revolution or periodic B-spline; first the
/// seams along u (the iso-line of u where the face closes), then along v (a torus's outer equator, a revolved closed
/// profile's start). The surface isn't changed, only the face's domain in it: the same surface, its edges' curves on it
/// moved by whole periods, the edges crossing the new seam split there, the old seam replaced by a new one along the
/// iso-line chosen, its image in the history. So the face's points and the surface's parameters are exactly what they were.
/// Single-face periodic bodies only: two periodic faces sharing an edge, both remade, don't share it after, and the shape
/// isn't valid, so nothing is moved for any body of the operation: one such body anywhere in it (a filleted pin) stops the
/// turning of every body in it (decision 3350's known limit). Each image in the history is its own shape's (decision 3354).
/// </remarks>
internal static partial class TurnedSeams
{

    // How near, in the tolerances of the seam, the other face and the fuzzy value, a seam must come to another face, where it
    // doesn't cross it, for the face to be given a new seam. The sweep's wrong splits were from 0.6 to 30 tolerances away
    internal const double Band = 100;

    // The band's least, of the seam's size: a torus 1.2e5 across split 1e-4 from its outer equator, 500 tolerances, gave a
    // result of bad orientation; the intersections' own precision is relative
    private const double Relative = 1e-8;

    // The sine of the angle at which a seam crossing another face crosses it as any edge does: the crossing is a point, and
    // the seam is moved only where it runs along the face
    private const double Transverse = 0.1;

    // The samples of a seam, or of an iso-line tried for one
    private const int Samples = 16;

    // The iso-lines tried, evenly round the period, besides the middles of the widest runs between the face's own vertices
    private const int Grid = 48;

    // The samples along an edge's curve on the face for where it crosses the new seam and where it turns back
    private const int EdgeSamples = 128;

    // How far, of the period, the new seam keeps from the face's vertices and from where its edges turn back along the seam
    private const double ClearOfMarks = 1e-3;

    // The same volume, of the larger, for a solid remade, as BooleanVolumes measures it
    private const double Same = 1e-5;

    /// <summary>
    /// The arguments and tools with their seams near the other side moved away from it, and the history of that, or null where
    /// no seam is near, or a shape couldn't be remade the same.
    /// </summary>
    /// <param name="arguments">The arguments.</param>
    /// <param name="tools">The tools.</param>
    /// <param name="fuzzyValue">The fuzzy value of the operation.</param>
    /// <param name="alongPlanes">For a cut, common or fuse: only a seam that runs along a plane face of the other side,
    /// within the face's box, over two samples or more, is moved, and spheres are left to the turning made again (decision
    /// 2820); not a seam that touches a face at a point, nor one near a curved face (decision 3351).</param>
    internal static (Shape[] Arguments, Shape[] Tools, ShapeHistory History)? Turn(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, double fuzzyValue,
                                                                                bool alongPlanes = false)
    {
        try
        {
            return Turned(arguments, tools, fuzzyValue, alongPlanes);
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            // A face the engine couldn't remake leaves the operation as given: the turning is only a help
            return null;
        }
    }

    /// <summary>
    /// <see cref="Turn(IReadOnlyList{Shape}, IReadOnlyList{Shape}, double, bool)"/> for an operation: a bug in the port met in
    /// the turning (<see cref="FailureDiagnostics.IsBug"/>: a null reference, an index out of range…) is said in
    /// <paramref name="fault"/>, a <c>kerf.engine-fault</c> error the operation fails with, never hidden by making the
    /// operation as given, which near a seam can be silently wrong and, for a cut, common or fuse, no check judges (review 4's
    /// S1). An engine failure still leaves the operation as given; neither cancellation nor a lack of memory is caught.
    /// </summary>
    internal static (Shape[] Arguments, Shape[] Tools, ShapeHistory History)? Turn(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, double fuzzyValue,
                                                                                bool alongPlanes, out Diagnostic? fault)
    {
        fault = null;
        try
        {
            return Turn(arguments, tools, fuzzyValue, alongPlanes);
        }
        catch (Exception e) when (FailureDiagnostics.IsBug(e))
        {
            fault = Fault("moving the seams near the other inputs away", e);
            return null;
        }
    }

    // The error for a bug in the port met while the inputs were remade before an operation, which it fails with: a
    // kerf.engine-fault carrying turning = 1, so that a route that fails with a turning's fault (which would leave what was
    // made unchecked near a seam or a pole) tells it from a bug met in a Boolean itself, which it handles as it always has
    // (the split lane's review 6, S1)
    internal static Diagnostic Fault(string doing, Exception e) =>
        Diagnostic.Error(DiagnosticCode.EngineFault,
                         $"The operation wasn't made: Kerf met a fault of its own {doing} ({FailureDiagnostics.ToDiagnostic(e).Message}), and made as given it can be wrong there.")
            .WithValue(FaultValue, 1);

    // The value a turning's fault carries: kernel/docs/api/diagnostics.md, kerf.engine-fault (Kerf.Modeling's Failures reads
    // the same name)
    internal const string FaultValue = "turning";

    // Whether a diagnostic is a turning's fault: an error, kerf.engine-fault, carrying turning (Fault's), not any other bug
    internal static bool IsFault(Diagnostic d) => d.IsError && d.Code == DiagnosticCode.EngineFault && d.TryGetValue(FaultValue, out _);

    // For the tests only: called with each periodic face the turning looks at, on the thread turning, so a test can make it
    // meet a fault (review 4's S1)
    [ThreadStatic]
    internal static Action<Face>? s_looking;

    private static (Shape[] Arguments, Shape[] Tools, ShapeHistory History)? Turned(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, double fuzzyValue,
                                                                                  bool alongPlanes)
    {
        Shape[] a = [.. arguments], t = [.. tools];
        // No face on a periodic surface, no seam: nothing to look at (a box, a plate of planes), at no cost but a look at
        // each face's surface
        if (!a.Concat(t).Any(static s => HasPeriodicFace(s)))
        {
            return null;
        }
        ShapeHistory? history = null;

        // First the spheres whose seam is near the other side and whose poles lie on it: turned, poles and seam both away from
        // it (decision 2820's turning). A plane through a sphere's axis has its poles; turned only about the axis, the seam
        // moves and the poles stay, and the plane's crossing at them, its tolerance grown, kept a wedge (decision 3348's
        // sphere split by a B-spline square)
        if (!alongPlanes)
        {
            var reshape = new ReShape();
            var chosen = new List<Direction3D>();
            double tolerance = Tolerances.Linear;
            foreach (Shape shape in a.Concat(t))
            {
                tolerance = Math.Max(tolerance, Validity.LargestTolerance(shape));
            }
            bool any = false;
            foreach ((Shape[] side, Shape[] other) in new[] { (a, t), (t, a) })
            {
                Others? others = null;
                foreach (Shape input in side)
                {
                    foreach (Face face in PeriodicFaces(input, true))
                    {
                        Cancellation.ThrowIfRequested();
                        if (Tool.Surface(face, out _) is not SphericalSurface || reshape.IsRecorded(face) || Seams(face, true, out _) is not { Count: > 0 } seams)
                        {
                            continue;
                        }
                        others ??= new Others(other, fuzzyValue);
                        // A sphere's seam near the other side only at its poles counts: its poles on it are what is turned
                        if (seams.Any(seam => others.Near(Sampled(seam), Tool.Tolerance(seam), alongAStretch: false))
                            && TurnedSpheres.TurnPoles(face, other, tolerance + fuzzyValue, reshape, chosen))
                        {
                            any = true;
                        }
                    }
                }
            }
            if (any)
            {
                if (Applied(a, reshape) is not { } na || Applied(t, reshape) is not { } nt)
                {
                    return null;
                }
                (a, t) = (na, nt);
                history = ShapeHistory.FromEngine(reshape.History());
            }
        }

        foreach (bool inU in (ReadOnlySpan<bool>)[true, false])
        {
            var reshape = new ReShape();
            var images = new List<(Shape Old, Shape New)>();
            bool any = false;
            foreach ((Shape[] side, Shape[] other) in new[] { (a, t), (t, a) })
            {
                Others? others = null;
                foreach (Shape input in side)
                {
                    foreach (Face face in PeriodicFaces(input, inU))
                    {
                        Cancellation.ThrowIfRequested();
                        s_looking?.Invoke(face);
                        // Along planes, a sphere is left to the turning made again (decision 2820): turned about its axis
                        // alone, its poles stay where they were, and a cap of a sphere cut by a plane through them came
                        // out unorientable
                        if (reshape.IsRecorded(face) || (alongPlanes && Tool.Surface(face, out _) is SphericalSurface)
                            || Seams(face, inU, out double period) is not { Count: > 0 } seams)
                        {
                            continue;
                        }
                        others ??= new Others(other, fuzzyValue, alongPlanes);
                        if (!seams.Any(seam => others.Near(Sampled(seam), Tool.Tolerance(seam))))
                        {
                            continue;
                        }
                        if (Remade(input, face, inU, period, seams, others, reshape, images))
                        {
                            any = true;
                        }
                    }
                }
            }
            if (!any)
            {
                continue;
            }
            if (Applied(a, reshape) is not { } na || Applied(t, reshape) is not { } nt)
            {
                return null;
            }
            (a, t) = (na, nt);
            // The new seams, and the vertices made where they cross the face's edges, are the old seams and their vertices
            // moved, not features the operation made (review 3's F2: Select.New listed the moved seam)
            var moved = new History(reshape.History());
            foreach ((Shape old, Shape image) in images)
            {
                moved.AddModified(old, image);
            }
            ShapeHistory made = ShapeHistory.FromEngine(moved);
            history = history is null ? made : history.Then(made);
        }
        return history is null ? null : (a, t, history);
    }

    // The shapes with the replacements, each changed one valid and, a solid, of the same volume; null if one isn't
    private static Shape[]? Applied(Shape[] shapes, ReShape reshape)
    {
        var after = new Shape[shapes.Length];
        for (int i = 0; i < shapes.Length; i++)
        {
            Shape before = shapes[i];
            after[i] = reshape.Apply(before);
            if (after[i].IsSame(before))
            {
                continue;
            }
            if (after[i].IsDefault || Validity.Problem(after[i], "The input with its seams moved") is not null)
            {
                return null;
            }
            if (new Explorer(before, ShapeKind.Solid).More())
            {
                double v0 = BooleanVolumes.VolumeOf(before), v1 = BooleanVolumes.VolumeOf(after[i]);
                if (!(Math.Abs(v1 - v0) <= Same * Math.Max(Math.Abs(v0), Math.Abs(v1))))
                {
                    return null;
                }
            }
        }
        return after;
    }

    // The input's faces on a surface periodic that way, each once, forward
    internal static bool HasSeams(Shape input) => HasPeriodicFace(input);

    private static bool HasPeriodicFace(Shape input)
    {
        for (var faces = new Explorer(input, ShapeKind.Face); faces.More(); faces.Next())
        {
            if (Tool.Surface(ShapeCasts.Face(faces.Current()), out _) is { } surface && (surface.IsUPeriodic || surface.IsVPeriodic))
            {
                return true;
            }
        }
        return false;
    }

    private static IEnumerable<Face> PeriodicFaces(Shape input, bool inU)
    {
        HashSet<Shape>? seen = null;
        for (var faces = new Explorer(input, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face face = ShapeCasts.Face(faces.Current().Oriented(Orientation.Forward));
            if (Tool.Surface(face, out _) is { } surface && (inU ? surface.IsUPeriodic : surface.IsVPeriodic)
                && (seen ??= new HashSet<Shape>(ShapeHasher.Instance)).Add(face))
            {
                yield return face;
            }
        }
    }

    // The coordinate along the seam's way (u for a seam along u) of a point of the parameters, and the other
    private static double Along(in Point2D p, bool inU) => inU ? p.X : p.Y;

    private static double Across(in Point2D p, bool inU) => inU ? p.Y : p.X;

    // The face's seams that way: edges used twice in it, closed on it, their two curves an iso-line a period apart
    private static List<Edge> Seams(Face face, bool inU, out double period)
    {
        Surface surface = Tool.Surface(face, out _)!;
        period = inU ? surface.UPeriod : surface.VPeriod;
        var seams = new List<Edge>();
        var times = new Dictionary<Shape, int>(ShapeHasher.Instance);
        for (var all = new Explorer(face, ShapeKind.Edge); all.More(); all.Next())
        {
            times[all.Current()] = times.GetValueOrDefault(all.Current()) + 1;
        }
        foreach ((Shape shape, int count) in times)
        {
            Edge edge = ShapeCasts.Edge(shape.Oriented(Orientation.Forward));
            if (count != 2 || Tool.Degenerated(edge) || !Tool.IsClosed(edge, face) || !IsSeam(edge, face, inU, period))
            {
                continue;
            }
            seams.Add(edge);
        }
        return seams;
    }

    private static bool IsSeam(Edge edge, Face face, bool inU, double period)
    {
        Curve2D? forward = Tool.CurveOnSurface(edge, face, out double first, out double last);
        Curve2D? reversed = Tool.CurveOnSurface(ShapeCasts.Edge(edge.Reversed()), face, out _, out _);
        if (forward is null || reversed is null)
        {
            return false;
        }
        double near = 1e-9 * Math.Max(1, period);
        Point2D f0 = forward.Value(first), f1 = forward.Value(last), r = reversed.Value(0.5 * (first + last)), m = forward.Value(0.5 * (first + last));
        return Math.Abs(Math.Abs(Along(m, inU) - Along(r, inU)) - period) <= near && Math.Abs(Across(m, inU) - Across(r, inU)) <= near
               && Math.Abs(Along(f0, inU) - Along(f1, inU)) <= near && Math.Abs(Along(m, inU) - Along(f0, inU)) <= near;
    }

    // Points along an edge's curve, with its unit tangents
    private static List<(Point3D Point, Vector3D Tangent)> Sampled(Edge edge)
    {
        var samples = new List<(Point3D, Vector3D)>();
        if (Tool.Curve(edge, out double first, out double last) is not { } curve)
        {
            return samples;
        }
        for (int i = 0; i <= Samples; i++)
        {
            curve.D1(first + (last - first) * i / Samples, out Point3D p, out Vector3D d);
            samples.Add((p, d.Magnitude > 0 ? d / d.Magnitude : d));
        }
        return samples;
    }

    // Points along an iso-line of the surface, from one parameter across to another, with its unit tangents
    private static List<(Point3D Point, Vector3D Tangent)> Sampled(Curve3D curve, double from, double to)
    {
        var samples = new List<(Point3D, Vector3D)>();
        for (int i = 0; i <= Samples; i++)
        {
            curve.D1(from + (to - from) * i / Samples, out Point3D p, out Vector3D d);
            samples.Add((p, d.Magnitude > 0 ? d / d.Magnitude : d));
        }
        return samples;
    }

    // The other side's faces, for how near a seam runs along one: a plane (or a surface flat within its tolerance) by its
    // plane, unbounded; any other by projecting on its surface, inside the face
    private sealed partial class Others
    {
        private readonly List<(Face Face, BoundingBox Box, bool IsPlane, Point3D Origin, Vector3D Normal, double Tolerance)> _faces = [];
        private readonly IntersectionContext _context = new();
        private readonly double _fuzzy;
        private readonly bool _alongPlanes;

        public Others(IReadOnlyList<Shape> shapes, double fuzzy, bool alongPlanes = false)
        {
            _fuzzy = fuzzy;
            _alongPlanes = alongPlanes;
            var seen = new HashSet<Shape>(ShapeHasher.Instance);
            foreach (Shape shape in shapes)
            {
                for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
                {
                    Face face = ShapeCasts.Face(faces.Current());
                    if (!seen.Add(face) || Tool.Surface(face, out _) is null)
                    {
                        continue;
                    }
                    BoundingBox box = faces.Current().BoundsOrThrow(optimal: false);
                    if (box.IsEmpty)
                    {
                        continue;
                    }
                    double tolerance = Tool.Tolerance(face);
                    (bool plane, Point3D origin, Vector3D normal) = PlaneOf(face, tolerance);
                    _faces.Add((face, box, plane, origin, normal, tolerance));
                }
            }
        }

        public double LargestTolerance => _faces.Count == 0 ? 0 : _faces.Max(static f => f.Tolerance);

        private static (bool, Point3D, Vector3D) PlaneOf(Face face, double tolerance)
        {
            var surface = new FaceSurfaceAdaptor(face, false);
            SurfaceKind kind = surface.GetType();
            Point3D origin;
            Vector3D du, dv;
            if (kind == SurfaceKind.Plane)
            {
                surface.D1(0, 0, out origin, out du, out dv);
            }
            else if (kind is SurfaceKind.BSplineSurface or SurfaceKind.BezierSurface or SurfaceKind.SurfaceOfExtrusion
                         or SurfaceKind.SurfaceOfRevolution or SurfaceKind.OffsetSurface
                     && Tool.Surface(face) is { } placed && new IsPlanarSurface(placed, Math.Max(tolerance, Tolerances.Linear)) is { IsPlanar: true } flat)
            {
                Plane3D plane = flat.Plan();
                origin = plane.Origin;
                du = new Vector3D(plane.CoordinateSystem.XDirection);
                dv = new Vector3D(plane.CoordinateSystem.YDirection);
            }
            else
            {
                return (false, default, default);
            }
            Vector3D normal = du.Cross(dv);
            return normal.Magnitude > 1e-12 ? (true, origin, normal / normal.Magnitude) : (false, default, default);
        }

        // How far a point is from a face, and whether a curve through it along the tangent crosses the face there
        private double Distance(int index, in Point3D point, in Vector3D tangent, out bool transverse)
        {
            var f = _faces[index];
            if (f.IsPlane)
            {
                transverse = Math.Abs(f.Normal.Dot(tangent)) >= Transverse;
                return Math.Abs(f.Normal.Dot(new Vector3D(f.Origin, point)));
            }
            transverse = true;
            var projector = _context.ProjPS(f.Face);
            projector.Perform(point);
            if (!projector.IsDone || projector.NbPoints() == 0)
            {
                return double.PositiveInfinity;
            }
            projector.LowerDistanceParameters(out double u, out double v);
            if (!_context.IsPointInOnFace(f.Face, new Point2D(u, v)) || Tool.Surface(f.Face) is not { } surface)
            {
                return double.PositiveInfinity;
            }
            surface.D1(u, v, out _, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv);
            transverse = normal.Magnitude > 0 && Math.Abs(normal.Dot(tangent)) >= Transverse * normal.Magnitude;
            return projector.LowerDistance();
        }

        // How far a point is outside a box, 0 inside it
        private static double Outside(in BoundingBox box, in Point3D point)
        {
            double dx = Math.Max(0, Math.Max(box.Minimum.X - point.X, point.X - box.Maximum.X));
            double dy = Math.Max(0, Math.Max(box.Minimum.Y - point.Y, point.Y - box.Maximum.Y));
            double dz = Math.Max(0, Math.Max(box.Minimum.Z - point.Z, point.Z - box.Maximum.Z));
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }

        /// <summary>The band about a face of these for a seam of the tolerance given.</summary>
        public double BandOf(double tolerance) => Band * Math.Max(tolerance + LargestTolerance + _fuzzy, Tolerances.Linear);

        /// <summary>
        /// Whether a curve, by its samples, runs near a face of these: a sample within the band of it where the curve doesn't
        /// cross it, and not every sample on it within tolerance (a seam lying in the face is cut along itself, rightly).
        /// </summary>
        public bool Near(List<(Point3D Point, Vector3D Tangent)> samples, double tolerance, bool alongAStretch = true)
        {
            if (samples.Count == 0)
            {
                return false;
            }
            BoundingBox reach = BoundingBox.Of([.. samples.Select(static s => s.Point)]);
            double size = reach.Minimum.DistanceTo(reach.Maximum);
            for (int i = 0; i < _faces.Count; i++)
            {
                double on = tolerance + _faces[i].Tolerance + _fuzzy, band = Math.Max(Band * Math.Max(on, Tolerances.Linear), Relative * size);
                BoundingBox box = _faces[i].Box.Enlarged(band);
                if (!reach.Enlarged(band).Intersects(_faces[i].Box))
                {
                    continue;
                }
                if (_alongPlanes && !_faces[i].IsPlane)
                {
                    continue;
                }
                bool close = false, all = true, last = false;
                foreach ((Point3D point, Vector3D tangent) in samples)
                {
                    if ((_alongPlanes || !_faces[i].IsPlane) && !box.Contains(point))
                    {
                        // Past a plane face's box a sample isn't near it, but may still lie in its plane
                        all &= _faces[i].IsPlane && Distance(i, point, tangent, out _) <= on;
                        last = false;
                        continue;
                    }
                    double d = Distance(i, point, tangent, out bool transverse);
                    all &= d <= on;
                    bool here = d <= band && !transverse;
                    // Two samples in a row: a seam that touches a face at a point (a ball in a box, at its poles; a
                    // cylinder's seam on the side of an equal one crossing it, decision 2257) has no sliver along it
                    close |= here && (last || !alongAStretch);
                    last = here;
                }
                if (close && !all)
                {
                    return true;
                }
            }
            return false;
        }

        /// <summary>How far a curve, by its samples, keeps from these faces where it doesn't cross them; infinity for nothing near.</summary>
        public double Clearance(List<(Point3D Point, Vector3D Tangent)> samples)
        {
            double nearest = double.PositiveInfinity;
            foreach ((Point3D point, Vector3D tangent) in samples)
            {
                for (int i = 0; i < _faces.Count; i++)
                {
                    if (!_faces[i].IsPlane && Outside(_faces[i].Box, point) >= nearest)
                    {
                        continue;
                    }
                    double d = Distance(i, point, tangent, out bool transverse);
                    if (!transverse)
                    {
                        nearest = Math.Min(nearest, d);
                    }
                }
            }
            return nearest;
        }
    }

    // Whether an edge's curves can all run over a range of the length given from anywhere: its curve in space periodic with
    // that period, and each curve on a face periodic so or a line
    private static bool Wraps(Edge edge, double length)
    {
        double near = 1e-9 * Math.Max(1, length);
        foreach (CurveRepresentation representation in ((BrepTEdge)edge.TShape()!).Curves())
        {
            if (representation.IsCurve3D)
            {
                if (representation.Curve3D() is { } curve && !(curve.IsPeriodic && Math.Abs(curve.Period - length) <= near))
                {
                    return false;
                }
            }
            else if (representation.IsCurveOnSurface())
            {
                if (!Periodic(representation.PCurve()) || (representation.IsCurveOnClosedSurface && !Periodic(representation.PCurve2())))
                {
                    return false;
                }
            }
            else if (!representation.IsRegularity())
            {
                return false;
            }
        }
        return true;

        bool Periodic(Curve2D? curve) => curve is LineCurve2D || curve is { IsPeriodic: true } && Math.Abs(curve.Period - length) <= near;
    }

    // The surface with its parameters that way starting at c, and what its parameters add to the old ones: a cylinder, cone,
    // sphere, torus or surface of revolution turned about its axis by c along u (its points at u + c now at u); a periodic
    // B-spline's origin moved to c (a knot inserted there), its parameters the same; a surface of revolution's periodic
    // B-spline profile's origin moved to c along v. Null for any other (a torus along v, whose v starts at its outer equator)
    private static (Surface Surface, double Offset)? Reseated(Surface surface, bool inU, double c, double period)
    {
        double tolerance = 1e-9 * Math.Max(1, period);
        if (inU && surface is ElementarySurface or RevolutionSurface)
        {
            Axis3D axis = surface is ElementarySurface elementary ? elementary.Axis : ((RevolutionSurface)surface).Axis;
            foreach (double angle in (ReadOnlySpan<double>)[c, -c])
            {
                var turned = (Surface)surface.Copy();
                turned.Rotate(axis, angle);
                if (Same(turned, surface, -c))
                {
                    return (turned, -c);
                }
            }
            return null;
        }
        if (surface is BSplineSurface spline && (inU ? spline.IsUPeriodic : spline.IsVPeriodic))
        {
            var moved = (BSplineSurface)spline.Copy();
            if (inU)
            {
                moved.InsertUKnot(c, 1, tolerance);
                moved.LocateU(c, tolerance, out int i1, out int i2);
                moved.SetUOrigin(Math.Abs(moved.UKnot(i1) - c) <= Math.Abs(moved.UKnot(i2) - c) ? i1 : i2);
            }
            else
            {
                moved.InsertVKnot(c, 1, tolerance);
                moved.LocateV(c, tolerance, out int i1, out int i2);
                moved.SetVOrigin(Math.Abs(moved.VKnot(i1) - c) <= Math.Abs(moved.VKnot(i2) - c) ? i1 : i2);
            }
            return Same(moved, surface, 0) ? (moved, 0) : null;
        }
        if (!inU && surface is ToroidalSurface torus && torus.CoordinateSystem.IsRightHanded)
        {
            // A torus's v starts at its outer equator whatever its frame: the same surface as its profile circle, turned in its
            // plane by c, revolved about its axis, its v the torus's less c
            CoordinateSystem frame = torus.CoordinateSystem;
            Vector3D x = new(frame.XDirection.X, frame.XDirection.Y, frame.XDirection.Z), z = new(frame.ZDirection.X, frame.ZDirection.Y, frame.ZDirection.Z);
            Point3D centre = frame.Origin.Translated(x * torus.MajorRadius);
            Vector3D start = x * Math.Cos(c) + z * Math.Sin(c);
            var circle = new CircleCurve3D(new Frame3D(centre, new Direction3D(-frame.YDirection.X, -frame.YDirection.Y, -frame.YDirection.Z),
                                                        new Direction3D(start.X, start.Y, start.Z)), torus.MinorRadius);
            var made = new RevolutionSurface(circle, new Axis3D(frame.Origin, frame.ZDirection));
            return Same(made, surface, -c) ? (made, -c) : null;
        }
        if (!inU && surface is RevolutionSurface revolution
            && (revolution.BasisCurve is TrimmedCurve3D trimmed ? trimmed.BasisCurve : revolution.BasisCurve) is BSplineCurve3D { IsPeriodic: true } profile)
        {
            var moved = (BSplineCurve3D)profile.Copy();
            moved.SetOrigin(c, tolerance);
            var made = new RevolutionSurface(moved, revolution.Axis);
            return Same(made, surface, 0) ? (made, 0) : null;
        }
        return null;

        // Whether the new surface's points are the old one's, its parameters that way moved by the offset, and its first
        // period starting at the new seam
        bool Same(Surface made, Surface old, double offset)
        {
            made.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
            double first = inU ? u1 : v1;
            if (Math.Abs(first - (c + offset)) > tolerance && Math.Abs(first - (c + offset) + period) > tolerance && Math.Abs(first - (c + offset) - period) > tolerance)
            {
                return false;
            }
            old.ParameterBounds(out double ou1, out double ou2, out double ov1, out double ov2);
            double size = 0;
            for (int i = 0; i <= 4; i++)
            {
                for (int j = 0; j <= 4; j++)
                {
                    double u = ou1 + (ou2 - ou1) * i / 4, v = Math.Clamp(ov1, -1e6, 1e6) + (Math.Clamp(ov2, -1e6, 1e6) - Math.Clamp(ov1, -1e6, 1e6)) * j / 4;
                    Point3D was = old.Value(u, v);
                    Point3D now = inU ? made.Value(u + offset, v) : made.Value(u, v + offset);
                    size = Math.Max(size, Math.Abs(was.X) + Math.Abs(was.Y) + Math.Abs(was.Z));
                    if (was.DistanceTo(now) > 1e-9 * Math.Max(1, size))
                    {
                        return false;
                    }
                }
            }
            return true;
        }
    }

    // Whether another face of the input on the same surface has the edge: an edge closed on the surface used once in the face
    // (a torus's outer equator, its lower half kept) is the face's alone, and its curve on the face is the use's, unless another
    // face on the surface has it, which its curves on the surface serve as well
    private static bool SharedOnSurface(Shape input, Face face, Edge edge, Surface surface, in Placement location)
    {
        for (var faces = new Explorer(input, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face other = ShapeCasts.Face(faces.Current());
            if (other.IsSame(face) || !ReferenceEquals(Tool.Surface(other, out Placement at), surface) || !at.IsEqual(location))
            {
                continue;
            }
            for (var edges = new Explorer(other, ShapeKind.Edge); edges.More(); edges.Next())
            {
                if (edges.Current().IsSame(edge))
                {
                    return true;
                }
            }
        }
        return false;
    }

    // An edge's use on a face, where it starts or ends
    private static Point2D End(Edge use, Face face, bool start)
    {
        Curve2D curve = Tool.CurveOnSurface(use, face, out double first, out double last)!;
        bool forward = use.Orientation != Orientation.Reversed;
        return curve.Value(start == forward ? first : last);
    }

    // The face remade with its seam along the iso-line chosen, the replacements recorded; false if it needn't or couldn't be
    private static bool Remade(Shape input, Face face, bool inU, double period, List<Edge> seams, Others others, ReShape reshape,
                               List<(Shape Old, Shape New)> images, int way = AwayFromFaces)
    {
        if (Tool.Surface(face, out Placement location) is not { } surface || Tool.Surface(face) is not { } placed)
        {
            return false;
        }
        double tolerance = Tool.Tolerance(face);

        // The face's uses other than its seams: each edge used once, not closed on the face, or twice, closed the other way
        var uses = new List<Edge>();
        for (var wires = new Explorer(face, ShapeKind.Wire); wires.More(); wires.Next())
        {
            for (var edges = new Iterator(wires.Current()); edges.More(); edges.Next())
            {
                Edge use = ShapeCasts.Edge(edges.Value());
                if (seams.Any(s => s.IsSame(use)))
                {
                    continue;
                }
                if (use.Orientation is not (Orientation.Forward or Orientation.Reversed) || uses.Any(u => u.IsSame(use) && u.Orientation == use.Orientation))
                {
                    return false;
                }
                uses.Add(use);
            }
        }
        var edgesOf = new List<(Edge Edge, bool Closed, bool Degenerate, Edge Use)>();
        foreach (Edge use in uses)
        {
            Edge edge = ShapeCasts.Edge(use.Oriented(Orientation.Forward));
            if (edgesOf.Any(e => e.Edge.IsSame(edge)))
            {
                continue;
            }
            int count = uses.Count(u => u.IsSame(edge));
            bool degenerate = Tool.Degenerated(edge);
            bool closed = Tool.IsClosed(edge, face);
            if (degenerate ? count != 1 : count == 2 ? !closed || !(inU ? surface.IsVPeriodic : surface.IsUPeriodic) || !IsSeam(edge, face, !inU, inU ? surface.VPeriod : surface.UPeriod)
                                                   : count != 1 || (closed && SharedOnSurface(input, face, edge, surface, location)))
            {
                return false;
            }
            if (!degenerate && !Tool.SameParameter(edge))
            {
                return false;
            }
            // A closed edge used once has its curve on the face by its use
            edgesOf.Add((edge, count == 2, degenerate, count == 2 ? edge : use));
        }

        // Where the seam is, and where it can't go: the face's vertices and where its edges turn back along the seam's way
        double seamAt = Along(Tool.CurveOnSurface(seams[0], face, out double s0, out _)!.Value(s0), inU);
        double Wrapped(double a) => a - seamAt - period * Math.Floor((a - seamAt) / period);
        var marks = new List<double> { 0 };
        double acrossLow = double.PositiveInfinity, acrossHigh = double.NegativeInfinity;
        foreach (Edge seam in seams)
        {
            Curve2D seamCurve = Tool.CurveOnSurface(seam, face, out double f, out double l)!;
            foreach (double t in (ReadOnlySpan<double>)[f, l])
            {
                acrossLow = Math.Min(acrossLow, Across(seamCurve.Value(t), inU));
                acrossHigh = Math.Max(acrossHigh, Across(seamCurve.Value(t), inU));
            }
        }
        foreach ((Edge edge, bool closed, bool degenerate, Edge onFace) in edgesOf)
        {
            if (degenerate)
            {
                continue;
            }
            Curve2D curve = Tool.CurveOnSurface(onFace, face, out double f, out double l)!;
            double previous = double.NaN, slope = 0;
            for (int i = 0; i <= EdgeSamples; i++)
            {
                Point2D p = curve.Value(f + (l - f) * i / EdgeSamples);
                acrossLow = Math.Min(acrossLow, Across(p, inU));
                acrossHigh = Math.Max(acrossHigh, Across(p, inU));
                double a = Along(p, inU);
                if (i == 0 || i == EdgeSamples)
                {
                    marks.Add(Wrapped(a));
                }
                if (!double.IsNaN(previous))
                {
                    double step = a - previous;
                    if (slope != 0 && step != 0 && Math.Sign(step) != Math.Sign(slope))
                    {
                        marks.Add(Wrapped(previous));
                    }
                    if (step != 0)
                    {
                        slope = step;
                    }
                }
                previous = a;
            }
        }
        if (!(acrossHigh > acrossLow))
        {
            return false;
        }

        // The iso-lines tried: the middles of the widest runs between marks, then evenly round; the one keeping furthest from
        // the other side, the first of equals
        List<double> order = [.. marks.Order()];
        var runs = new List<(double Middle, double Width)>();
        for (int i = 0; i < order.Count; i++)
        {
            double from = order[i], to = i + 1 < order.Count ? order[i + 1] : order[0] + period;
            runs.Add((from + 0.5 * (to - from), to - from));
        }
        var tried = runs.OrderByDescending(static r => r.Width).Take(8).Select(static r => r.Middle).ToList();
        for (int k = 0; k < Grid; k++)
        {
            tried.Add(period * (k + 0.5) / Grid);
        }
        double clear = ClearOfMarks * period;
        if (way != AwayFromFaces)
        {
            // Asked for by a Boolean made again: wherever the old seam was, the other side's boundary at any angle to it kept
            // away from (decision 87401)
            double away = Farthest(Enumerable.Range(0, Grid).Select(k => period * (k + Uneven) / Grid)
                                        .Where(w => !order.Any(m => Math.Min(Math.Abs(m - w), period - Math.Abs(m - w)) < clear)), period, way,
                                   w => others.Distance(Sampled(inU ? placed.UIsoCurve(seamAt + w) : placed.VIsoCurve(seamAt + w), acrossLow, acrossHigh)));
            return !double.IsNaN(away)
                   && Rebuilt(input, face, inU, period, seamAt + away, seams, uses, edgesOf, surface, location, placed, tolerance, reshape, images, keepShared: true);
        }
        double best = -1, chosen = double.NaN;
        foreach (double offset in tried)
        {
            double w = offset - period * Math.Floor(offset / period);
            if (order.Any(m => Math.Min(Math.Abs(m - w), period - Math.Abs(m - w)) < clear))
            {
                continue;
            }
            Curve3D iso = inU ? placed.UIsoCurve(seamAt + w) : placed.VIsoCurve(seamAt + w);
            double score = others.Clearance(Sampled(iso, acrossLow, acrossHigh));
            if (score > best)
            {
                (best, chosen) = (score, seamAt + w);
            }
        }
        // Far from the other side, past the band of the face's own tolerance
        if (double.IsNaN(chosen) || !(best > others.BandOf(tolerance)))
        {
            return false;
        }
        return Rebuilt(input, face, inU, period, chosen, seams, uses, edgesOf, surface, location, placed, tolerance, reshape, images);
    }

    private static bool Rebuilt(Shape input, Face face, bool inU, double period, double c, List<Edge> seams, List<Edge> uses,
                                List<(Edge Edge, bool Closed, bool Degenerate, Edge Use)> edgesOf, Surface surface, Placement location, Surface placed,
                                double tolerance, ReShape reshape, List<(Shape Old, Shape New)> images, bool keepShared = false)
    {
        // The surface with its parameters starting at the new seam: turned about its axis, or a B-spline's origin moved there,
        // the new seam at cn in its parameters. Its parameters past its own first period trip the intersections of some
        // surfaces (a cone's domain from 2 to 2 + 2 pi lost a B-spline plane's section past 2 pi), so the domain is the surface's
        if (Reseated(surface, inU, c, period) is not { } reseated)
        {
            return false;
        }
        (Surface newSurface, double offset) = reseated;
        double cn = c + offset;
        var builder = new BrepBuilder();
        var copy = new Face();
        builder.MakeFace(ref copy, newSurface, location, tolerance);
        Surface newPlaced = Tool.Surface(copy)!;
        Vector2D Shift(double k) => inU ? new Vector2D(-k * period + offset, 0) : new Vector2D(0, -k * period + offset);

        // Each edge cut where its curve crosses the new seam, a whole number of periods from c; each piece's curves moved by
        // whole periods into the face's new domain, c to c + period
        var stops = new List<(double Across, Vertex Vertex)>();
        var pieces = new Dictionary<Shape, List<Edge>>(ShapeHasher.Instance);
        var replaced = new List<(Shape Old, Shape New)>();
        var wrapped = new List<Edge>();
        // Each closed edge's old vertex and the vertex that restarts it at the new seam; the new seam's pieces and their range
        // across (decision 3354)
        var restarts = new List<(Vertex Old, Vertex New)>();
        var madeSeams = new List<(Edge Seam, double From, double To)>();
        foreach ((Edge edge, bool closed, bool degenerate, Edge onFace) in edgesOf)
        {
            Curve2D first2d = Tool.CurveOnSurface(onFace, face, out double first, out double last)!;
            Curve2D? second2d = closed ? Tool.CurveOnSurface(ShapeCasts.Edge(edge.Reversed()), face, out _, out _) : null;
            double edgeTolerance = Tool.Tolerance(edge);
            if (degenerate)
            {
                // A pole: the same vertex, its curve on the face moved to start at the new seam
                Point2D p0 = first2d.Value(first), p1 = first2d.Value(last);
                if (Math.Abs(Across(p0, inU) - Across(p1, inU)) > 1e-9 * Math.Max(1, period)
                    || Math.Abs(Math.Abs(Along(p1, inU) - Along(p0, inU)) - period) > 1e-9 * Math.Max(1, period))
                {
                    return false;
                }
                double low = Math.Min(Along(p0, inU), Along(p1, inU));
                Vector2D by = inU ? new Vector2D(cn - low, 0) : new Vector2D(0, cn - low);
                Edge pole = ShapeCasts.Edge(edge.EmptyCopied());
                for (var ends = new Iterator(edge); ends.More(); ends.Next())
                {
                    builder.Add(pole, ends.Value());
                }
                builder.UpdateEdge(pole, (Curve2D)first2d.Translated(by), copy, edgeTolerance);
                builder.Range(pole, copy, first, last);
                builder.Degenerated(pole, true);
                pieces[edge] = [pole];
                replaced.Add((edge, pole));
                Exploration.Vertices(edge, out Vertex poleVertex, out _);
                stops.Add((Across(p0, inU), poleVertex));
                continue;
            }

            double G(double t) => (Along(first2d.Value(t), inU) - c) / period;
            double g0 = G(first), g1 = G(last);
            foreach (double g in (ReadOnlySpan<double>)[g0, g1])
            {
                double fraction = g - Math.Floor(g);
                if (fraction < 1e-9 || fraction > 1 - 1e-9)
                {
                    return false; // an end on the new seam, which the choice keeps clear of
                }
            }
            var at = new List<double>();
            double tPrevious = first, gPrevious = g0;
            for (int i = 1; i <= EdgeSamples; i++)
            {
                double tNext = first + (last - first) * i / EdgeSamples, gNext = G(tNext);
                int from = (int)Math.Floor(Math.Min(gPrevious, gNext)), to = (int)Math.Floor(Math.Max(gPrevious, gNext));
                for (int m = from + 1; m <= to; m++)
                {
                    double ta = tPrevious, tb = tNext;
                    double sa = gPrevious - m;
                    for (int j = 0; j < 100 && tb - ta > 1e-15 * Math.Max(1, Math.Abs(tb)); j++)
                    {
                        double tm = 0.5 * (ta + tb), sm = G(tm) - m;
                        if (Math.Sign(sm) == Math.Sign(sa))
                        {
                            (ta, sa) = (tm, sm);
                        }
                        else
                        {
                            tb = tm;
                        }
                    }
                    at.Add(0.5 * (ta + tb));
                }
                (tPrevious, gPrevious) = (tNext, gNext);
            }
            at.Sort();
            Curve3D? curve3d = Tool.Curve(edge, out _, out _);
            if (curve3d is null && at.Count > 0)
            {
                return false;
            }

            Exploration.Vertices(edge, out Vertex start, out Vertex end);
            // A vertex another face's seam ends at stays, the edge in two there (decision 87401)
            if (at.Count == 1 && start.IsSame(end) && Wraps(edge, last - first) && !(keepShared && UsedElsewhere(input, start, edge, seams)))
            {
                // A closed edge the seam crosses once, its curves periodic: one edge again, from the new seam round to it, and its
                // old vertex, where the old seam met it, gone with the seam (a vertex a few tolerances from the other side, left
                // there, is grown onto it as the seam was)
                double from = at[0], to = at[0] + (last - first);
                Point3D p = curve3d!.Value(from);
                Point3D onSurface = placed.Value(first2d.Value(from).X, first2d.Value(from).Y);
                var vertex = new Vertex();
                builder.MakeVertex(ref vertex, p, Math.Max(edgeTolerance, 1.01 * p.DistanceTo(onSurface)));
                restarts.Add((start, vertex));
                double k = Math.Floor(G(0.5 * (from + to)));
                Edge whole = ShapeCasts.Edge(edge.EmptyCopied());
                builder.Add(whole, vertex.Oriented(Orientation.Forward));
                builder.Add(whole, vertex.Oriented(Orientation.Reversed));
                builder.Range(whole, from, to);
                if (second2d is null)
                {
                    builder.UpdateEdge(whole, (Curve2D)first2d.Translated(Shift(k)), copy, edgeTolerance);
                }
                else
                {
                    builder.UpdateEdge(whole, (Curve2D)first2d.Translated(Shift(k)), (Curve2D)second2d.Translated(Shift(k)), copy, edgeTolerance);
                }
                builder.Range(whole, copy, from, to);
                stops.Add((Across(first2d.Value(from), inU), vertex));
                if (second2d is not null)
                {
                    stops.Add((Across(second2d.Value(from), inU), vertex));
                }
                pieces[edge] = [whole];
                replaced.Add((edge, whole));
                wrapped.Add(edge);
                continue;
            }
            var list = new List<Edge>();
            Vertex fromVertex = start;
            double tFrom = first;
            for (int i = 0; i <= at.Count; i++)
            {
                double tTo = i < at.Count ? at[i] : last;
                Vertex toVertex;
                if (i < at.Count)
                {
                    Point3D p = curve3d!.Value(tTo);
                    Point3D onSurface = placed.Value(first2d.Value(tTo).X, first2d.Value(tTo).Y);
                    toVertex = new Vertex();
                    builder.MakeVertex(ref toVertex, p, Math.Max(edgeTolerance, 1.01 * p.DistanceTo(onSurface)));
                }
                else
                {
                    toVertex = end;
                }
                double k = Math.Floor(G(0.5 * (tFrom + tTo)));
                Edge piece = ShapeCasts.Edge(edge.EmptyCopied());
                builder.Add(piece, fromVertex.Oriented(Orientation.Forward));
                builder.Add(piece, toVertex.Oriented(Orientation.Reversed));
                builder.Range(piece, tFrom, tTo);
                if (second2d is null)
                {
                    builder.UpdateEdge(piece, (Curve2D)first2d.Translated(Shift(k)), copy, edgeTolerance);
                }
                else
                {
                    builder.UpdateEdge(piece, (Curve2D)first2d.Translated(Shift(k)), (Curve2D)second2d.Translated(Shift(k)), copy, edgeTolerance);
                }
                builder.Range(piece, copy, tFrom, tTo);
                list.Add(piece);
                if (i < at.Count)
                {
                    // Where the seam meets it: on each of its curves, which differ the other way by a period where it's closed
                    stops.Add((Across(first2d.Value(tTo), inU), toVertex));
                    if (second2d is not null)
                    {
                        stops.Add((Across(second2d.Value(tTo), inU), toVertex));
                    }
                }
                (fromVertex, tFrom) = (toVertex, tTo);
            }
            pieces[edge] = list;
            if (list.Count == 1)
            {
                replaced.Add((edge, list[0]));
            }
            else
            {
                var wire = new Wire();
                builder.MakeWire(ref wire);
                foreach (Edge piece in list)
                {
                    builder.Add(wire, piece);
                }
                replaced.Add((edge, wire));
            }
        }

        // The new seam's pieces between where edges meet it and the poles, where they lie inside the face
        stops.Sort(static (x, y) => x.Across.CompareTo(y.Across));
        Curve3D iso = inU ? newPlaced.UIsoCurve(cn) : newPlaced.VIsoCurve(cn);
        // The iso-line's parameter is the other one's, as the curves on the face say
        foreach (double b in (ReadOnlySpan<double>)[0.25, 0.5, 0.75])
        {
            double across = stops.Count > 1 ? stops[0].Across + b * (stops[^1].Across - stops[0].Across) : b;
            Point3D on = inU ? placed.Value(c, across) : placed.Value(across, c);
            if (on.DistanceTo(iso.Value(across)) > Math.Max(tolerance, Tolerances.Linear))
            {
                return false;
            }
        }
        var used = new List<(Edge Use, Point2D Start, Point2D End)>();
        foreach (Edge use in uses)
        {
            Edge edge = ShapeCasts.Edge(use.Oriented(Orientation.Forward));
            IEnumerable<Edge> inOrder = use.Orientation == Orientation.Reversed ? Enumerable.Reverse(pieces[edge]) : pieces[edge];
            foreach (Edge piece in inOrder)
            {
                Edge pieceUse = ShapeCasts.Edge(piece.Oriented(use.Orientation));
                used.Add((pieceUse, End(pieceUse, copy, true), End(pieceUse, copy, false)));
            }
        }
        var context = new IntersectionContext();
        double classify = Math.Max(tolerance, Tolerances.Linear);
        Point2D At(double along, double across) => inU ? new Point2D(along, across) : new Point2D(across, along);
        LineCurve2D Line(double along) => inU ? new LineCurve2D(new Point2D(along, 0), new Direction2D(0, 1)) : new LineCurve2D(new Point2D(0, along), new Direction2D(1, 0));
        int made = 0;
        for (int i = 1; i < stops.Count; i++)
        {
            double ba = stops[i - 1].Across, bb = stops[i].Across;
            if (bb - ba < 1e-9 * Math.Max(1, Math.Abs(bb)))
            {
                if (!stops[i - 1].Vertex.IsSame(stops[i].Vertex))
                {
                    return false; // two crossings in one place
                }
                continue;
            }
            double middle = 0.5 * (ba + bb);
            Point3D mid = inU ? placed.Value(c, middle) : placed.Value(middle, c);
            if (!context.IsValidPointForFace(mid, face, classify))
            {
                continue;
            }
            var seam = new Edge();
            builder.MakeEdge(ref seam, iso, tolerance);
            builder.Add(seam, stops[i - 1].Vertex.Oriented(Orientation.Forward));
            builder.Add(seam, stops[i].Vertex.Oriented(Orientation.Reversed));
            // The face lies left of its boundary in its parameters, between c and c + period: along u, the seam's forward use is
            // its right side, at c + period, going up; along v, its lower side, at c, going along u
            if (inU)
            {
                builder.UpdateEdge(seam, Line(cn + period), Line(cn), copy, tolerance);
            }
            else
            {
                builder.UpdateEdge(seam, Line(cn), Line(cn + period), copy, tolerance);
            }
            builder.Range(seam, ba, bb);
            double forwardAt = inU ? cn + period : cn, backAt = inU ? cn : cn + period;
            used.Add((seam, At(forwardAt, ba), At(forwardAt, bb)));
            used.Add((ShapeCasts.Edge(seam.Reversed()), At(backAt, bb), At(backAt, ba)));
            madeSeams.Add((seam, ba, bb));
            made++;
        }
        if (made == 0)
        {
            return false;
        }

        // The wires, each use followed by the one that starts where it ends, on the face and at the same vertex
        double gap = 1e-6 * period;
        var pending = used.ToList();
        while (pending.Count > 0)
        {
            var wire = new Wire();
            builder.MakeWire(ref wire);
            var current = pending[0];
            pending.RemoveAt(0);
            Vertex origin = Exploration.FirstVertex(current.Use, true);
            Point2D begin = current.Start;
            builder.Add(wire, current.Use);
            while (true)
            {
                Vertex lastVertex = Exploration.LastVertex(current.Use, true);
                if (lastVertex.IsSame(origin) && current.End.DistanceTo(begin) < gap)
                {
                    break;
                }
                int next = -1;
                double nearest = gap;
                for (int i = 0; i < pending.Count; i++)
                {
                    double d = pending[i].Start.DistanceTo(current.End);
                    if (d < nearest && Exploration.FirstVertex(pending[i].Use, true).IsSame(lastVertex))
                    {
                        (next, nearest) = (i, d);
                    }
                }
                if (next < 0)
                {
                    return false;
                }
                current = pending[next];
                pending.RemoveAt(next);
                builder.Add(wire, current.Use);
            }
            wire.Closed(true);
            builder.Add(copy, wire);
        }

        foreach ((Shape old, Shape newShape) in replaced)
        {
            reshape.Replace(old, newShape);
        }
        reshape.Replace(face, copy);

        // The old seams are gone from the solid, which their history says, and their vertices and those of the closed edges
        // made again round from the new seam, where no other edge of the input has them
        var kept = new HashSet<Shape>(ShapeHasher.Instance);
        for (var ends = new Explorer(copy, ShapeKind.Vertex); ends.More(); ends.Next())
        {
            kept.Add(ends.Current());
        }
        var dropped = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Edge edge in seams.Concat(wrapped))
        {
            for (var ends = new Explorer(edge, ShapeKind.Vertex); ends.More(); ends.Next())
            {
                if (!kept.Contains(ends.Current()))
                {
                    dropped.Add(ends.Current());
                }
            }
        }
        if (dropped.Count > 0)
        {
            var gone = new HashSet<Shape>(seams.Concat(wrapped).Select(static e => (Shape)e), ShapeHasher.Instance);
            for (var edges = new Explorer(input, ShapeKind.Edge); edges.More(); edges.Next())
            {
                if (gone.Contains(edges.Current()))
                {
                    continue;
                }
                for (var ends = new Explorer(edges.Current(), ShapeKind.Vertex); ends.More(); ends.Next())
                {
                    dropped.Remove(ends.Current());
                }
            }
        }
        foreach (Edge seam in seams)
        {
            reshape.Remove(seam.Oriented(Orientation.Forward));
        }
        foreach (Shape vertex in dropped)
        {
            reshape.Remove(vertex.Oriented(Orientation.Forward));
        }

        // Where they came from, each image with its own shape (decision 3354; review 3's F2, review 4's F3): recorded as
        // modified once the pass is applied, over the removals above. A new seam or vertex otherwise reads as made by the
        // operation (Select.New and Select.Last listed the moved seam), and crossed, every old with every new, a cylinder's top
        // seam end had the bottom's new vertex for an image. A closed edge's restart is its old vertex moved, where that is
        // dropped; kept on another edge, it stays itself and the restart is new, as a vertex splitting an open edge is
        foreach ((Vertex old, Vertex image) in restarts)
        {
            if (dropped.Contains(old))
            {
                images.Add((old.Oriented(Orientation.Forward), image.Oriented(Orientation.Forward)));
            }
        }
        // Each new seam piece is the old pieces whose range across overlaps its own (the same parameter on the old face and the
        // remade one, which moved only along); one overlapping none, the old seam's nearest
        var oldRanges = new List<(Edge Seam, double From, double To)>();
        foreach (Edge seam in seams)
        {
            Curve2D seamCurve = Tool.CurveOnSurface(seam, face, out double f, out double l)!;
            double a0 = Across(seamCurve.Value(f), inU), a1 = Across(seamCurve.Value(l), inU);
            oldRanges.Add((ShapeCasts.Edge(seam.Oriented(Orientation.Forward)), Math.Min(a0, a1), Math.Max(a0, a1)));
        }
        double overlap = 1e-9 * Math.Max(1, period);
        // Across is periodic too on the v pass (u, round the axis): ranges a whole period apart are the same range, so each
        // old range is compared at the shift by whole periods that brings it nearest the new one (review 5's N2)
        Surface faceSurface = Tool.Surface(face, out _)!;
        double acrossPeriod = (inU ? faceSurface.IsVPeriodic : faceSurface.IsUPeriodic) ? (inU ? faceSurface.VPeriod : faceSurface.UPeriod) : 0;
        foreach ((Edge image, double from, double to) in madeSeams)
        {
            bool found = false;
            foreach ((Edge seam, double oldFrom, double oldTo) in oldRanges)
            {
                if (Overlap(from, to, oldFrom, oldTo, acrossPeriod) > overlap)
                {
                    images.Add((seam, image));
                    found = true;
                }
            }
            if (!found)
            {
                // The nearest piece: its image doesn't overlap the old seam, so 3354's invariant can't hold for it, by
                // construction; it is reached only where the old seam lies where the face has a gap at the new one
                (Edge nearest, double _, double _) = oldRanges.MinBy(r => -Overlap(from, to, r.From, r.To, acrossPeriod));
                images.Add((nearest, image));
            }
        }
        return true;
    }

    // How far two ranges across overlap, negative for the gap between them where they don't; where across is periodic (period
    // > 0), the old range taken at the whole periods' shift that overlaps most
    internal static double Overlap(double from, double to, double oldFrom, double oldTo, double period)
    {
        double Plain(double shift) => Math.Min(to, oldTo + shift) - Math.Max(from, oldFrom + shift);
        if (!(period > 0))
        {
            return Plain(0);
        }
        double k = Math.Round((from + to - oldFrom - oldTo) / 2 / period);
        return Math.Max(Plain(k * period), Math.Max(Plain((k - 1) * period), Plain((k + 1) * period)));
    }
}
