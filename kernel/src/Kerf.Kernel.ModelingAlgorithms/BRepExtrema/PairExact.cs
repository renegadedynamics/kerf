// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// Kerf (decision 2726): pairs whose distance has a closed form, or reduces to a search along one curve with a closed form
/// at each point, answered exactly rather than from OCCT's samples: a whole sphere against anything (its centre's
/// distance, less the radius); two cylinders (their axes' segments' distance, less or plus the radii); two coaxial
/// cylinders or cones (their profiles' distance in the meridian); a tube (a cylinder's side about its axis, a torus about
/// its core circle) or an edge (a line, a circle, a spline) against an analytic face or edge (the core's points' distance
/// from the other, in closed form, less the tube's radius, searched along the core); and a plane against a cylinder, a
/// cone or a torus where no pair inside both can be nearest.
/// </summary>
/// <remarks>
/// Each closed form is a distance to the other's whole surface or curve, so a bound below the faces': it is the faces'
/// own where its nearest points are inside both, which is classified. Where they aren't, a pair's nearest is on a boundary,
/// which the vertices and edges measured first account for. Where a closed form is reached all along a curve (a pin on a
/// plate, a peg in its hole, a ring flat on a plate), points along it are tried for one inside both faces.
/// </remarks>
internal static partial class PairNearest
{
    // The nearest point of an analytic element's whole surface or curve to a point, its parameters, and its distance
    private readonly record struct Near(double Distance, Point3D Foot, double U, double V);

    private static Near? Closest(Element x, in Point3D p)
    {
        if (!x.IsFace)
        {
            CurveAdaptorBase c = x.OwnCurve!;
            switch (c.GetType())
            {
                case CurveKind.Line:
                {
                    Line3D l = c.Line();
                    var d = new Vector3D(l.Direction);
                    double t = new Vector3D(l.Origin, p).Dot(d);
                    Point3D f = l.Origin.Translated(d * t);
                    return new Near(f.DistanceTo(p), f, t, 0);
                }
                case CurveKind.Circle:
                {
                    Circle3D circle = c.Circle();
                    var (z, radial, rho) = Cylindrical(circle.Axis, p);
                    Vector3D dir = rho > 1e-300 ? radial / rho : new Vector3D(circle.XAxis.Direction);
                    Point3D f = circle.Origin.Translated(dir * circle.Radius);
                    return new Near(Math.Sqrt((rho - circle.Radius) * (rho - circle.Radius) + z * z), f,
                                    global::Kerf.Engine.Geometry.ElCLib.Parameter(circle, f), 0);
                }
                default:
                    return null;
            }
        }

        SurfaceAdaptorBase s = x.Analytic!;
        double u, v;
        switch (s.GetType())
        {
            case SurfaceKind.Plane:
            {
                Plane3D pl = s.Plane();
                var n = new Vector3D(pl.Axis.Direction);
                double h = new Vector3D(pl.Axis.Origin, p).Dot(n);
                Point3D f = p.Translated(n * -h);
                global::Kerf.Engine.Geometry.ElSLib.Parameters(pl, f, out u, out v);
                return new Near(Math.Abs(h), f, u, v);
            }
            case SurfaceKind.Cylinder:
            {
                Cylinder3D cy = s.Cylinder();
                var (z, radial, rho) = Cylindrical(cy.Axis, p);
                Vector3D dir = rho > 1e-300 ? radial / rho : new Vector3D(cy.XAxis.Direction);
                Point3D f = cy.Axis.Origin.Translated(new Vector3D(cy.Axis.Direction) * z).Translated(dir * cy.Radius);
                global::Kerf.Engine.Geometry.ElSLib.Parameters(cy, f, out u, out v);
                return new Near(Math.Abs(rho - cy.Radius), f, u, v);
            }
            case SurfaceKind.Sphere:
            {
                Sphere3D sp = s.Sphere();
                var r = new Vector3D(sp.Origin, p);
                double m = r.Magnitude;
                Vector3D dir = m > 1e-300 ? r / m : new Vector3D(sp.CoordinateSystem.ZDirection);
                Point3D f = sp.Origin.Translated(dir * sp.Radius);
                global::Kerf.Engine.Geometry.ElSLib.Parameters(sp, f, out u, out v);
                return new Near(Math.Abs(m - sp.Radius), f, u, v);
            }
            case SurfaceKind.Torus:
            {
                Torus3D to = s.Torus();
                if (to.MinorRadius > to.MajorRadius)
                {
                    return null;
                }

                var (z, radial, rho) = Cylindrical(to.Axis, p);
                Vector3D dir = rho > 1e-300 ? radial / rho : new Vector3D(to.XAxis.Direction);
                Point3D core = to.Axis.Origin.Translated(dir * to.MajorRadius);
                var w = new Vector3D(core, p);
                double m = w.Magnitude;
                Vector3D out1 = m > 1e-300 ? w / m : dir;
                Point3D f = core.Translated(out1 * to.MinorRadius);
                global::Kerf.Engine.Geometry.ElSLib.Parameters(to, f, out u, out v);
                return new Near(Math.Abs(m - to.MinorRadius), f, u, v);
            }
            case SurfaceKind.Cone:
            {
                // In the meridian, the generator through (R, 0) along (sin a, cos a); the whole cone is it turned, both
                // sides of the axis, so the point's distance is the least from (rho, z) and (−rho, z) to that line
                Cone3D co = s.Cone();
                var axis = new Axis3D(co.Origin, co.Axis.Direction);
                var (z, radial, rho) = Cylindrical(axis, p);
                double sa = Math.Sin(co.SemiAngle.Radians), ca = Math.Cos(co.SemiAngle.Radians), r0 = co.ReferenceRadius;
                Vector3D dir = rho > 1e-300 ? radial / rho : new Vector3D(co.XAxis.Direction);
                Near? best = null;
                foreach (double side in new[] { 1.0, -1.0 })
                {
                    double x0 = side * rho;
                    double t = (x0 - r0) * sa + z * ca;
                    double fx = r0 + t * sa, fz = t * ca;
                    double d = Math.Sqrt((x0 - fx) * (x0 - fx) + (z - fz) * (z - fz));
                    Point3D f = co.Origin.Translated(new Vector3D(co.Axis.Direction) * fz).Translated(dir * (side * fx));
                    if (best is not { } b || d < b.Distance)
                    {
                        global::Kerf.Engine.Geometry.ElSLib.Parameters(co, f, out u, out v);
                        best = new Near(d, f, u, v);
                    }
                }

                return best;
            }
            default:
                return null;
        }
    }

    // A bound on how far the distance from the whole other surface bends down, for points within [dLow, dHigh] of it on
    // the side k is: the most concave eigenvalue of the distance's Hessian, k / (1 - d k) where the other is concave to
    // the point at curvature k (0 where it is convex or flat). It holds only short of the focal distance 1 / k, where the
    // nearest foot stops being unique (a cylinder's or sphere's axis or centre from inside, a torus's axis from its hole),
    // and only where the points don't cross the surface (dLow > 0). Null where there is no such bound
    private static double? Bending(Element other, in Point3D k, double dLow, double dHigh)
    {
        if (dLow <= 0 || other.Analytic is not { } s)
        {
            return null;
        }

        double curvature;
        switch (s.GetType())
        {
            case SurfaceKind.Plane:
                curvature = 0;
                break;
            case SurfaceKind.Cylinder:
            {
                Cylinder3D cy = s.Cylinder();
                double rho = Cylindrical(cy.Axis, k).Rho;
                curvature = rho > cy.Radius ? 0 : 1 / cy.Radius;
                if (other.IsNatural && other.U1 - other.U0 < 2 * Math.PI - 1e-12)
                {
                    // A part turn's distance (Barrel) is creased where its two sides are as near, the half-plane turned
                    // half the gap past its end: the points mustn't reach it
                    double reach = 0.5 * (dHigh - dLow);
                    global::Kerf.Engine.Geometry.ElSLib.Parameters(cy, k, out double ku, out _);
                    double crease = other.U1 + 0.5 * (2 * Math.PI - (other.U1 - other.U0));
                    double off = Math.Abs(Period(ku, crease - Math.PI) - crease);
                    if (rho <= reach || off <= Math.Asin(Math.Min(1, reach / rho)) * 1.01 + 1e-12)
                    {
                        return null;
                    }
                }

                break;
            }
            case SurfaceKind.Sphere:
            {
                Sphere3D sp = s.Sphere();
                curvature = k.DistanceTo(sp.Origin) > sp.Radius ? 0 : 1 / sp.Radius;
                break;
            }
            case SurfaceKind.Torus:
            {
                Torus3D to = s.Torus();
                if (to.MinorRadius >= to.MajorRadius)
                {
                    return null;
                }

                var (z, _, rho) = Cylindrical(to.Axis, k);
                bool outside = Math.Sqrt((rho - to.MajorRadius) * (rho - to.MajorRadius) + z * z) > to.MinorRadius;
                curvature = outside ? 1 / (to.MajorRadius - to.MinorRadius) : 1 / to.MinorRadius;
                break;
            }
            default:
                return null;
        }

        return dHigh * curvature < 1 ? curvature / (1 - dHigh * curvature) : null;
    }

    // A point's height along an axis, its part across it, and that part's length
    private static (double Z, Vector3D Radial, double Rho) Cylindrical(in Axis3D axis, in Point3D p)
    {
        var a = new Vector3D(axis.Direction);
        var q = new Vector3D(axis.Origin, p);
        double z = q.Dot(a);
        Vector3D radial = q - a * z;
        return (z, radial, radial.Magnitude);
    }

    // Whether a foot is inside the element: its parameters taken into the face's period first
    private static bool Inside(Element x, double u, double v)
    {
        if (!x.IsFace)
        {
            return u >= x.U0 - 1e-12 * (1 + Math.Abs(u)) && u <= x.U1 + 1e-12 * (1 + Math.Abs(u));
        }

        (u, v) = InPeriods(x, u, v);
        Containment state = x.Classify(u, v);
        return state is Containment.In or Containment.On;
    }

    // Decision 84201: a foot whose side makes no difference here, left unclassified; the element remembers it (Defer)
    private static void PutBy(Element x, double u, double v)
    {
        if (!x.RemembersAll)
        {
            (u, v) = InPeriods(x, u, v);
            x.Defer(u, v);
        }
    }

    private static (double U, double V) InPeriods(Element x, double u, double v)
    {
        SurfaceKind kind = x.Analytic?.GetType() ?? SurfaceKind.OtherSurface;
        if (kind is SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus)
        {
            u = Period(u, x.U0);
        }

        if (kind == SurfaceKind.Torus)
        {
            v = Period(v, x.V0);
        }

        return (u, v);
    }

    private static double Period(double a, double from)
    {
        double t = a - 2 * Math.PI * Math.Floor((a - from) / (2 * Math.PI));
        return t;
    }

    private static bool IsAnalytic(Element e) => e.IsFace
        ? e.Analytic is not null
        : e.OwnCurve?.GetType() is CurveKind.Line or CurveKind.Circle;

    private static bool IsWholeSphere(Element e) => e.IsFace && e.Analytic?.GetType() == SurfaceKind.Sphere && e.IsNatural
                                                    && e.U1 - e.U0 >= 2 * Math.PI - 1e-9 && e.V1 - e.V0 >= Math.PI - 1e-9;

    /// <summary>
    /// The pair answered exactly where it can be; null where no closed form applies (the search over both is then made).
    /// </summary>
    private static Outcome? Exact(Element a, Element b, in Shape sa, in Shape sb, double limit, double tolerance)
    {
        // A whole sphere against an analytic face or edge; a sphere round the other (a ball in its cup) doesn't settle it,
        // so the other way round, then the forms below
        Outcome? sphere = null;
        if (IsWholeSphere(a) && IsAnalytic(b))
        {
            sphere = Sphere(a, sb, b, limit, tolerance, sphereFirst: true);
        }

        if (sphere is not { Proven: true } && IsWholeSphere(b) && IsAnalytic(a))
        {
            sphere = Combine(sphere, Sphere(b, sa, a, limit, tolerance, sphereFirst: false), tolerance);
        }

        if (sphere is { Proven: true })
        {
            return sphere;
        }

        return Combine(sphere, Forms(a, b, sa, sb, limit, tolerance), tolerance);
    }

    // Two outcomes for one pair: the nearer pair found, proved if either proves it, else the higher of their bounds
    private static Outcome? Combine(Outcome? x, Outcome? y, double tolerance)
    {
        if (x is not { } p || y is not { } q)
        {
            return x ?? y;
        }

        Outcome near = q.Distance < p.Distance && q.OnA is not null || p.OnA is null && q.OnA is not null ? q : p;
        bool proven = p.Proven || q.Proven;
        // A side is covered only by a proof that covers it
        return near with
        {
            Proven = proven, Lower = proven ? near.Distance : Math.Min(near.Distance, Math.Max(p.Lower, q.Lower)),
            CoversA = p.Proven && p.CoversA || q.Proven && q.CoversA, CoversB = p.Proven && p.CoversB || q.Proven && q.CoversB,
            // Each outcome's floor bounds every pair inside both whatever its limit, so the higher holds (decision 2852)
            Floor = Bound.Of(Higher(FloorOf(p, tolerance), FloorOf(q, tolerance))),
        };
    }

    // The higher of two floors, either NaN where it shows none
    private static double Higher(double x, double y) => double.IsNaN(x) ? y : double.IsNaN(y) ? x : Math.Max(x, y);

    private static Outcome? Forms(Element a, Element b, in Shape sa, in Shape sb, double limit, double tolerance)
    {
        if (!IsAnalytic(a) || !IsAnalytic(b))
        {
            // An edge (any curve the bounds hold for) against a plane face: along the edge, the exact distance to the face
            if (!a.IsFace && b.Analytic?.GetType() == SurfaceKind.Plane)
            {
                return OnPlane(a, b, limit, tolerance, sb, edgeFirst: true);
            }

            if (!b.IsFace && a.Analytic?.GetType() == SurfaceKind.Plane)
            {
                return OnPlane(b, a, limit, tolerance, sa, edgeFirst: false);
            }

            return null;
        }

        SurfaceKind? ka = a.IsFace ? a.Analytic!.GetType() : null, kb = b.IsFace ? b.Analytic!.GetType() : null;
        if (ka == SurfaceKind.Cylinder && kb == SurfaceKind.Cylinder && Cylinders(a, b, limit, tolerance) is { } cylinders)
        {
            return cylinders;
        }

        if (Coaxial(a, b) is { } meridian)
        {
            return meridian(limit, tolerance);
        }

        // A plane against a cylinder or a cone has a nearest pair inside both only where their normals can be parallel
        if (ka == SurfaceKind.Plane && kb is SurfaceKind.Cylinder or SurfaceKind.Cone && !Facing(a, b))
        {
            return new Outcome(null, null, limit, true, limit, Floor: Bound.Of(limit - tolerance));
        }

        if (kb == SurfaceKind.Plane && ka is SurfaceKind.Cylinder or SurfaceKind.Cone && !Facing(b, a))
        {
            return new Outcome(null, null, limit, true, limit, Floor: Bound.Of(limit - tolerance));
        }

        // A plane along a cylinder's axis: as near only along the two lines of the cylinder square to the plane
        if (ka == SurfaceKind.Plane && kb == SurfaceKind.Cylinder && Generators(b, a, limit, tolerance, sa, cylinderFirst: false) is { } ga)
        {
            return ga;
        }

        if (kb == SurfaceKind.Plane && ka == SurfaceKind.Cylinder && Generators(a, b, limit, tolerance, sb, cylinderFirst: true) is { } gb)
        {
            return gb;
        }

        // A tube or an edge along its core against the other; a tube whose core doesn't settle it (its nearest at the end
        // of its run, or inside the other, where the foot from the core isn't square to it) over its own parameters
        // Either core, the first that settles it: a hole's axis is inside its peg, which the peg's axis isn't
        Outcome? along = null;
        if (Core.Of(a) is { } ca && (kb is not null || !b.IsFace))
        {
            along = Along(ca, b, limit, tolerance, sb, coreFirst: true);
        }

        if (along is not { Proven: true } && Core.Of(b) is { } cb && (ka is not null || !a.IsFace))
        {
            along = Combine(along, Along(cb, a, along?.Distance ?? limit, tolerance, sa, coreFirst: false), tolerance);
        }

        if (along is { Proven: true })
        {
            return along;
        }

        // Two cylinders whose axes cross, by where their sides can be nearest at all (decision 84205). What the searches below
        // prove stands as it is: the form is taken where they prove nothing, and lets them put their classifying by. It asks
        // elements of its own, so that nothing it asks tells in what the searches keep
        double within = along?.Distance ?? limit;
        Outcome? skew = ka == SurfaceKind.Cylinder && kb == SurfaceKind.Cylinder
                        && Element.Of(sa) is { } fresh && Element.Of(sb) is { } other ? SkewCylinders(fresh, other, within, tolerance) : null;

        // Either tube's parameters, the first that settles it (a peg's seam where it meets its hole leaves the hole's)
        Outcome? result = along;
        if (IsTube(a) && b.IsFace)
        {
            result = Combine(result, Tube(a, b, result?.Distance ?? limit, tolerance, sb, tubeFirst: true, noneInside: skew is { OnA: null }), tolerance);
        }

        if (result is not { Proven: true } && IsTube(b) && a.IsFace)
        {
            result = Combine(result, Tube(b, a, result?.Distance ?? limit, tolerance, sa, tubeFirst: false, noneInside: skew is { OnA: null }), tolerance);
        }

        if (result is not { Proven: true } && skew is not null)
        {
            result = Combine(result, skew, tolerance);
        }

        return result;
    }

    // An edge against a plane face, along the edge: the face's own distance at a box's middle less the edge's speed times
    // its half-width, and no less than the box's cut poles (whose hull holds the run) are from the face: their least height
    // over the plane, and how far they lie, in the plane, past the face's support along the line from the face's foot (the
    // face is inside the hull of its edges, their poles or ends, and a circle's support is its centre's plus its radius).
    // Parts side by side on a bed, the edge in the face's plane a constant distance from its side, are set aside at once
    // by the second where the first needs the run cut to the proof. An edge lying in the plane has no foot inside the face
    // nearer than its crossing the face's boundary or its vertex inside it, both measured apart
    private static Outcome OnPlane(Element edge, Element face, double limit, double tolerance, in Shape faceShape, bool edgeFirst)
    {
        Plane3D pl = face.Analytic!.Plane();
        var n = new Vector3D(pl.Axis.Direction);
        Point3D o = pl.Origin;
        CurveAdaptorBase curve = edge.OwnCurve!;
        double Height(in Point3D p) => new Vector3D(o, p).Dot(n);

        edge.Over(edge.U0, edge.U1, 0, 0, out Point3D[]? whole);
        if (whole is not null && whole.All(p => Math.Abs(Height(p)) <= tolerance))
        {
            return new Outcome(null, null, limit, true, limit, Floor: Bound.Of(limit - tolerance));
        }

        var plane = new PlaneFace(face, faceShape);
        var (points, circles) = Support(faceShape);
        double best = limit, unsettled = double.PositiveInfinity, setAside = double.PositiveInfinity;
        Foot? onEdge = null, onFace = null;
        var boxes = new PriorityQueue<(double T0, double T1), double>();
        boxes.Enqueue((edge.U0, edge.U1), 0.0);
        int count = 0;
        while (boxes.TryDequeue(out var box, out double below))
        {
            double proof = Math.Max(tolerance, Share * best);
            if (below >= best - proof)
            {
                setAside = Math.Min(setAside, below);
                break;
            }

            if (++count > 20000)
            {
                unsettled = Math.Min(unsettled, below);
                break;
            }

            double c = 0.5 * (box.T0 + box.T1), hw = 0.5 * (box.T1 - box.T0);
            Point3D p = curve.Value(c);
            var (d, foot, u, v, _) = plane.To(p);
            if (d < best - tolerance && foot is { } fp)
            {
                (best, onEdge, onFace) = (d, new Foot(c, 0, p), new Foot(u, v, fp));
            }

            double speed = edge.Over(box.T0, box.T1, 0, 0, out Point3D[]? poles).U;
            double lower = d - speed * hw;
            if (poles is { Length: > 0 } && foot is { } f)
            {
                double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
                foreach (Point3D q in poles)
                {
                    double hq = Height(q);
                    (lo, hi) = (Math.Min(lo, hq), Math.Max(hi, hq));
                }

                double high = lo > 0 ? lo : hi < 0 ? -hi : 0, aside = 0;
                Vector3D w = new Vector3D(f, p);
                w -= n * w.Dot(n);
                if (points is not null && w.Magnitude > 1e-300)
                {
                    w /= w.Magnitude;
                    double reach = double.NegativeInfinity, least = double.PositiveInfinity;
                    foreach (Point3D x in points)
                    {
                        reach = Math.Max(reach, new Vector3D(x.XYZ()).Dot(w));
                    }

                    foreach (var (centre, radius) in circles!)
                    {
                        reach = Math.Max(reach, new Vector3D(centre.XYZ()).Dot(w) + radius);
                    }

                    foreach (Point3D q in poles)
                    {
                        least = Math.Min(least, new Vector3D(q.XYZ()).Dot(w));
                    }

                    aside = Math.Max(0, least - reach);
                }

                lower = Math.Max(lower, Math.Sqrt(high * high + aside * aside));
            }

            lower = Math.Max(below, lower);
            if (lower >= best - proof)
            {
                setAside = Math.Min(setAside, lower);
                continue;
            }

            if (hw <= 1e-15 * (1 + Math.Abs(c)))
            {
                unsettled = Math.Min(unsettled, lower);
                continue;
            }

            boxes.Enqueue((box.T0, c), lower);
            boxes.Enqueue((c, box.T1), lower);
        }

        bool proven = unsettled >= best - Math.Max(tolerance, Share * best);
        double low = proven ? best : Math.Max(0, Math.Min(unsettled, best));
        // The face's own distance, its boundary too, over the edge's whole run: the proof covers both (decision 2729)
        // What its boxes were proved no nearer than (decision 2852)
        double floor = Math.Max(0, Math.Min(setAside, unsettled));
        return edgeFirst ? new Outcome(onEdge, onFace, best, proven, low, proven, proven, Floor: Bound.Of(floor))
                         : new Outcome(onFace, onEdge, best, proven, low, proven, proven, Floor: Bound.Of(floor));
    }

    // Points and circles whose hull holds a face's edges: a line's ends, a circle's whole, a B-spline's or Bézier's poles;
    // null where an edge is none of those
    private static (List<Point3D>? Points, List<(Point3D Centre, double Radius)>? Circles) Support(in Shape faceShape)
    {
        var points = new List<Point3D>();
        var circles = new List<(Point3D, double)>();
        var cut = new List<Point3D>();
        foreach (Edge e in ShapeCasts.Face(faceShape).SubShapes<Edge>())
        {
            if (Tool.Degenerated(e))
            {
                continue;
            }

            var a = new EdgeCurveAdaptor(e);
            switch (a.GetType())
            {
                case CurveKind.Line:
                    points.Add(a.Value(a.FirstParameter()));
                    points.Add(a.Value(a.LastParameter()));
                    break;
                case CurveKind.Circle:
                    circles.Add((a.Circle().Origin, a.Circle().Radius));
                    break;
                default:
                    if (PoleBounds.OfCurve(e) is not { } bounds)
                    {
                        return (null, null);
                    }

                    // The edge's range as it is: past the knots the curve's end patches are carried on (decision 2683)
                    bounds.Over(a.FirstParameter(), a.LastParameter(), 0, 1, cut);
                    if (cut.Count == 0)
                    {
                        return (null, null);
                    }

                    points.AddRange(cut);
                    break;
            }
        }

        return (points, circles);
    }

    private static bool IsTube(Element e) => e.IsFace && e.Analytic?.GetType() is SurfaceKind.Cylinder
        || e.IsFace && e.Analytic?.GetType() == SurfaceKind.Torus && e.Analytic.Torus() is var to && to.MinorRadius < to.MajorRadius;

    // A cylinder's or torus's face over its parameters (u, v) against the other's exact distance from its points:
    // f(q(u, v)), bounded below to first order by the tube's speeds (|q_u| <= Su, |q_v| <= Sv) and, where the other's
    // distance has a Bending K, to second order by f + grad·e - (K (Su hu + Sv hv)^2 + |q''| bound) / 2. A point inside
    // the tube's face whose foot is inside the other's is a pair
    // Where a closed form shows no pair inside both nearer than the limit (noneInside, decision 84205), the points that are
    // nearer are taken to be off one of the faces and put by unclassified. A search that proves the pair then classifies them
    // all, as it would have on the way, and is made again, classifying, should one be inside both after all; one that proves
    // nothing has no use for them, as the form stands in its place
    private static Outcome? Tube(Element tube, Element other, double limit, double tolerance, in Shape otherShape, bool tubeFirst, bool noneInside = false)
    {
        List<(double U, double V, double OtherU, double OtherV, bool? Inside)>? taken = noneInside ? [] : null;
        SurfaceAdaptorBase s = tube.Analytic!;
        double su, sv, quu, quv, qvv;
        if (s.GetType() == SurfaceKind.Cylinder)
        {
            double r = s.Cylinder().Radius;
            (su, sv, quu, quv, qvv) = (r, 1, r, 0, 0);
        }
        else
        {
            Torus3D to = s.Torus();
            double big = to.MajorRadius + to.MinorRadius, r = to.MinorRadius;
            (su, sv, quu, quv, qvv) = (big, r, big, r, r);
        }

        PlaneFace? plane = other.Analytic?.GetType() == SurfaceKind.Plane ? new PlaneFace(other, otherShape) : null;
        double best = limit, unsettled = double.PositiveInfinity, setAside = double.PositiveInfinity;
        Foot? onTube = null, onOther = null;
        var boxes = new PriorityQueue<(double U0, double U1, double V0, double V1), double>();
        boxes.Enqueue((tube.U0, tube.U1, tube.V0, tube.V1), 0.0);
        var parked = new List<((double U0, double U1, double V0, double V1) Box, double Lower)>();
        bool tightening = false;
        int count = 0, budget = 40000;
        while (boxes.TryDequeue(out var box, out double below))
        {
            double proof = tightening ? tolerance : Math.Max(tolerance, Share * best);
            if (below >= best - proof)
            {
                if (tightening)
                {
                    setAside = Math.Min(setAside, below);
                    break;
                }

                // Settled to the share: divided on to the tolerance for what that proves (decision 2854)
                (tightening, budget) = (true, count + TightenBudget + count);
                boxes.Enqueue(box, below);
                foreach (var (b0, parkedLower) in parked)
                {
                    boxes.Enqueue(b0, parkedLower);
                }

                continue;
            }

            if (++count > budget)
            {
                if (tightening)
                {
                    setAside = Math.Min(setAside, below);
                }
                else
                {
                    unsettled = Math.Min(unsettled, below);
                }

                break;
            }

            double cu = 0.5 * (box.U0 + box.U1), cv = 0.5 * (box.V0 + box.V1), hu = 0.5 * (box.U1 - box.U0), hv = 0.5 * (box.V1 - box.V0);
            s.D1(cu, cv, out Point3D q, out Vector3D du, out Vector3D dv);
            if (To(other, q, plane) is not var (d, foot, fu, fv, inside) || foot is not { } fp)
            {
                if (tightening)
                {
                    setAside = Math.Min(setAside, below);
                    continue;
                }

                return null;
            }

            bool nearer = !tightening && d < best - tolerance;
            if (!nearer && inside is null)
            {
                PutBy(other, fu, fv);
            }

            if (nearer && taken is not null)
            {
                taken.Add((cu, cv, fu, fv, inside));
            }
            else if (nearer && (inside ?? Inside(other, fu, fv)) && Inside(tube, cu, cv))
            {
                (best, onTube, onOther) = (d, new Foot(cu, cv, q), new Foot(fu, fv, fp));
            }

            double reach = su * hu + sv * hv;
            double lower = d - reach;
            if (plane is null && d > 1e-300 && Bending(other, q, d - reach, d + reach) is { } k)
            {
                var n = new Vector3D(fp, q) / d;
                double bend = 0.5 * (k * reach * reach + quu * hu * hu + 2 * quv * hu * hv + qvv * hv * hv);
                lower = Math.Max(lower, d - Math.Abs(n.Dot(du)) * hu - Math.Abs(n.Dot(dv)) * hv - bend);
            }

            lower = Math.Max(below, lower);
            if (lower >= best - proof)
            {
                if (!tightening && lower < best - tolerance)
                {
                    parked.Add((box, lower));
                }
                else
                {
                    setAside = Math.Min(setAside, lower);
                }

                continue;
            }

            if (Math.Max(hu, hv) <= 1e-15 * (1 + Math.Abs(cu) + Math.Abs(cv)))
            {
                if (tightening)
                {
                    setAside = Math.Min(setAside, lower);
                }
                else
                {
                    unsettled = Math.Min(unsettled, lower);
                }

                continue;
            }

            if (su * hu >= sv * hv)
            {
                boxes.Enqueue((box.U0, cu, box.V0, box.V1), lower);
                boxes.Enqueue((cu, box.U1, box.V0, box.V1), lower);
            }
            else
            {
                boxes.Enqueue((box.U0, box.U1, box.V0, cv), lower);
                boxes.Enqueue((box.U0, box.U1, cv, box.V1), lower);
            }
        }

        if (!tightening)
        {
            foreach (var (_, lower) in parked)
            {
                setAside = Math.Min(setAside, lower);
            }
        }

        bool proven = unsettled >= best - Math.Max(tolerance, Share * best);
        if (proven && taken is not null && taken.Exists(x => (x.Inside ?? Inside(other, x.OtherU, x.OtherV)) && Inside(tube, x.U, x.V)))
        {
            return Tube(tube, other, limit, tolerance, otherShape, tubeFirst);
        }

        double low = proven ? best : Math.Max(0, Math.Min(unsettled, best));
        // The other's whole (or own) distance over the tube's whole parameters: the proof covers both (decision 2729), and
        // its boxes' least bound is its floor (decision 2853)
        double floor = Math.Max(0, Math.Min(setAside, unsettled));
        return tubeFirst ? new Outcome(onTube, onOther, best, proven, low, proven, proven, Floor: Bound.Of(floor))
                         : new Outcome(onOther, onTube, best, proven, low, proven, proven, Floor: Bound.Of(floor));
    }

    // A natural cylinder face against a plane face along its axis. Their least is at a boundary (an edge's pair, measured
    // before), or between points inside both, where the plane's foot is inside its face and the cylinder's normal is
    // along the plane's: on the two lines of the cylinder turned to face the plane and away from it, each searched along
    // for the plane face's own distance (crossings are found apart, by section)
    private static Outcome? Generators(Element cylinder, Element plane, double limit, double tolerance, in Shape planeShape, bool cylinderFirst)
    {
        if (!cylinder.IsNatural)
        {
            return null;
        }

        Cylinder3D cy = cylinder.Analytic!.Cylinder();
        var n = new Vector3D(plane.Analytic!.Plane().Axis.Direction);
        var axis = new Vector3D(cy.Axis.Direction);
        Vector3D across = n - axis * n.Dot(axis);
        if (across.Magnitude < 1e-300)
        {
            return null;
        }

        global::Kerf.Engine.Geometry.ElSLib.Parameters(cy, cy.Axis.Origin.Translated(across / across.Magnitude * cy.Radius), out double facing, out _);
        Outcome result = new(null, null, limit, true, limit);
        // The pairs inside both are on the two lines: the lesser of their floors (decision 2853)
        double least = double.PositiveInfinity;
        foreach (double turn in new[] { facing, facing + Math.PI })
        {
            double u = Period(turn, cylinder.U0);
            if (u > cylinder.U1)
            {
                continue;
            }

            var line = new Core
            {
                Point = t => global::Kerf.Engine.Geometry.ElSLib.Value(u, t, cy), T0 = cylinder.V0, T1 = cylinder.V1, Radius = 0,
                Speed = (_, _) => 1, Owner = cylinder, Line = new Line3D(global::Kerf.Engine.Geometry.ElSLib.Value(u, 0, cy), cy.Axis.Direction),
                Tangent = _ => axis,
            };
            if (Along(line, plane, result.Distance, tolerance, planeShape, coreFirst: true) is not { } along || !along.Proven)
            {
                return null;
            }

            least = Math.Min(least, FloorOf(along, tolerance));
            if (along.OnA is { } on && along.OnB is { } foot)
            {
                result = new Outcome(new Foot(u, on.U, on.Point), foot, along.Distance, true, along.Distance);
            }
        }

        return cylinderFirst ? result with { Floor = Bound.Of(least) } : new Outcome(result.OnB, result.OnA, result.Distance, true, result.Distance, Floor: Bound.Of(least));
    }

    // Whether a plane's normal can be along a cylinder's or cone's normal somewhere
    private static bool Facing(Element plane, Element other)
    {
        var n = new Vector3D(plane.Analytic!.Plane().Axis.Direction);
        SurfaceAdaptorBase s = other.Analytic!;
        if (s.GetType() == SurfaceKind.Cylinder)
        {
            return Math.Abs(n.Dot(new Vector3D(s.Cylinder().Axis.Direction))) < 1e-9;
        }

        // A cone's normals are at 90° − a from its axis
        Cone3D co = s.Cone();
        double angle = Math.Acos(Math.Min(1, Math.Abs(n.Dot(new Vector3D(co.Axis.Direction)))));
        return Math.Abs(angle - (Math.PI / 2 - Math.Abs(co.SemiAngle.Radians))) < 1e-9;
    }

    // A whole sphere: its centre's extrema to the other (OCCT's closed forms, all of them, inside the face), less r
    private static Outcome Sphere(Element sphere, in Shape otherShape, Element other, double limit, double tolerance, bool sphereFirst)
    {
        Sphere3D ball = sphere.Analytic!.Sphere();
        Point3D c = ball.Origin;
        double r = ball.Radius;
        Vertex centre = new MakeVertex(c).InternalVertex();
        var feet = new List<(Point3D Foot, double U, double V)>();
        bool done;
        if (other.IsFace)
        {
            var ext = new ExtPF(centre, ShapeCasts.Face(otherShape), forDistance: true);
            done = ext.IsDone;
            other.IsSideUndecided |= ext.IsSideUndecided;
            for (int i = 1; ext.IsDone && i <= ext.ExtCount; i++)
            {
                ext.Parameter(i, out double u, out double v);
                feet.Add((ext.Point(i), u, v));
            }
        }
        else
        {
            var ext = new ExtPC(centre, ShapeCasts.Edge(otherShape));
            done = ext.IsDone;
            for (int i = 1; ext.IsDone && i <= ext.ExtCount; i++)
            {
                feet.Add((ext.Point(i), ext.Parameter(i), 0));
            }
        }

        // A face whose own distance is in closed form (a natural cylinder or cone all the way round): the pair outright, its
        // boundary too
        if (other.IsFace && Barrel(other, c) is { } own)
        {
            if (own.Distance < r - tolerance)
            {
                // The face comes inside the ball: crossing, found apart
                return new Outcome(null, null, limit, false, 0);
            }

            double gap = Math.Abs(own.Distance - r);
            if (gap >= limit - tolerance || own.Distance <= 1e-300)
            {
                return new Outcome(null, null, limit, true, limit, true, true, Floor: Bound.Of(limit - tolerance));
            }

            Point3D onBall = c.Translated(new Vector3D(c, own.Foot) / own.Distance * r);
            global::Kerf.Engine.Geometry.ElSLib.Parameters(ball, onBall, out double bu, out double bv);
            var fs = new Foot(Period(bu, sphere.U0), bv, onBall);
            var fo = new Foot(own.U, own.V, own.Foot);
            return sphereFirst ? new Outcome(fs, fo, gap, true, gap, true, true, Floor: Bound.Of(gap - tolerance)) : new Outcome(fo, fs, gap, true, gap, true, true, Floor: Bound.Of(gap - tolerance));
        }

        // Where the extrema aren't worked out (a centre on a cone's, cylinder's or torus's axis, whose nearest points are a
        // whole circle), the whole surface's nearest, if inside the face: no point of the face is nearer
        if (!done && Closest(other, c) is { } whole && Inside(other, whole.U, whole.V))
        {
            feet.Add((whole.Foot, whole.U, whole.V));
            done = true;
        }

        // A bound below every point of the other: its whole surface's or curve's distance from the centre, less r
        double lower = Closest(other, c) is { } near ? near.Distance - r : 0;
        double best = limit;
        Foot? onSphere = null, onOther = null;
        foreach (var (foot, u, v) in feet)
        {
            // A foot within the tolerance inside the sphere is a touch, |d - r| apart; further inside, the faces cross
            // (inside, below), found apart
            double d = foot.DistanceTo(c);
            if (d < r - tolerance || d <= 1e-300 || Math.Abs(d - r) >= best - tolerance)
            {
                continue;
            }

            Point3D at = c.Translated(new Vector3D(c, foot) / d * r);
            global::Kerf.Engine.Geometry.ElSLib.Parameters(ball, at, out double su, out double sv);
            (best, onSphere, onOther) = (Math.Abs(d - r), new Foot(Period(su, sphere.U0), sv, at), new Foot(u, v, foot));
        }

        // The other's points inside the ball, if any, are its crossing (looked for after) or a farthest pair, not settled.
        // With its boundary at least the distance found from the sphere, outside the ball, a part of the other inside the
        // ball would hold an extremum of the centre's distance inside the other, which the closed forms give; so it is
        // inside only if such an extremum is, or a vertex of its boundary is (the boundary then all inside)
        bool inside = feet.Any(f => f.Foot.DistanceTo(c) < r - tolerance)
                      || otherShape.SubShapes<Vertex>().Any(v => Tool.Pnt(v).DistanceTo(c) < r - tolerance);
        // Nothing is proved where the closed forms weren't worked out
        bool proven = done && !inside;
        lower = Math.Max(0, Math.Min(best, lower));
        // A whole sphere's every point is r from its centre: its seam and poles are covered as its inside is
        // The centre's extrema are closed forms: proved to the tolerance (decision 2795)
        // Proved, the pair is its nearest foot's (or has none inside both); not proved, the outcome shows no bound: its best
        // may be only the limit (decision 2852, as its review amended)
        Bound floor = proven ? Bound.Of(best - tolerance) : Bound.None;
        return sphereFirst ? new Outcome(onSphere, onOther, best, proven, proven ? best : lower, CoversA: proven, Floor: floor)
                           : new Outcome(onOther, onSphere, best, proven, proven ? best : lower, CoversB: proven, Floor: floor);
    }

    // A curve the search runs along, and the radius of the tube about it: a cylinder's axis over its face's heights, a
    // torus's core circle over its face's turn, an edge's own curve (no tube)
    private sealed class Core
    {
        public required Func<double, Point3D> Point;
        public required double T0, T1, Radius;
        // A bound on the core's speed over [t0, t1]
        public required Func<double, double, double> Speed;
        public required Element Owner;
        public Line3D? Line;
        public Circle3D? Circle;
        // The core's derivative in t and a bound on its second derivative's length, where it is a line or a circle: with
        // them the search bounds below to second order, which a long tangent contact needs (first order, a core that runs
        // flat along the other splits the whole run down to the proof)
        public Func<double, Vector3D>? Tangent;
        public double Bend;

        public static Core? Of(Element e)
        {
            if (!e.IsFace)
            {
                return OfEdge(e);
            }

            switch (e.Analytic?.GetType())
            {
                case SurfaceKind.Cylinder:
                {
                    Cylinder3D cy = e.Analytic.Cylinder();
                    var a = new Vector3D(cy.Axis.Direction);
                    Point3D o = cy.Axis.Origin;
                    return new Core { Point = t => o.Translated(a * t), T0 = e.V0, T1 = e.V1, Radius = cy.Radius, Speed = (_, _) => 1, Owner = e,
                                      Line = new Line3D(o, cy.Axis.Direction), Tangent = _ => a, Bend = 0 };
                }
                case SurfaceKind.Torus:
                {
                    Torus3D to = e.Analytic.Torus();
                    if (to.MinorRadius > to.MajorRadius)
                    {
                        return null;
                    }

                    var circle = new Circle3D(new Frame3D(to.Axis.Origin, to.Axis.Direction, to.XAxis.Direction), to.MajorRadius);
                    return new Core { Point = t => global::Kerf.Engine.Geometry.ElCLib.Value(t, circle), T0 = e.U0, T1 = e.U1, Radius = to.MinorRadius,
                                      Speed = (_, _) => to.MajorRadius, Owner = e, Circle = circle, Tangent = Turning(circle),
                                      Bend = to.MajorRadius };
                }
                default:
                    return null;
            }
        }

        public static Core OfEdge(Element e)
        {
            CurveAdaptorBase c = e.OwnCurve!;
            var core = new Core
            {
                Point = c.Value, T0 = e.U0, T1 = e.U1, Radius = 0, Owner = e,
                Speed = (t0, t1) => e.Over(t0, t1, 0, 0).U,
                Line = c.GetType() == CurveKind.Line ? c.Line() : null,
                Circle = c.GetType() == CurveKind.Circle ? c.Circle() : null,
            };

            // The edge's parameter is the line's or circle's own only if they agree at both ends; else first order only
            Func<double, Point3D>? own = core.Line is { } l ? t => global::Kerf.Engine.Geometry.ElCLib.Value(t, l)
                : core.Circle is { } ci ? t => global::Kerf.Engine.Geometry.ElCLib.Value(t, ci) : null;
            double scale = 1 + core.Point(core.T0).DistanceTo(core.Point(core.T1));
            if (own is not null && own(core.T0).DistanceTo(core.Point(core.T0)) <= 1e-12 * scale
                && own(core.T1).DistanceTo(core.Point(core.T1)) <= 1e-12 * scale)
            {
                if (core.Line is { } line)
                {
                    var d = new Vector3D(line.Direction);
                    core.Tangent = _ => d;
                }
                else
                {
                    core.Tangent = Turning(core.Circle!.Value);
                    core.Bend = core.Circle!.Value.Radius;
                }
            }

            return core;
        }

        private static Func<double, Vector3D> Turning(Circle3D circle) => t =>
        {
            global::Kerf.Engine.Geometry.ElCLib.D1(t, circle, out _, out Vector3D d1);
            return d1;
        };

        // A bound on how far the distance from the other bends down along the core near t: -f'' <= K s^2 + |P''|, with K
        // the other's Bending
        public double? Concave(Element other, in Point3D k, double dLow, double dHigh, double speed) =>
            Tangent is not null && Bending(other, k, dLow, dHigh) is { } bending ? bending * speed * speed + Bend : null;

        // The tube's point nearest a point of the other, at t: the core's point moved r towards it. Whether it is inside the
        // tube's face is for the caller to ask (a core without a tube is all inside)
        public Foot? Surface(double t, in Point3D towards)
        {
            Point3D k = Point(t);
            if (Radius == 0)
            {
                return new Foot(t, 0, k);
            }

            var w = new Vector3D(k, towards);
            double m = w.Magnitude;
            if (m <= 1e-300)
            {
                return null;
            }

            Point3D at = k.Translated(w / m * Radius);
            double u, v;
            SurfaceAdaptorBase s = Owner.Analytic!;
            if (s.GetType() == SurfaceKind.Cylinder)
            {
                global::Kerf.Engine.Geometry.ElSLib.Parameters(s.Cylinder(), at, out u, out v);
            }
            else
            {
                global::Kerf.Engine.Geometry.ElSLib.Parameters(s.Torus(), at, out u, out v);
            }

            return new Foot(Period(u, Owner.U0), s.GetType() == SurfaceKind.Torus ? Period(v, Owner.V0) : v, at);
        }
    }

    // The distance from a point to an element: in closed form for an analytic one; for a plane face, the face's own (its
    // foot if inside it, else its nearest boundary point), which an edge against it needs to be settled. Inside is null where
    // it hasn't been asked: the caller asks only for a foot that would be taken, else puts it by (decision 84201)
    private static (double Distance, Point3D? Foot, double U, double V, bool? Inside)? To(Element x, in Point3D p, PlaneFace? plane,
                                                                                        bool whole = false)
    {
        if (plane is not null)
        {
            return plane.To(p);
        }

        if (!whole && Barrel(x, p) is { } barrel)
        {
            return (barrel.Distance, barrel.Foot, barrel.U, barrel.V, true);
        }

        if (Closest(x, p) is not { } near)
        {
            return null;
        }

        return (near.Distance, near.Foot, near.U, near.V, null);
    }

    // A cylinder's natural face (a hole's, a peg's, a slot's round end): its own distance. Where the point turns inside
    // the face's turn, in the meridian the point's distance from the segment between the heights; elsewhere the nearer
    // of the face's straight sides. The whole surface comes nearer than the face where the nearest is past an end (a
    // tilted peg's end beyond the hole's rim), which would leave the search unsettled. It is smooth but where the two
    // sides are as near (see Bending), and bends down no more than the whole surface
    private static Near? Barrel(Element x, in Point3D p)
    {
        if (x.IsFace && x.Analytic?.GetType() == SurfaceKind.Cone && x.IsNatural && x.U1 - x.U0 >= 2 * Math.PI - 1e-12)
        {
            return Frustum(x, p);
        }

        if (!x.IsFace || x.Analytic?.GetType() != SurfaceKind.Cylinder || !x.IsNatural)
        {
            return null;
        }

        Cylinder3D cy = x.Analytic.Cylinder();
        global::Kerf.Engine.Geometry.ElSLib.Parameters(cy, p, out double pu, out double pv);
        pu = Period(pu, x.U0);
        var (z, radial, rho) = Cylindrical(cy.Axis, p);
        if (x.U1 - x.U0 >= 2 * Math.PI - 1e-12 || pu <= x.U1)
        {
            double zc = Math.Clamp(z, x.V0, x.V1);
            Vector3D dir = rho > 1e-300 ? radial / rho : new Vector3D(cy.XAxis.Direction);
            Point3D f = cy.Axis.Origin.Translated(new Vector3D(cy.Axis.Direction) * zc).Translated(dir * cy.Radius);
            double u = rho > 1e-300 ? pu : x.U0;
            return new Near(Math.Sqrt((rho - cy.Radius) * (rho - cy.Radius) + (z - zc) * (z - zc)), f, u, zc);
        }

        Near? best = null;
        foreach (double side in new[] { x.U0, x.U1 })
        {
            Point3D a = global::Kerf.Engine.Geometry.ElSLib.Value(side, x.V0, cy), b = global::Kerf.Engine.Geometry.ElSLib.Value(side, x.V1, cy);
            var ab = new Vector3D(a, b);
            double length = ab.MagnitudeSquared, t = length > 0 ? Math.Clamp(new Vector3D(a, p).Dot(ab) / length, 0, 1) : 0;
            Point3D f = a.Translated(ab * t);
            double d = f.DistanceTo(p);
            if (best is not { } nb || d < nb.Distance)
            {
                best = new Near(d, f, side, x.V0 + t * (x.V1 - x.V0));
            }
        }

        return best;
    }

    // A cone's face all the way round between two of its lines' parameters: its own distance, in the point's meridian
    // half-plane its distance from the segment of the cone's line between them (the far half-plane's is no nearer). The
    // whole cone runs on past its apex, which a ball over a pointed tip's apex would be measured to
    private static Near Frustum(Element x, in Point3D p)
    {
        Cone3D co = x.Analytic!.Cone();
        var axis = new Axis3D(co.Origin, co.Axis.Direction);
        var (z, radial, rho) = Cylindrical(axis, p);
        Vector3D dir = rho > 1e-300 ? radial / rho : new Vector3D(co.XAxis.Direction);
        (double R, double Z) Meridian(double v)
        {
            var (zz, _, rr) = Cylindrical(axis, global::Kerf.Engine.Geometry.ElSLib.Value(x.U0, v, co));
            return (rr, zz);
        }

        var (a, b) = (Meridian(x.V0), Meridian(x.V1));
        double dr = b.R - a.R, dz = b.Z - a.Z, length = dr * dr + dz * dz;
        double t = length > 0 ? Math.Clamp(((rho - a.R) * dr + (z - a.Z) * dz) / length, 0, 1) : 0;
        double fr = a.R + t * dr, fz = a.Z + t * dz;
        Point3D f = co.Origin.Translated(new Vector3D(co.Axis.Direction) * fz).Translated(dir * fr);
        global::Kerf.Engine.Geometry.ElSLib.Parameters(co, f, out double u, out _);
        return new Near(Math.Sqrt((rho - fr) * (rho - fr) + (z - fz) * (z - fz)), f, rho > 1e-300 ? Period(u, x.U0) : x.U0, x.V0 + t * (x.V1 - x.V0));
    }

    // A plane face's distance from points: the foot's height where it is inside, else the nearest of its edges
    private sealed class PlaneFace
    {
        private readonly Element _face;
        // Each edge: a line's or a circle's own, projected in closed form, else OCCT's extrema (made only for those); the
        // projections allocate nothing, and the face is asked for many points
        private readonly List<(ExtPC? Ext, CurveAdaptorBase Curve, double T0, double T1, Point3D First, Point3D Last)> _edges = [];

        public PlaneFace(Element face, in Shape shape)
        {
            _face = face;
            foreach (Edge e in ShapeCasts.Face(shape).SubShapes<Edge>())
            {
                if (Tool.Degenerated(e))
                {
                    continue;
                }

                var curve = new EdgeCurveAdaptor(e);
                ExtPC? ext = null;
                if (curve.GetType() is not (CurveKind.Line or CurveKind.Circle))
                {
                    ext = new ExtPC();
                    ext.Initialize(e);
                }

                Exploration.Vertices(e, out Vertex v1, out Vertex v2);
                _edges.Add((ext, curve, curve.FirstParameter(), curve.LastParameter(), Tool.Pnt(v1), Tool.Pnt(v2)));
            }
        }

        public (double Distance, Point3D? Foot, double U, double V, bool Inside) To(in Point3D p)
        {
            Near near = Closest(_face, p)!.Value;
            if (Inside(_face, near.U, near.V))
            {
                return (near.Distance, near.Foot, near.U, near.V, true);
            }

            double best = double.PositiveInfinity;
            Point3D foot = near.Foot;
            Vertex at = default;
            bool made = false;
            Point3D from = p;
            foreach (var (ext, curve, t0, t1, first, last) in _edges)
            {
                Keep(first);
                Keep(last);
                if (ext is null)
                {
                    // A line's or a circle's foot, kept where it is inside the edge's run
                    double t = curve.GetType() == CurveKind.Line
                        ? global::Kerf.Engine.Geometry.ElCLib.Parameter(curve.Line(), p)
                        : global::Kerf.Engine.Geometry.ElCLib.InPeriod(global::Kerf.Engine.Geometry.ElCLib.Parameter(curve.Circle(), p), t0, t0 + 2 * Math.PI);
                    if (t >= t0 && t <= t1)
                    {
                        Keep(curve.Value(t));
                    }

                    continue;
                }

                if (!made)
                {
                    (at, made) = (new MakeVertex(p).InternalVertex(), true);
                }

                ext.Perform(at);
                for (int i = 1; ext.IsDone && i <= ext.ExtCount; i++)
                {
                    Keep(ext.Point(i));
                }
            }

            void Keep(Point3D q)
            {
                double d = q.DistanceTo(from);
                if (d < best)
                {
                    (best, foot) = (d, q);
                }
            }

            global::Kerf.Engine.Geometry.ElSLib.Parameters(_face.Analytic!.Plane(), foot, out double u, out double v);
            return (best, foot, u, v, true);
        }
    }

    // Along a core: f(t) = the other's distance from the core's point less the tube's radius, Lipschitz in t at the core's
    // speed. Reached all along the core (a line parallel to a plane or to a cylinder's axis, a circle parallel to a plane or
    // about the other's axis), f is constant, and points along the core are tried for one inside both
    private static Outcome? Along(Core core, Element other, double limit, double tolerance, in Shape otherShape, bool coreFirst)
    {
        // Against a plane face, the face's own distance (its trim): the plane's would be cut by a face that is only near
        PlaneFace? plane = other.Analytic?.GetType() == SurfaceKind.Plane ? new PlaneFace(other, otherShape) : null;
        double best = limit, unsettled = double.PositiveInfinity, setAside = double.PositiveInfinity;
        Foot? onCore = null, onOther = null;

        bool tightening = false;
        bool Try(double t, out double f, out Point3D? footAt, bool whole = false)
        {
            f = double.NaN;
            footAt = null;
            Point3D k = core.Point(t);
            if (To(other, k, whole ? null : plane, whole) is not var (d, foot, u, v, inside) || foot is not { } fp)
            {
                return false;
            }

            f = d - core.Radius;
            footAt = fp;
            // The tube's point r towards the foot is on the tube only where the foot is square to the core (as at a least
            // inside the core's run, not at its end): elsewhere f bounds the pair below but isn't one
            bool nearer = !tightening && f < best - tolerance;
            // On a face that is its parameters' box the side costs less than the rest, so it is asked first there
            if (nearer && inside is null && other.IsNatural)
            {
                inside = Inside(other, u, v);
            }

            Foot? onTube = nearer && inside != false ? core.Surface(t, fp) : null;
            bool offTube = inside == true && onTube is { } side && core.Radius != 0 && core.Owner.IsNatural && !Inside(core.Owner, side.U, side.V);
            bool pair = !offTube && onTube is { } at && f >= -tolerance
                        && (core.Radius == 0 || Closest(core.Owner, at.Point) is { } back && back.Distance <= tolerance);
            // The sides last, as they cost the most (decision 84201). The tube's point is put by only where the other's is
            // inside, as it was classified only there: until the tube's face remembers all it is to, that is asked
            bool asked = pair || (onTube is not null && core.Radius != 0 && !core.Owner.RemembersAll);
            if (!asked && inside is null)
            {
                PutBy(other, u, v);
            }

            if (asked && (inside ?? Inside(other, u, v)) && onTube is { } tube)
            {
                if (!pair)
                {
                    PutBy(core.Owner, tube.U, tube.V);
                }
                else if (core.Radius == 0 || Inside(core.Owner, tube.U, tube.V))
                {
                    (best, onCore, onOther) = (Math.Max(0, f), tube, new Foot(u, v, fp));
                }
            }

            return true;
        }

        double floor = 0;
        if (Constant(core, other))
        {
            // The whole surface's distance is the same all along: its value, a bound below the face's, and points along the
            // core tried for a pair inside both
            if (!Try(0.5 * (core.T0 + core.T1), out double f0, out _, whole: true))
            {
                return null;
            }

            for (int i = 0; i <= 32 && onCore is null; i++)
            {
                Try(core.T0 + (core.T1 - core.T0) * i / 32, out _, out _, whole: true);
            }

            if (f0 < -tolerance && plane is null)
            {
                return null;
            }

            floor = Math.Max(0, f0);
            if (floor >= best - Math.Max(tolerance, Share * best))
            {
                return Done(true, floor, floor);
            }

            // Not settled by the whole surface (a cap's plane passing through the other, whose face doesn't): searched
            // as any other, the whole's distance a floor under every box
        }

        var boxes = new PriorityQueue<(double T0, double T1), double>();
        boxes.Enqueue((core.T0, core.T1), 0.0);
        var parked = new List<(double T0, double T1, double Lower)>();
        int count = 0, budget = 20000;
        while (boxes.TryDequeue(out var box, out double below))
        {
            double proof = tightening ? tolerance : Math.Max(tolerance, Share * best);
            if (below >= best - proof)
            {
                if (tightening)
                {
                    setAside = Math.Min(setAside, below);
                    break;
                }

                // Settled to the share: the boxes within the tolerance of the nearest found are divided on, to the
                // tolerance, for what that proves, nothing nearer looked for (decision 2854)
                (tightening, budget) = (true, count + TightenBudget + count);
                boxes.Enqueue(box, below);
                foreach (var (t0, t1, low) in parked)
                {
                    boxes.Enqueue((t0, t1), low);
                }

                continue;
            }

            if (++count > budget)
            {
                if (tightening)
                {
                    setAside = Math.Min(setAside, below);
                }
                else
                {
                    unsettled = Math.Min(unsettled, below);
                }

                break;
            }

            double c = 0.5 * (box.T0 + box.T1), h = 0.5 * (box.T1 - box.T0);
            if (!Try(c, out double f, out Point3D? foot) || (f < -tolerance && core.Radius > 0))
            {
                if (tightening)
                {
                    // Left as it was: its parent's bound holds for it
                    setAside = Math.Min(setAside, below);
                    continue;
                }

                // The other comes inside the tube: crossing it, or within it, which this form doesn't settle
                return null;
            }

            double speed = core.Speed(box.T0, box.T1);
            double lower = f - speed * h;
            if (plane is null && core.Tangent is not null && foot is { } fp && f + core.Radius is var d && d > 0)
            {
                // Second order: f(c + e) >= f(c) + f'(c) e - M e^2 / 2 over |e| <= h, with f'(c) the unit normal's part of
                // the core's tangent
                Point3D k = core.Point(c);
                if (core.Concave(other, k, d - speed * h, d + speed * h, speed) is { } m)
                {
                    double slope = new Vector3D(fp, k).Dot(core.Tangent(c)) / d;
                    lower = Math.Max(lower, f - Math.Abs(slope) * h - 0.5 * m * h * h);
                }
            }

            lower = Math.Max(Math.Max(below, floor), lower);
            if (lower >= best - proof)
            {
                if (!tightening && lower < best - tolerance)
                {
                    parked.Add((box.T0, box.T1, lower));
                }
                else
                {
                    setAside = Math.Min(setAside, lower);
                }

                continue;
            }

            if (h <= 1e-15 * (1 + Math.Abs(c)))
            {
                if (tightening)
                {
                    setAside = Math.Min(setAside, lower);
                }
                else
                {
                    unsettled = Math.Min(unsettled, lower);
                }

                continue;
            }

            boxes.Enqueue((box.T0, c), lower);
            boxes.Enqueue((c, box.T1), lower);
        }

        // Boxes parked and never divided again (the settling stopped short): their bounds hold as they are
        if (!tightening)
        {
            foreach (var (_, _, low) in parked)
            {
                setAside = Math.Min(setAside, low);
            }
        }

        return Done(unsettled >= best - Math.Max(tolerance, Share * best), Math.Max(0, Math.Min(unsettled, best)),
                    Math.Max(0, Math.Min(setAside, unsettled)));

        // Its bounds are the whole other's distance (or the face's own, its boundary too) from every point within r of
        // the core's whole run: the proof covers both, boundaries and all (decision 2729); its boxes' least bound is its
        // floor (decision 2853)
        Outcome Done(bool proven, double lowerBound, double least) => coreFirst
            ? new Outcome(onCore, onOther, best, proven, proven ? best : lowerBound, proven, proven, Floor: Bound.Of(least))
            : new Outcome(onOther, onCore, best, proven, proven ? best : lowerBound, proven, proven, Floor: Bound.Of(least));
    }

    // Whether the other's distance from the core's points is the same all along the core
    private static bool Constant(Core core, Element other)
    {
        const double parallel = 1e-12;
        SurfaceAdaptorBase? s = other.IsFace ? other.Analytic : null;
        if (core.Line is { } line)
        {
            var d = new Vector3D(line.Direction);
            return s?.GetType() switch
            {
                SurfaceKind.Plane => Math.Abs(d.Dot(new Vector3D(s.Plane().Axis.Direction))) < parallel,
                SurfaceKind.Cylinder => Math.Abs(Math.Abs(d.Dot(new Vector3D(s.Cylinder().Axis.Direction))) - 1) < parallel,
                SurfaceKind.Cone => AlongGenerator(core, line, other),
                _ => false,
            };
        }

        if (core.Circle is { } circle && s is not null)
        {
            var n = new Vector3D(circle.Axis.Direction);
            Axis3D? axis = s.GetType() switch
            {
                SurfaceKind.Plane => s.Plane().Axis,
                SurfaceKind.Cylinder => s.Cylinder().Axis,
                SurfaceKind.Cone => s.Cone().Axis,
                SurfaceKind.Torus => s.Torus().Axis,
                SurfaceKind.Sphere => new Axis3D(s.Sphere().Origin, circle.Axis.Direction),
                _ => null,
            };
            if (axis is not { } ax || Math.Abs(Math.Abs(n.Dot(new Vector3D(ax.Direction))) - 1) > parallel)
            {
                return false;
            }

            // A plane parallel to the circle, or a surface turned about the circle's own axis
            return s.GetType() == SurfaceKind.Plane || Cylindrical(ax, circle.Origin).Rho < 1e-12 * (1 + circle.Radius);
        }

        return false;
    }

    // A line in a plane through a cone's axis, at the cone's angle to it (a cone's seam inside a coaxial cone: a taper in
    // its taper, a pointed pin in its drill's point): in the meridian it runs along the generator, its distance from the
    // cone the same all along, so long as it keeps to one side of the axis; checked at its ends and middle as well
    private static bool AlongGenerator(Core core, Line3D line, Element cone)
    {
        Cone3D co = cone.Analytic!.Cone();
        var a = new Vector3D(co.Axis.Direction);
        var d = new Vector3D(line.Direction);
        var offAxis = new Vector3D(co.Origin, line.Origin);
        if (Math.Abs(d.Cross(a).Dot(offAxis)) > 1e-12 * (1 + offAxis.Magnitude)
            || Math.Abs(Math.Abs(d.Dot(a)) - Math.Cos(co.SemiAngle.Radians)) > 1e-12)
        {
            return false;
        }

        double f0 = Closest(cone, core.Point(core.T0))!.Value.Distance, f1 = Closest(cone, core.Point(core.T1))!.Value.Distance,
               fm = Closest(cone, core.Point(0.5 * (core.T0 + core.T1)))!.Value.Distance;
        double scale = 1e-9 * (1 + Math.Abs(f0));
        var (_, r0, rho0) = Cylindrical(co.Axis, core.Point(core.T0));
        var (_, r1, rho1) = Cylindrical(co.Axis, core.Point(core.T1));
        return Math.Abs(f1 - f0) < scale && Math.Abs(fm - f0) < scale && rho0 > 0 && rho1 > 0 && r0.Dot(r1) > 0;
    }

    // Two cylinders: their sides are at least as far apart as their axes' segments less both radii (or, one inside the
    // other's, the larger radius less the smaller and the axes' distance), reached along the segments' common
    // perpendicular where it meets both inside them; elsewhere a nearest pair inside both can't be
    private static Outcome? Cylinders(Element a, Element b, double limit, double tolerance)
    {
        Cylinder3D ca = a.Analytic!.Cylinder(), cb = b.Analytic!.Cylinder();
        var da = new Vector3D(ca.Axis.Direction);
        var db = new Vector3D(cb.Axis.Direction);
        Point3D oa = ca.Axis.Origin, ob = cb.Axis.Origin;
        bool parallel = Math.Abs(Math.Abs(da.Dot(db)) - 1) < 1e-12;
        double best = limit;
        Foot? fa = null, fb = null;

        // A pair at axis parameters (ta, tb) along the line between those axis points, inside both faces
        void Try(double ta, double tb, bool nested)
        {
            Point3D pa = oa.Translated(da * ta), pb = ob.Translated(db * tb);
            var w = new Vector3D(pa, pb);
            double m = w.Magnitude;
            Vector3D e = m > 1e-300 ? w / m : new Vector3D(ca.XAxis.Direction);
            // Outside each other: A's point towards B, B's towards A. One inside the other: both on the side the inner's
            // axis is off the outer's (any side, coaxial)
            (Point3D qa, Point3D qb) = !nested ? (pa.Translated(e * ca.Radius), pb.Translated(e * -cb.Radius))
                : ca.Radius >= cb.Radius ? (pa.Translated(e * ca.Radius), pb.Translated(e * cb.Radius))
                : (pa.Translated(e * -ca.Radius), pb.Translated(e * -cb.Radius));

            double d = qa.DistanceTo(qb);
            global::Kerf.Engine.Geometry.ElSLib.Parameters(ca, qa, out double ua, out double va);
            global::Kerf.Engine.Geometry.ElSLib.Parameters(cb, qb, out double ub, out double vb);
            if (d < best - tolerance && Inside(a, ua, va) && Inside(b, ub, vb))
            {
                (best, fa, fb) = (d, new Foot(Period(ua, a.U0), va, qa), new Foot(Period(ub, b.U0), vb, qb));
            }
        }

        if (parallel)
        {
            double axes = Cylindrical(ca.Axis, ob).Rho;
            double outside = axes - ca.Radius - cb.Radius, inside = Math.Abs(ca.Radius - cb.Radius) - axes;
            if (outside < -tolerance && inside < -tolerance)
            {
                // The sides cross: the crossing is looked for after
                return null;
            }

            bool nested = inside >= -tolerance;
            double low = Math.Max(0, nested ? inside : outside);
            // B's heights along A's axis, against A's own: points of the overlap tried for a pair inside both
            double b0 = new Vector3D(oa, ob.Translated(db * b.V0)).Dot(da), b1 = new Vector3D(oa, ob.Translated(db * b.V1)).Dot(da);
            double lo = Math.Max(a.V0, Math.Min(b0, b1)), hi = Math.Min(a.V1, Math.Max(b0, b1));
            for (int i = 0; i <= 16 && fa is null && hi >= lo; i++)
            {
                double ta = lo + (hi - lo) * i / 16;
                double tb = new Vector3D(ob, oa.Translated(da * ta)).Dot(db);
                Try(ta, tb, nested);
            }

            bool proven = low >= best - Math.Max(tolerance, Share * best) || hi < lo;
            // Proved to how far the pair found is above the closed form's bound (decision 2795)
            return new Outcome(fa, fb, best, proven, proven ? best : low, Floor: Bound.Of(hi < lo ? best - tolerance : Math.Min(best - tolerance, low)));
        }

        // Skew: the common perpendicular of the axes, at parameters (ta, tb)
        var w0 = new Vector3D(ob, oa);
        double bdot = da.Dot(db), dd = da.Dot(w0), ee = db.Dot(w0), den = 1 - bdot * bdot;
        double tA = (bdot * ee - dd) / den, tB = (ee - bdot * dd) / den;
        bool within = tA >= a.V0 && tA <= a.V1 && tB >= b.V0 && tB <= b.V1;
        double lines = oa.Translated(da * tA).DistanceTo(ob.Translated(db * tB));
        double lower = lines - ca.Radius - cb.Radius;
        if (lower < -tolerance)
        {
            // The sides cross (the crossing is looked for after) or one runs inside the other, which this doesn't settle
            return null;
        }

        if (within)
        {
            Try(tA, tB, nested: false);
        }

        // The sides' nearest pair inside both is on the common perpendicular; off it, a boundary's (the edges')
        bool settled = !within || fa is not null || Math.Max(0, lower) >= best - Math.Max(tolerance, Share * best);
        return new Outcome(fa, fb, best, settled, settled ? best : Math.Max(0, lower),
                           Floor: Bound.Of(!within || fa is not null ? best - tolerance : Math.Min(best - tolerance, Math.Max(0, lower))));
    }

    // Decision 84205: two cylinders whose axes aren't parallel. A nearest pair inside both faces, apart, is square to both
    // sides, so its line meets both axes and is square to them: the axes' common perpendicular, where each side has two
    // points. A pair that touches inside both is on the curve the whole sides cross in. A piece of that curve either leaves
    // one of the faces, through its boundary, which is measured apart, or is inside both all round. The thinner cylinder's
    // line nearest the other's axis meets every piece, so where neither of its two crossings is inside both faces no piece
    // is. Null where one is, for the search to find the crossing, and for a face of more than one turn: Inside takes a foot
    // into its first turn only, so one inside a later turn would read as outside
    private static Outcome? SkewCylinders(Element a, Element b, double limit, double tolerance)
    {
        if (IsWound(a) || IsWound(b))
        {
            return null;
        }

        Cylinder3D ca = a.Analytic!.Cylinder(), cb = b.Analytic!.Cylinder();
        var da = new Vector3D(ca.Axis.Direction);
        var db = new Vector3D(cb.Axis.Direction);
        Vector3D across = da.Cross(db);
        double sine = across.Magnitude;
        // Nearly parallel, the perpendicular's place along the axes is lost to rounding
        if (sine < 1e-4)
        {
            return null;
        }

        Point3D oa = ca.Axis.Origin, ob = cb.Axis.Origin;
        Vector3D n = across / sine;
        var between = new Vector3D(oa, ob);
        Point3D pa = oa.Translated(da * (between.Cross(db).Dot(n) / sine)), pb = ob.Translated(db * (between.Cross(da).Dot(n) / sine));
        double offset = between.Dot(n);

        (double U, double V, bool Inside) On(Element x, in Cylinder3D c, in Point3D p)
        {
            global::Kerf.Engine.Geometry.ElSLib.Parameters(c, p, out double u, out double v);
            return (Period(u, x.U0), v, Inside(x, u, v));
        }

        if (Math.Abs(offset) <= ca.Radius + cb.Radius + tolerance)
        {
            // The thinner's line nearest the other's axis, against the other's side
            bool isAThinner = ca.Radius <= cb.Radius;
            (Cylinder3D thin, Cylinder3D wide) = isAThinner ? (ca, cb) : (cb, ca);
            (Point3D start, Vector3D along) = isAThinner ? (pa, da) : (pb, db);
            double towards = isAThinner ? offset : -offset;
            start = start.Translated(n * (towards >= 0 ? thin.Radius : -thin.Radius));
            double aside = Math.Abs(towards) - thin.Radius;
            double half = Math.Sqrt(Math.Max(0, wide.Radius * wide.Radius - aside * aside)) / sine;
            foreach (double t in (ReadOnlySpan<double>)[-half, half])
            {
                Point3D at = start.Translated(along * t);
                if (On(a, ca, at).Inside && On(b, cb, at).Inside)
                {
                    return null;
                }
            }
        }

        double best = limit;
        Foot? fa = null, fb = null;
        foreach (double ea in (ReadOnlySpan<double>)[1, -1])
        {
            foreach (double eb in (ReadOnlySpan<double>)[1, -1])
            {
                Point3D qa = pa.Translated(n * (ea * ca.Radius)), qb = pb.Translated(n * (eb * cb.Radius));
                double d = qa.DistanceTo(qb);
                if (d < best - tolerance && On(a, ca, qa) is (var ua, var va, true) && On(b, cb, qb) is (var ub, var vb, true))
                {
                    (best, fa, fb) = (d, new Foot(ua, va, qa), new Foot(ub, vb, qb));
                }
            }
        }

        return IsSideUndecided(a, b) ? null : new Outcome(fa, fb, best, true, best, Floor: Bound.Of(best - tolerance));
    }

    // Whether a face goes round its axis more than once (a whole turn, to rounding, isn't more)
    private static bool IsWound(Element x) => x.U1 - x.U0 > 2 * Math.PI + 1e-12 * (1 + Math.Abs(x.U0) + Math.Abs(x.U1));

    // Two surfaces turned about one axis (cylinders and cones): their profiles in the meridian are segments, whose distance
    // is theirs, reached all the way round where their turns overlap
    private static Func<double, double, Outcome>? Coaxial(Element a, Element b)
    {
        if (!a.IsFace || !b.IsFace || Profile(a) is not var (axisA, pa0, pa1) || Profile(b) is not var (axisB, pb0, pb1))
        {
            return null;
        }

        var da = new Vector3D(axisA.Direction);
        if (Math.Abs(Math.Abs(da.Dot(new Vector3D(axisB.Direction))) - 1) > 1e-12 || Cylindrical(axisA, axisB.Origin).Rho > 1e-12 * (1 + pa0.R))
        {
            return null;
        }

        // B's profile in A's meridian frame (heights along A's axis from its location)
        double shift = new Vector3D(axisA.Origin, axisB.Origin).Dot(da);
        double sign = da.Dot(new Vector3D(axisB.Direction)) > 0 ? 1 : -1;
        (double R, double Z) qb0 = (pb0.R, shift + sign * pb0.Z), qb1 = (pb1.R, shift + sign * pb1.Z);
        return (limit, tolerance) =>
        {
            var (d, x, y) = Segments((pa0.R, pa0.Z), (pa1.R, pa1.Z), qb0, qb1);
            double best = limit;
            Foot? fa = null, fb = null;
            // Turned to an angle both faces hold: the points in 3D, inside both
            for (int i = 0; i <= 16 && fa is null; i++)
            {
                double angle = a.U0 + (a.U1 - a.U0) * i / 16;
                Point3D pa = Turned(a, x, angle), pb = Turned(a, y, angle);
                if (Param(a, pa) is var (ua, va) && Param(b, pb) is var (ub, vb) && Inside(a, ua, va) && Inside(b, ub, vb) && d < best - tolerance)
                {
                    (best, fa, fb) = (d, new Foot(Period(ua, a.U0), va, pa), new Foot(Period(ub, b.U0), vb, pb));
                }
            }

            bool proven = d >= best - Math.Max(tolerance, Share * best);
            // The segments' distance is the pair's in closed form (decision 2795)
            return new Outcome(fa, fb, best, proven, proven ? best : d, Floor: Bound.Of(Math.Min(best - tolerance, d)));
        };
    }

    // A cylinder's or a cone's face as a segment in its meridian: (radius, height along its axis) at its v's ends
    private static (Axis3D Axis, (double R, double Z) P0, (double R, double Z) P1)? Profile(Element e)
    {
        SurfaceAdaptorBase s = e.Analytic!;
        switch (s.GetType())
        {
            case SurfaceKind.Cylinder:
            {
                Cylinder3D cy = s.Cylinder();
                return (cy.Axis, (cy.Radius, e.V0), (cy.Radius, e.V1));
            }
            case SurfaceKind.Cone:
            {
                Cone3D co = s.Cone();
                double sa = Math.Sin(co.SemiAngle.Radians), ca = Math.Cos(co.SemiAngle.Radians);
                var axis = new Axis3D(co.Origin, co.Axis.Direction);
                return (axis, (co.ReferenceRadius + e.V0 * sa, e.V0 * ca), (co.ReferenceRadius + e.V1 * sa, e.V1 * ca));
            }
            default:
                return null;
        }
    }

    // A meridian point of A's frame turned to an angle about A's axis
    private static Point3D Turned(Element a, (double R, double Z) q, double angle)
    {
        SurfaceAdaptorBase s = a.Analytic!;
        (Axis3D axis, Direction3D x, Direction3D y) = s.GetType() == SurfaceKind.Cylinder
            ? (s.Cylinder().Axis, s.Cylinder().XAxis.Direction, s.Cylinder().YAxis.Direction)
            : (new Axis3D(s.Cone().Origin, s.Cone().Axis.Direction), s.Cone().XAxis.Direction, s.Cone().YAxis.Direction);
        Vector3D radial = new Vector3D(x) * Math.Cos(angle) + new Vector3D(y) * Math.Sin(angle);
        return axis.Origin.Translated(new Vector3D(axis.Direction) * q.Z).Translated(radial * q.R);
    }

    private static (double U, double V)? Param(Element e, in Point3D p)
    {
        double u, v;
        SurfaceAdaptorBase s = e.Analytic!;
        switch (s.GetType())
        {
            case SurfaceKind.Cylinder:
                global::Kerf.Engine.Geometry.ElSLib.Parameters(s.Cylinder(), p, out u, out v);
                return (u, v);
            case SurfaceKind.Cone:
                global::Kerf.Engine.Geometry.ElSLib.Parameters(s.Cone(), p, out u, out v);
                return (u, v);
            default:
                return null;
        }
    }

    // The distance between two segments in the plane and their nearest points
    private static (double D, (double R, double Z) X, (double R, double Z) Y) Segments((double R, double Z) p0, (double R, double Z) p1,
                                                                                (double R, double Z) q0, (double R, double Z) q1)
    {
        static ((double, double), double) Foot((double R, double Z) a, (double R, double Z) b, (double R, double Z) p)
        {
            double dx = b.R - a.R, dz = b.Z - a.Z, len = dx * dx + dz * dz;
            double t = len > 0 ? Math.Clamp(((p.R - a.R) * dx + (p.Z - a.Z) * dz) / len, 0, 1) : 0;
            (double, double) f = (a.R + t * dx, a.Z + t * dz);
            return (f, Math.Sqrt((f.Item1 - p.R) * (f.Item1 - p.R) + (f.Item2 - p.Z) * (f.Item2 - p.Z)));
        }

        // Crossing segments are no distance apart; otherwise the nearest pair has an end of one
        double cross(double ax, double az, double bx, double bz) => ax * bz - az * bx;
        double d1 = cross(p1.R - p0.R, p1.Z - p0.Z, q0.R - p0.R, q0.Z - p0.Z), d2 = cross(p1.R - p0.R, p1.Z - p0.Z, q1.R - p0.R, q1.Z - p0.Z);
        double d3 = cross(q1.R - q0.R, q1.Z - q0.Z, p0.R - q0.R, p0.Z - q0.Z), d4 = cross(q1.R - q0.R, q1.Z - q0.Z, p1.R - q0.R, p1.Z - q0.Z);
        if (d1 * d2 < 0 && d3 * d4 < 0)
        {
            double t = d3 / (d3 - d4);
            (double, double) x = (p0.R + t * (p1.R - p0.R), p0.Z + t * (p1.Z - p0.Z));
            return (0, x, x);
        }

        var best = (D: double.PositiveInfinity, X: p0, Y: q0);
        foreach (var (pt, onP) in new[] { (q0, true), (q1, true), (p0, false), (p1, false) })
        {
            var (f, d) = onP ? Foot(p0, p1, pt) : Foot(q0, q1, pt);
            if (d < best.D)
            {
                best = onP ? (d, f, pt) : (d, pt, f);
            }
        }

        return best;
    }
}
