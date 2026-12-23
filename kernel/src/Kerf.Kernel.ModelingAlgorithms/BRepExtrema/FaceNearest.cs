// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// Kerf (decision 2735): a point's nearest on a face, looked for over the whole face by branch and bound, so that a
/// basin OCCT's sampled extrema step over (Extrema_GenExtPS's grid on a rational surface, or on a revolution touching its
/// axis) is found, and so that what can't be searched is known.
/// </summary>
/// <remarks>
/// <para>
/// The face's parameters are cut into boxes, nearest first, and a box is set aside when no point of it can be nearer
/// than the nearest found by more than the tolerance. The bounds come from the surface's poles (<see cref="PoleBounds"/>):
/// its first and second derivatives over a box. The distance squared, g, over a box of half-widths h about its centre c,
/// is at least g(c) less its gradient times h less half its second derivatives' bound times h squared; and the distance
/// is at least the centre's offset along the normal there less how far the surface can leave its tangent plane in the
/// box. Both close on the distance as the box shrinks, at the rate of h squared, so the search settles near a foot.
/// </para>
/// <para>
/// A revolution of a curve lying in a plane with its axis is searched along the curve alone: turning the point about the
/// axis into the curve's plane, on its side and on the other, gives the two places a parallel can be nearest, so the
/// distance to the surface at parameter v is the distance from one of those two points to the curve's point. Searching
/// the surface instead would meet a whole parallel at one distance when the point is on or near the axis.
/// </para>
/// <para>
/// A trimmed face: a point of the face's parameters outside it isn't a foot. A box all of whose points are nearer than
/// the nearest found so far, which is no further than the face's boundary (its edges are measured first,
/// <see cref="DistanceShapeShape"/>), holds no point of the boundary, so it lies wholly inside the face or wholly
/// outside: its centre tells which, and a box outside is set aside.
/// </para>
/// <para>
/// A surface with a crease inside it (<see cref="Creases"/>, decision 83601): no bound with a second derivative holds in a box
/// across one, which is divided at the crease; and a least point can be on a crease with the distance sloping towards it on
/// both sides, so a box that slopes to one gives way to the crease itself, searched as a box of no width.
/// </para>
/// </remarks>
internal static class FaceNearest
{
    /// <summary>A point of the face and its parameters.</summary>
    internal readonly record struct Foot(double U, double V, Point3D Point, double Distance);

    /// <summary>
    /// What the search found: a point of the face nearer than the limit by more than the tolerance, if any, and whether
    /// none nearer than <see cref="Nearest"/> (or the limit) by more than the tolerance is left; where not,
    /// <see cref="Lower"/> is a bound below the distance from the point to every point of the face left unsearched.
    /// <see cref="OnBoundary"/>: the nearest point not taken because it is on the face's boundary, whose distance is its
    /// edges' (decision 89553), or infinity.
    /// </summary>
    internal readonly record struct Outcome(Foot? Nearest, bool Proven, double Lower, double OnBoundary = double.PositiveInfinity);

    // The most boxes one search divides the face into: a search that settles at all settles in a few hundred, and one
    // that doesn't is near a surface equidistant from the point along a curve (its centre of curvature)
    private const int Budget = 5000;


    /// <summary>
    /// Searches <paramref name="face"/> for a point nearer to <paramref name="point"/> than <paramref name="limit"/>
    /// (a distance already found, to this face or to another sub-shape, and no greater than the distance to the face's
    /// boundary), to within <paramref name="tolerance"/>. The distance from the point to the face's box,
    /// <paramref name="boxDistance"/>, is the bound given where the face's surface can't be searched.
    /// <paramref name="inFace"/>, where given, tells whether a point of the face's parameters is in the face, in place of
    /// the face classifier (whose band and sag can be wider than the search's tolerance near a boundary).
    /// </summary>
    public static Outcome Search(in Face face, in Point3D point, double limit, double tolerance, double boxDistance,
        Func<double, double, Containment>? inFace = null)
    {
        State? search = null;
        try
        {
            Offset? offset = null;
            if (PoleBounds.OfAny(face) is not { } poles)
            {
                // An offset surface is bounded through the surface it is offset from
                if (PoleBounds.OfOffsetBasis(face) is not var (basisPoles, basis, distance))
                {
                    return new Outcome(null, false, Math.Max(0.0, boxDistance));
                }

                Tool.Surface(face, out Placement location);
                (poles, offset) = (basisPoles, new Offset(new TransformedSurface(basis, location.Transform), distance));
            }

            search = new State(face, point, limit, tolerance, poles, offset, inFace, poles.Creases);
            var (dULo, dUHi, dVLo, dVHi) = poles.Domain;
            double slack = 1e-9 * (1 + Math.Max(Math.Abs(search.U1), Math.Abs(search.V1)));
            if (search.U0 < dULo - slack || search.U1 > dUHi + slack || search.V0 < dVLo - slack || search.V1 > dVHi + slack)
            {
                // The face reaches past the poles' knots, where the bounds don't hold
                return new Outcome(null, false, Math.Max(0.0, boxDistance));
            }

            search.Run();
            if (poles.Creases is not null && search.Unsettled < search.Best - tolerance)
            {
                // Not settled: a search that takes no heed of creases can come on a nearer point, which is real, though
                // nothing it proves is
                var careless = new State(face, point, limit, tolerance, poles, offset, inFace, null);
                careless.Run();
                search.OnBoundary = Math.Min(search.OnBoundary, careless.OnBoundary);
                if (careless.Found is not null && careless.Best < search.Best)
                {
                    (search.Best, search.Found) = (careless.Best, careless.Found);
                }
            }

            return new Outcome(search.Found, search.Unsettled >= search.Best - tolerance, Math.Max(0.0, Math.Min(search.Unsettled, search.Best)), search.OnBoundary);
        }
        catch (Exception e) when (Foundation.Refusal.IsFailure(e))
        {
            // A surface that couldn't be evaluated somewhere: nothing more is proved of it, but a point found is real
            return new Outcome(search?.Found, false, Math.Max(0.0, Math.Min(boxDistance, search?.Best ?? double.PositiveInfinity)));
        }
    }

    // The surface an offset face's surface is offset from, placed as the face is, and the offset along its normal
    private sealed record Offset(SurfaceAdaptorBase Basis, double Distance);

    private sealed class State
    {
        private readonly Face _face;
        private readonly FaceSurfaceAdaptor _surface;
        private readonly Point3D _point;
        private readonly double _tolerance;
        private readonly double _faceTolerance;
        private readonly PoleBounds _poles;
        // Where the searched surface is only continuous; null where nowhere
        private readonly Creases? _creases;
        private readonly Offset? _offset;
        // The surface whose distance is searched and bounded: the face's own, or for an offset the surface it is offset from,
        // and how much nearer than that the offset can be (|d|): each offset point is within |d| of its basis point, so no
        // basis point nearer than Best + |d| means no offset point nearer than Best. That settles where the point lies
        // beyond the offset, on its side, where the offset's nearest is the basis's moved along its normal; elsewhere the
        // search doesn't settle, and says so.
        private readonly SurfaceAdaptorBase _searched;
        private readonly double _shift;
        // The searched surface's axis where it is a revolution, whose poles' box holds only its curve
        private readonly Axis3D? _axis;
        private readonly FaceClassifier _classifier = new();
        private readonly Func<double, double, Containment>? _inFace;
        private int _boxes;

        public readonly double U0, U1, V0, V1;

        public double Best;
        public double Unsettled = double.PositiveInfinity;

        /// <summary>The nearest point on the face's boundary (decision 89553), so not kept; infinity where none was met.</summary>
        public double OnBoundary = double.PositiveInfinity;

        // A point nearer than any kept, on the boundary: the edges' distance stands for it, and where it's there only as its
        // side couldn't be told (decision 89555) it is left, not proved further
        private void NoteBoundary(Containment side, double distance)
        {
            if (side == Containment.On)
            {
                OnBoundary = Math.Min(OnBoundary, distance);
                if (_sideUndecided)
                {
                    Unsettled = Math.Min(Unsettled, distance);
                }
            }
        }
        public Foot? Found;

        public State(in Face face, in Point3D point, double limit, double tolerance, PoleBounds poles, Offset? offset,
            Func<double, double, Containment>? inFace, Creases? creases)
        {
            _inFace = inFace;
            _offset = offset;
            _face = face;
            _surface = new FaceSurfaceAdaptor(face, false);
            (_searched, _shift) = offset is null ? (_surface, 0.0) : (offset.Basis, Math.Abs(offset.Distance));
            _axis = _searched.GetType() == SurfaceKind.SurfaceOfRevolution ? _searched.AxeOfRevolution() : null;
            _point = point;
            _tolerance = tolerance;
            _faceTolerance = FootSide.Tolerance(face, _surface);
            _poles = poles;
            _creases = creases;
            Best = limit;
            BrepTools.UVBounds(face, out U0, out U1, out V0, out V1);
        }

        /// <summary>
        /// For a revolution of a curve in a plane with its axis, the parameters u at which the point's two nearest
        /// parallels can be, each with the point turned into the curve's plane; null where the surface isn't such a
        /// revolution, and searched over the face instead.
        /// </summary>
        public List<(double U, Point3D Target)>? Meridians()
        {
            if (_offset is not null || _surface.GetType() != SurfaceKind.SurfaceOfRevolution)
            {
                return null;
            }

            Axis3D axis = _surface.AxeOfRevolution();
            Surface? surface = Tool.Surface(_face, out Placement location);
            if ((surface is TrimmedSurface t ? t.BasisSurface : surface) is not RevolutionSurface revolution
                || Math.Abs(Math.Abs(location.Transform.ScaleFactor) - 1) > 1e-12)
            {
                return null;
            }

            Curve3D curve = revolution.BasisCurve is TrimmedCurve3D trimmed ? trimmed.BasisCurve : revolution.BasisCurve;
            IReadOnlyList<Point3D>? poles = curve switch
            {
                BSplineCurve3D spline => spline.ControlPoints,
                BezierCurve3D bezier => bezier.ControlPoints,
                _ => null,
            };
            if (poles is null)
            {
                return null;
            }

            // The curve's plane: the axis and its pole furthest from it, every pole in it
            Transform3D placing = location.Transform;
            var a = new Vector3D(axis.Direction);
            Vector3D? across = null;
            double furthest = 0, size = 0;
            foreach (Point3D local in poles)
            {
                Point3D pole = local.Transformed(placing);
                var r = new Vector3D(axis.Origin, pole);
                Vector3D off = r - a * r.Dot(a);
                size = Math.Max(size, r.Magnitude);
                if (off.Magnitude > furthest)
                {
                    (furthest, across) = (off.Magnitude, off);
                }
            }

            if (across is not { } e || furthest <= 1e-12 * (1 + size))
            {
                return null;
            }

            e /= furthest;
            Vector3D normal = a.Cross(e);
            foreach (Point3D local in poles)
            {
                if (Math.Abs(new Vector3D(axis.Origin, local.Transformed(placing)).Dot(normal)) > 1e-12 * (1 + size))
                {
                    return null;
                }
            }

            // The point's height and distance from the axis, and its angle from the curve's side of the plane
            var p = new Vector3D(axis.Origin, _point);
            double height = p.Dot(a);
            Vector3D radial = p - a * height;
            double rho = radial.Magnitude;
            Point3D foot = axis.Origin.Translated(a * height);
            bool whole = U1 - U0 >= 2 * Math.PI - 1e-9;
            var branches = new List<(double U, Point3D Target)>();
            if (rho <= 1e-12 * (1 + size))
            {
                // On the axis every parallel is at one distance: any u of the face will do
                branches.Add((0.5 * (U0 + U1), foot));
            }
            else
            {
                double angle = Math.Atan2(e.Cross(radial).Dot(a), e.Dot(radial));
                foreach (var (u, side) in new[] { (angle, 1.0), (angle + Math.PI, -1.0) })
                {
                    double inRange = U0 + Mod(u - U0, 2 * Math.PI);
                    if (whole || inRange <= U1 + 1e-12)
                    {
                        branches.Add((whole ? Math.Clamp(inRange, U0, U1) : inRange, foot.Translated(e * (side * rho))));
                    }
                }
            }

            // The surface's own sense of turning is checked, not assumed: the point's distance from the surface at the
            // branch's u must be its target's from the curve
            double vm = 0.5 * (V0 + V1);
            Point3D onCurve = _surface.Value(0.0, vm);
            foreach (var (u, target) in branches)
            {
                double there = _surface.Value(u, vm).DistanceTo(_point), here = onCurve.DistanceTo(target);
                if (Math.Abs(there - here) > 1e-9 * (1 + size + there))
                {
                    return null;
                }
            }

            return branches;
        }

        private static double Mod(double x, double m) => x - m * Math.Floor(x / m);

        // For a revolution the poles' box holds only its curve, at u = 0: the surface is that box turned about the axis.
        // A point of it is at a height along the axis within the box's corners' heights, and no further from the axis than
        // its furthest corner (the distance from the axis is convex); so the point is at least as far from the surface as,
        // in its own meridian plane, from that band of heights and distances (nearer the axis than the band reaches is
        // taken as part of it). Whatever u the box spans
        private static double OutsideTurned(in Point3D p, in Axis3D axis, in Point3D min, in Point3D max)
        {
            var a = new Vector3D(axis.Direction);
            double low = double.PositiveInfinity, high = double.NegativeInfinity, reach = 0;
            foreach (double x in new[] { min.X, max.X })
            {
                foreach (double y in new[] { min.Y, max.Y })
                {
                    foreach (double z in new[] { min.Z, max.Z })
                    {
                        var r = new Vector3D(axis.Origin, new Point3D(x, y, z));
                        double h = r.Dot(a);
                        (low, high) = (Math.Min(low, h), Math.Max(high, h));
                        reach = Math.Max(reach, Math.Sqrt(Math.Max(0, r.Dot(r) - h * h)));
                    }
                }
            }

            var q = new Vector3D(axis.Origin, p);
            double height = q.Dot(a), rho = Math.Sqrt(Math.Max(0, q.Dot(q) - height * height));
            double along = Math.Max(0, Math.Max(low - height, height - high)), across = Math.Max(0, rho - reach);
            return Math.Sqrt(along * along + across * across);
        }

        // The distance from a point to a box aligned with the axes (nothing inside it)
        private static double Outside(in Point3D p, in Point3D min, in Point3D max)
        {
            double dx = Math.Max(0, Math.Max(min.X - p.X, p.X - max.X)), dy = Math.Max(0, Math.Max(min.Y - p.Y, p.Y - max.Y));
            double dz = Math.Max(0, Math.Max(min.Z - p.Z, p.Z - max.Z));
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }

        /// <summary>The search: along the curve of a revolution where that will do, else over the face.</summary>
        public void Run()
        {
            if (Meridians() is not { } branches)
            {
                OverFace();
                return;
            }

            foreach (var (u, target) in branches)
            {
                AlongMeridian(u, target);
            }
        }

        /// <summary>The search along the curve of a revolution, at the parameter u of one of the point's parallels.</summary>
        public void AlongMeridian(double u, in Point3D target)
        {
            var boxes = new PriorityQueue<(double V0, double V1, PoleBounds.Sizes Sizes, double Length), double>();
            boxes.Enqueue((V0, V1, default, double.NaN), 0.0);
            while (boxes.TryDequeue(out var box, out double below))
            {
                if (below >= Best - _tolerance)
                {
                    return;
                }

                if (++_boxes > Budget)
                {
                    Unsettled = Math.Min(Unsettled, below);
                    return;
                }

                double c = 0.5 * (box.V0 + box.V1), h = 0.5 * (box.V1 - box.V0);
                _surface.D1(0.0, c, out Point3D at, out _, out Vector3D d1);
                var r = new Vector3D(target, at);
                double distance = r.Magnitude;
                double length = box.V1 - box.V0;
                PoleBounds.Sizes sizes;
                double boundedLength, hullDistance = 0;
                if (!(length > box.Length / 4))
                {
                    // The box of the curve's poles cut to the span holds the curve there
                    (sizes, boundedLength) = (_poles.Over(U0, U1, box.V0, box.V1, out var hull), length);
                    hullDistance = hull is var (min, max) ? Outside(target, min, max) : 0;
                }
                else
                {
                    (sizes, boundedLength) = (box.Sizes, box.Length);
                }

                double speed = sizes.V, bend = sizes.VV;
                if (_creases?.InsideV(box.V0, box.V1) is { } crease)
                {
                    // The curve bends sharply inside: nearer than its first derivative and its poles allow it isn't
                    double apart = Math.Max(Math.Max(below, hullDistance), distance - speed * h);
                    if (!double.IsFinite(apart))
                    {
                        Unsettled = 0;
                        return;
                    }

                    if (apart < Best - _tolerance)
                    {
                        AtCorner(u, crease, target);
                        boxes.Enqueue((box.V0, crease, sizes, boundedLength), apart);
                        boxes.Enqueue((crease, box.V1, sizes, boundedLength), apart);
                    }

                    continue;
                }

                // g = |C − T|²: g' = 2 r·C', |g''| ≤ 2 |C'|² + 2 |r| |C''|
                double m = 2 * speed * speed + 2 * (distance + speed * h) * bend;
                double squared = distance * distance - 2 * Math.Abs(r.Dot(d1)) * h - 0.5 * m * h * h;
                double lower = Math.Max(Math.Max(below, hullDistance), Math.Max(distance - speed * h, Math.Sqrt(Math.Max(0, squared))));
                if (!double.IsFinite(lower))
                {
                    Unsettled = 0;
                    return;
                }

                if (distance < Best - _tolerance)
                {
                    Candidate(u, c, distance, u, box.V0, u, box.V1, distance + speed * h < Best);
                }

                // No stationary point of g in the box: the nearest along this parallel's curve isn't inside it
                if (lower >= Best - _tolerance || 2 * Math.Abs(r.Dot(d1)) > m * h)
                {
                    continue;
                }

                // Wholly nearer than the nearest found: inside the face or outside it, as its centre is
                if (distance + speed * h < Best && Side(u, box.V0, u, box.V1, u, c) == Containment.Out)
                {
                    continue;
                }

                if (h <= 1e-15 * (1 + Math.Abs(c)))
                {
                    Unsettled = Math.Min(Unsettled, lower);
                    continue;
                }

                boxes.Enqueue((box.V0, c, sizes, boundedLength), lower);
                boxes.Enqueue((c, box.V1, sizes, boundedLength), lower);
            }
        }

        // A sharp bend of a revolution's curve, along its crease, at the parallel's u: a point, so its distance is its own
        private void AtCorner(double u, double crease, in Point3D target)
        {
            double distance = _surface.Value(0.0, crease).DistanceTo(target);
            if (distance < Best - _tolerance)
            {
                Candidate(u, crease, distance, u, crease, u, crease, false, fixedU: true, fixedV: true);
            }
        }

        /// <summary>The search over the face's parameters.</summary>
        public void OverFace()
        {
            // Each box carries the bounds of the box they were worked out over, which hold over it too: they're worked out
            // again only once a box is a sixteenth of that one's size, as cutting the poles down is most of a box's cost
            var boxes = new PriorityQueue<(double U0, double U1, double V0, double V1, PoleBounds.Sizes Sizes, double Area), double>();
            boxes.Enqueue((U0, U1, V0, V1, default, double.NaN), 0.0);
            while (boxes.TryDequeue(out var box, out double below))
            {
                if (below >= Best + _shift - _tolerance)
                {
                    return;
                }

                if (++_boxes > Budget)
                {
                    Unsettled = Math.Min(Unsettled, below - _shift);
                    return;
                }

                double cu = 0.5 * (box.U0 + box.U1), cv = 0.5 * (box.V0 + box.V1), hu = 0.5 * (box.U1 - box.U0), hv = 0.5 * (box.V1 - box.V0);
                double area = (box.U1 - box.U0) * (box.V1 - box.V0);
                bool alongU = false, alongV = false; // the box is a crease's: of no width in u, or in v
                double? creaseU = null, creaseV = null;
                if (_creases is not null)
                {
                    (alongU, alongV) = (hu == 0, hv == 0);
                    area = (alongU ? 1 : box.U1 - box.U0) * (alongV ? 1 : box.V1 - box.V0);
                    (creaseU, creaseV) = (_creases.InsideU(box.U0, box.U1), _creases.InsideV(box.V0, box.V1));
                }

                PoleBounds.Sizes s;
                double boundedArea, hullDistance = 0;
                if (!(area > box.Area / 16))
                {
                    // Worked out again, with the box of the poles cut to it, which holds the surface (or its basis) there
                    (s, boundedArea) = (_poles.Over(box.U0, box.U1, box.V0, box.V1, out var hull), area);
                    hullDistance = hull is not var (min, max) ? 0
                        : _axis is { } axis ? OutsideTurned(_point, axis, min, max) : Outside(_point, min, max);
                }
                else
                {
                    (s, boundedArea) = (box.Sizes, box.Area);
                }

                // The searched surface's distance at the centre (the basis's, for an offset), and bounds on it
                var (searched, lower, reach, sloping, down) = Plain(cu, cv, hu, hv, s, (creaseU ?? creaseV) is not null);
                lower = Math.Max(below, Math.Max(lower, hullDistance));
                double far = searched + reach;
                if (!double.IsFinite(lower))
                {
                    Unsettled = 0;
                    return;
                }

                double distance = _offset is null ? searched : _surface.Value(cu, cv).DistanceTo(_point);
                if (distance < Best - _tolerance)
                {
                    Candidate(cu, cv, distance, box.U0, box.V0, box.U1, box.V1, _offset is null && far < Best, alongU, alongV);
                }

                if (_offset is not null && searched < Best + _shift - _tolerance)
                {
                    // A basis point nearer than Best + |d|: the offset can't be settled through its basis (the point isn't
                    // beyond the offset on its side), and searching on proves nothing more
                    Unsettled = Math.Min(Unsettled, below - _shift);
                    return;
                }

                // Where the distance slopes all across the box it has no least point inside it, so the face's nearest isn't
                // there: it is a stationary point inside the face, or on the face's boundary, which is no nearer than Best
                if (lower >= Best + _shift - _tolerance || (sloping && _creases is null))
                {
                    continue;
                }

                if (sloping)
                {
                    // Unless it slopes down to a crease, past which it can rise again: the box's least is then on it. A side
                    // that is the face's own end is its boundary
                    double toU = down.U < 0 ? box.U0 : box.U1, toV = down.V < 0 ? box.V0 : box.V1;
                    bool creasedU = down.U != 0 && toU > U0 && toU < U1 && _creases!.AtU(toU);
                    bool creasedV = down.V != 0 && toV > V0 && toV < V1 && _creases!.AtV(toV);
                    if ((down.U == 0 || creasedU) && (down.V == 0 || creasedV))
                    {
                        boxes.Enqueue((creasedU ? toU : box.U0, creasedU ? toU : box.U1, creasedV ? toV : box.V0, creasedV ? toV : box.V1,
                                       s, double.NaN), lower);
                    }

                    continue;
                }

                if (alongU && alongV)
                {
                    // Two creases' crossing, a point: Candidate has taken it if it is inside the face (an offset's points
                    // there are many, so left)
                    Unsettled = _offset is null ? Unsettled : Math.Min(Unsettled, lower - _shift);
                    continue;
                }

                if (_offset is null && far < Best && Side(box.U0, box.V0, box.U1, box.V1, cu, cv) == Containment.Out)
                {
                    continue;
                }

                if (hu <= 1e-15 * (1 + Math.Abs(cu)) && hv <= 1e-15 * (1 + Math.Abs(cv)))
                {
                    Unsettled = Math.Min(Unsettled, lower - _shift);
                    continue;
                }

                // Divided across its longer side, as the surface measures it
                // (at a crease in it, if any)
                if (s.U * hu >= s.V * hv && hu > 1e-15 * (1 + Math.Abs(cu)))
                {
                    cu = creaseU ?? cu;
                    boxes.Enqueue((box.U0, cu, box.V0, box.V1, s, boundedArea), lower);
                    boxes.Enqueue((cu, box.U1, box.V0, box.V1, s, boundedArea), lower);
                }
                else
                {
                    cv = creaseV ?? cv;
                    boxes.Enqueue((box.U0, box.U1, box.V0, cv, s, boundedArea), lower);
                    boxes.Enqueue((box.U0, box.U1, cv, box.V1, s, boundedArea), lower);
                }
            }
        }

        // A box's centre's distance, a bound below its points' distances, and how far they can be beyond the centre's;
        // whether the distance slopes all across the box, and in each parameter it does which way is down
        private (double Distance, double Lower, double Reach, bool Sloping, (int U, int V) Down) Plain(double cu, double cv, double hu, double hv,
            PoleBounds.Sizes s, bool creased)
        {
            _searched.D1(cu, cv, out Point3D at, out Vector3D su, out Vector3D sv);
            var r = new Vector3D(_point, at);
            double distance = r.Magnitude;
            double reach = s.U * hu + s.V * hv;
            double lower = distance - reach;
            if (creased)
            {
                // The second derivatives' bounds don't hold across a crease
                return (distance, lower, reach, false, default);
            }

            // g = |S − P|²: its gradient 2 r·S_u, 2 r·S_v; its second derivatives at most 2 |S_a| |S_b| + 2 |r| |S_ab|
            double far = distance + reach;
            double muu = 2 * s.U * s.U + 2 * far * s.UU, mvv = 2 * s.V * s.V + 2 * far * s.VV, muv = 2 * s.U * s.V + 2 * far * s.UV;
            double squared = distance * distance - 2 * (Math.Abs(r.Dot(su)) * hu + Math.Abs(r.Dot(sv)) * hv)
                             - 0.5 * (muu * hu * hu + 2 * muv * hu * hv + mvv * hv * hv);
            lower = Math.Max(lower, Math.Sqrt(Math.Max(0, squared)));
            // g's gradient changes over the box by at most its second derivatives' bounds times the half-widths
            // (on a box of no width, along a crease, only along it)
            bool slopingU = 2 * Math.Abs(r.Dot(su)) > muu * hu + muv * hv, slopingV = 2 * Math.Abs(r.Dot(sv)) > muv * hu + mvv * hv;
            if (_creases is not null)
            {
                (slopingU, slopingV) = (slopingU && hu > 0, slopingV && hv > 0);
            }

            bool sloping = slopingU || slopingV;
            // The surface leaves its tangent plane at the centre by at most half its second derivatives' bound
            Vector3D normal = su.Cross(sv);
            double length = normal.Magnitude;
            if (length > 1e-300)
            {
                double bend = 0.5 * (s.UU * hu * hu + 2 * s.UV * hu * hv + s.VV * hv * hv);
                lower = Math.Max(lower, Math.Abs(r.Dot(normal)) / length - bend);
            }

            if (lower < Best + _shift - _tolerance && !sloping && Convex(su, sv, s, hu, hv, far))
            {
                // g is convex over the box, so at least its value at any point y of it plus its gradient there times the
                // way to x: from y, the box's own least found by Newton's method, that is close to g's least over the box
                var (yu, yv, _) = Refine(_searched, cu, cv, cu - hu, cu + hu, cv - hv, cv + hv);
                if (_creases is not null)
                {
                    // The derivatives on this side of a crease: the bound is any point's of the box, so one just inside
                    (yu, yv) = (Beside(yu, cu, hu, _creases.AtU(yu)), Beside(yv, cv, hv, _creases.AtV(yv)));
                }

                _searched.D1(yu, yv, out Point3D on, out Vector3D yu1, out Vector3D yv1);
                var ry = new Vector3D(_point, on);
                double g = ry.Dot(ry) - 2 * Math.Abs(ry.Dot(yu1)) * Math.Max(yu - cu + hu, cu + hu - yu)
                           - 2 * Math.Abs(ry.Dot(yv1)) * Math.Max(yv - cv + hv, cv + hv - yv);
                lower = Math.Max(lower, Math.Sqrt(Math.Max(0, g)));
            }

            return (distance, lower, reach, sloping, (slopingU ? -Math.Sign(r.Dot(su)) : 0, slopingV ? -Math.Sign(r.Dot(sv)) : 0));
        }

        // A box's side that is a crease, moved into the box by more than a parameter's rounding (its middle at most)
        private static double Beside(double at, double middle, double half, bool crease)
        {
            double step = Math.Max(1e-9 * half, 1e-14 * (1 + Math.Abs(at)));
            return !crease || half == 0 ? at : step >= half ? middle : at < middle ? at + step : at - step;
        }

        // Whether g = |S - P|^2 is convex over the box: its Hessian, 2 (J^T J + r.S''), has J^T J's least eigenvalue at
        // least the square of the centre's least singular value less how far J can move over the box, and the r.S'' part
        // no larger than |r| times the bounds on the second derivatives
        private static bool Convex(in Vector3D su, in Vector3D sv, PoleBounds.Sizes s, double hu, double hv, double far)
        {
            double e = su.Dot(su), f = su.Dot(sv), g = sv.Dot(sv);
            if (hu == 0 || hv == 0)
            {
                // Along a crease: convex along it is enough
                double speed = Math.Sqrt(hu == 0 ? g : e), bend = hu == 0 ? s.VV : s.UU, turn = bend * (hu + hv);
                return speed > turn && (speed - turn) * (speed - turn) > far * bend;
            }

            double least = 0.5 * (e + g) - Math.Sqrt(0.25 * (e - g) * (e - g) + f * f);
            double sigma = Math.Sqrt(Math.Max(0, least));
            double moveU = s.UU * hu + s.UV * hv, moveV = s.UV * hu + s.VV * hv;
            double move = Math.Sqrt(moveU * moveU + moveV * moveV);
            if (!(sigma > move))
            {
                return false;
            }

            double second = Math.Sqrt(s.UU * s.UU + 2 * s.UV * s.UV + s.VV * s.VV);
            return (sigma - move) * (sigma - move) > far * second;
        }

        // A point nearer than the nearest found: refined by Newton's method, and kept if it's inside the face (a point on
        // its boundary is the edges'). The box the centre is of, and whether all of it is nearer than Best (so on one side
        // of the face), save classifying the centre where a point of the box is known to be outside
        private void Candidate(double u, double v, double distance, double u0, double v0, double u1, double v1, bool wholly,
            bool fixedU = false, bool fixedV = false)
        {
            foreach (var (ku, kv, known) in _classified)
            {
                if (known == Containment.Out && ku >= u0 && ku <= u1 && kv >= v0 && kv <= v1)
                {
                    // A foot outside the face (in a hole) lies in this box: Newton's method would find it again
                    return;
                }
            }

            // On a crease, along it
            var (ru, rv, refined) = fixedU || fixedV
                ? Refine(_surface, u, v, fixedU ? u : U0, fixedU ? u : U1, fixedV ? v : V0, fixedV ? v : V1) : Refine(u, v);
            Containment foot = refined < Best - _tolerance && refined <= distance ? Classify(ru, rv) : Containment.Unknown;
            if (foot == Containment.In)
            {
                (Best, Found) = (refined, new Foot(ru, rv, _surface.Value(ru, rv), refined));
            }
            else if (foot != Containment.Out)
            {
                NoteBoundary(foot, refined);
                Containment centre = wholly ? Side(u0, v0, u1, v1, u, v) : Classify(u, v);
                NoteBoundary(centre, distance);
                if (centre != Containment.In)
                {
                    return;
                }

                // Where Newton's method went outside the face from the centre, the centre is taken to be outside too: the way
                // down from a point inside the face nearer than Best can't cross the boundary, which is no nearer than Best.
                // Only what is found depends on this, not what is proved, which is the bounds' alone
                (Best, Found) = (distance, new Foot(u, v, _surface.Value(u, v), distance));
            }
        }

        // The side of the face a box wholly nearer than Best lies on, which is every point's of it (it holds none of the
        // boundary): a point already classified in it tells, as the foot a search in a hole found does for the boxes
        // about it; else its centre is classified
        private Containment Side(double u0, double v0, double u1, double v1, double cu, double cv)
        {
            foreach (var (u, v, state) in _classified)
            {
                if (u >= u0 && u <= u1 && v >= v0 && v <= v1 && state is Containment.In or Containment.Out)
                {
                    return state;
                }
            }

            return Classify(cu, cv);
        }

        // The points classified so far
        private readonly List<(double U, double V, Containment State)> _classified = [];

        private Containment Classify(double u, double v)
        {
            // A Newton's foot found again from another box is the same point
            foreach (var (ku, kv, known) in _classified)
            {
                if (ku == u && kv == v)
                {
                    return known;
                }
            }

            Containment state = ClassifyOnce(u, v);
            if (_classified.Count < 64)
            {
                _classified.Add((u, v, state));
            }

            return state;
        }

        private Containment ClassifyOnce(double u, double v)
        {
            _natural ??= IsNatural();
            if (_natural.Value)
            {
                double su = 1e-12 * (1 + Math.Abs(U0) + Math.Abs(U1)), sv = 1e-12 * (1 + Math.Abs(V0) + Math.Abs(V1));
                return u > U0 + su && u < U1 - su && v > V0 + sv && v < V1 - sv ? Containment.In : Containment.On;
            }

            if (_inFace is not null)
            {
                return _inFace(u, v);
            }

            // One explorer for the search: it keeps the face's bounds, and each classification starts it again
            _explorer ??= FootSide.Explorer(_face);
            _classifier.Perform(_explorer, new Point2D(u, v), _faceTolerance);
            _sideUndecided |= _classifier.IsUndecided;
            return _classifier.State();
        }

        private bool? _natural;
        private bool _secondDerivatives = true;
        private FaceExplorer? _explorer;
        private bool _sideUndecided; // a point's side of the boundary couldn't be told (decision 89555)

        // Whether the face is the whole of its parameters' box: every edge's curve on it runs along a side of the box (a
        // seam, a pole's degenerate edge or the box's own edge), so a point of the box is inside the face, and the
        // classifier, which is most of a search's cost on such a face, isn't needed
        private bool IsNatural()
        {
            double su = 1e-9 * (1 + Math.Abs(U0) + Math.Abs(U1)), sv = 1e-9 * (1 + Math.Abs(V0) + Math.Abs(V1));
            foreach (Edge edge in _face.SubShapes<Edge>())
            {
                if (Tool.CurveOnSurface(edge, _face, out double first, out double last) is not { } curve)
                {
                    return false;
                }

                bool onU0 = true, onU1 = true, onV0 = true, onV1 = true;
                for (int i = 0; i <= 8; i++)
                {
                    Point2D q = curve.Evaluate(first + (last - first) * i / 8);
                    onU0 &= Math.Abs(q.X - U0) <= su;
                    onU1 &= Math.Abs(q.X - U1) <= su;
                    onV0 &= Math.Abs(q.Y - V0) <= sv;
                    onV1 &= Math.Abs(q.Y - V1) <= sv;
                }

                if (!(onU0 || onU1 || onV0 || onV1))
                {
                    return false;
                }
            }

            return true;
        }

        // Newton's method on the distance squared, kept in the face's parameters' box, each step taken only if nearer
        private (double U, double V, double Distance) Refine(double u, double v) => Refine(_surface, u, v, U0, U1, V0, V1);

        private (double U, double V, double Distance) Refine(SurfaceAdaptorBase surface, double u, double v, double u0, double u1, double v0, double v1)
        {
            double f = surface.Value(u, v).DistanceSquaredTo(_point);
            for (int step = 0; step < 50; step++)
            {
                Point3D at;
                Vector3D su, sv, suu = default, svv = default, suv = default;
                if (_secondDerivatives)
                {
                    try
                    {
                        surface.D2(u, v, out at, out su, out sv, out suu, out svv, out suv);
                    }
                    catch (Exception e) when (Foundation.Refusal.IsFailure(e))
                    {
                        // A surface without second derivatives here (an offset whose basis lacks a third): Gauss-Newton
                        _secondDerivatives = false;
                        surface.D1(u, v, out at, out su, out sv);
                    }
                }
                else
                {
                    surface.D1(u, v, out at, out su, out sv);
                }

                var r = new Vector3D(_point, at);
                double gu = r.Dot(su), gv = r.Dot(sv);
                double huu = su.Dot(su) + r.Dot(suu), hvv = sv.Dot(sv) + r.Dot(svv), huv = su.Dot(sv) + r.Dot(suv);
                double det = huu * hvv - huv * huv, du, dv;
                if (u0 == u1 || v0 == v1)
                {
                    // Along one parameter only (or none): the other's slope and bend are a crease's one side's
                    du = u0 == u1 ? 0 : -gu / (huu > 0 ? huu : Math.Max(1e-300, su.Dot(su)));
                    dv = v0 == v1 ? 0 : -gv / (hvv > 0 ? hvv : Math.Max(1e-300, sv.Dot(sv)));
                }
                else if (det > 0 && huu > 0)
                {
                    (du, dv) = (-(hvv * gu - huv * gv) / det, -(huu * gv - huv * gu) / det);
                }
                else
                {
                    double k = 1 / Math.Max(1e-300, su.Dot(su) + sv.Dot(sv));
                    (du, dv) = (-gu * k, -gv * k);
                }

                double scale = 1, nu = u, nv = v, nf = f;
                for (int halving = 0; halving < 30; halving++)
                {
                    nu = Math.Clamp(u + scale * du, u0, u1);
                    nv = Math.Clamp(v + scale * dv, v0, v1);
                    nf = surface.Value(nu, nv).DistanceSquaredTo(_point);
                    if (nf <= f)
                    {
                        break;
                    }

                    scale /= 2;
                }

                if (!(nf <= f))
                {
                    break;
                }

                bool settled = Math.Abs(nu - u) <= 1e-15 * (1 + Math.Abs(u)) && Math.Abs(nv - v) <= 1e-15 * (1 + Math.Abs(v));
                (u, v, f) = (nu, nv, nf);
                if (settled)
                {
                    break;
                }
            }

            return (u, v, Math.Sqrt(f));
        }
    }
}
