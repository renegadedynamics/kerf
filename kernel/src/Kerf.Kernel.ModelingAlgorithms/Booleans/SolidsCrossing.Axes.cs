// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

// Two solids told apart by formula, without sampling (decision 84804): a pin in its hole, on its axis, off it or leaning, or a
// countersunk screw. A line is taken in slabs, between the ends of the faces about it. If in each slab one solid's faces are all
// within a radius of the line and the other's all beyond it, the radius the same or widening evenly, no face of the one meets a
// face of the other there. The first solid is then all within the radius, and that space is all in the second or all out of it,
// which the classifier says at one point of it. Every bound errs towards not proving it, and what isn't proved is sampled
internal sealed partial class SolidsCrossing
{
    // The axes tried for a pair: of a pin and a plate, the first or the second does
    private const int MostAxes = 4;

    // A solid with no more faces than this can have all of them looked at, not only those near the room
    private const int FewFaces = 16;

    /// <summary>Whether it is proved that no point as deep as <paramref name="depth"/> in both lies in the box given, which holds all of both.</summary>
    private bool ApartAboutAnAxis(int i, int j, in Point3D low, in Point3D high, double depth)
    {
        // The solid with fewer faces is tried first as the one within
        if (Faces(i).Length > Faces(j).Length)
        {
            (i, j) = (j, i);
        }
        // A point that deep in both is this far inside both boxes, and so is any other a tenth of the depth from it: none is
        // missed for being where two slabs meet
        var inward = new Vector3D(0.9 * depth, 0.9 * depth, 0.9 * depth);
        var room = new BoundingBox(low + inward, high - inward);
        FaceOf[] nearI = Within(Faces(i), room), nearJ = Within(Faces(j), room);
        if (nearI.Length == 0 || nearJ.Length == 0)
        {
            // All of the room is in that solid, or all out of it. Where that isn't plain, the oriented boxes come next
            Point3D middle = room.Minimum + (room.Maximum - room.Minimum) * 0.5;
            ReadOnlySpan<Vector3D> ways = [new(0, 0, 1), new(1, 0, 0), new(0, 1, 0)];
            return (nearI.Length == 0 && IsOpen(i, middle, ways)) || (nearJ.Length == 0 && IsOpen(j, middle, ways));
        }
        var tried = new List<Line3D>();
        foreach (FaceOf face in nearI.Length <= nearJ.Length ? nearI.Concat(nearJ) : nearJ.Concat(nearI))
        {
            if (face.Axis is not { } axis || tried.Exists(line => Same(line, axis, 1e-3 * depth)))
            {
                continue;
            }
            if (Separates(axis, i, j, nearJ, room, depth) || Separates(axis, j, i, nearI, room, depth))
            {
                return true;
            }
            tried.Add(axis);
            if (tried.Count == MostAxes)
            {
                break;
            }
        }
        return false;
    }

    private static FaceOf[] Within(FaceOf[] faces, in BoundingBox room)
    {
        var near = new List<FaceOf>();
        foreach (FaceOf face in faces)
        {
            if (face.Box.IsEmpty || face.Box.Intersects(room))
            {
                near.Add(face);
            }
        }
        return [.. near];
    }

    private static bool Same(in Line3D a, in Line3D b, double within) =>
        a.Direction.IsParallel(b.Direction, Angle.FromRadians(1e-9)) && a.DistanceTo(b.Origin) <= within;

    private bool Separates(in Line3D axis, int within, int outer, FaceOf[] nearOuter, in BoundingBox room, double depth)
    {
        FaceOf[] inner = Faces(within);
        // Faces of the outer solid that aren't near the room may be on the axis where it is outside the room: there, all are
        // looked at, or nothing is proved
        bool all = !Inside(room, axis, double.MinValue, double.MaxValue, out _);
        if (all)
        {
            nearOuter = Faces(outer);
            if (nearOuter.Length > FewFaces)
            {
                return false;
            }
        }
        // The stretch of the line beside the room, in slabs
        (double start, double end) = Beside(room, axis);
        double corner = Corner(room, axis);
        var about = new About[inner.Length + nearOuter.Length];
        var ends = new List<double> { start, end };
        for (int k = 0; k < about.Length; k++)
        {
            about[k] = (k < inner.Length ? inner[k] : nearOuter[k - inner.Length]).Along(axis);
            foreach (double at in new[] { about[k].From, about[k].To })
            {
                if (about[k].Exact && at > start && at < end)
                {
                    ends.Add(at);
                }
            }
        }
        ends.Sort();
        double thin = 1e-3 * depth, from = start;
        bool known = false;
        for (int n = 1; n < ends.Count; n++)
        {
            double to = ends[n];
            if (to - from < thin && n < ends.Count - 1)
            {
                continue;
            }
            // The least radius, even or widening evenly, that holds the inner solid in the slab
            double first = 0, last = 0;
            bool there = false;
            for (int k = 0; k < inner.Length; k++)
            {
                if (!about[k].Beside(from, to, thin))
                {
                    continue;
                }
                there = true;
                (double a, double b) = about[k].Coaxial ? (about[k].Most(from), about[k].Most(to)) : (about[k].High, about[k].High);
                (first, last) = (Math.Max(first, a), Math.Max(last, b));
                if (!(Math.Min(first, last) < corner))
                {
                    return false;
                }
            }
            if (!there)
            {
                // The inner solid isn't there at all
                (known, from) = (false, to);
                continue;
            }
            // What is known of the last slab holds of this one if no face can be on the line where the two meet
            Point3D begins = axis.Origin + new Vector3D(axis.Direction) * from;
            for (int k = inner.Length; k < about.Length; k++)
            {
                known &= (about[k].Coaxial && about[k].Least(from) > 0) || !nearOuter[k - inner.Length].Reaches(begins);
                if (about[k].Beside(from, to, thin)
                    && !(about[k].Coaxial && about[k].Least(from) >= first && about[k].Least(to) >= last)
                    && !nearOuter[k - inner.Length].Clears(axis, from, to, Math.Max(first, last)))
                {
                    return false;
                }
            }
            // The space held, as far as every face there was looked at, is all in the outer solid or all out of it: as in the last
            // slab unless a face goes through the line between the two, or else as a point of the line there is. The space must
            // be as thick as the depth asked
            double at = 0.5 * (from + to);
            if ((!all && !Inside(room, axis, from, to, out at)) || Math.Min(first, last) < depth
                || (!known && !IsOut(outer, axis.Origin + new Vector3D(axis.Direction) * at, new Vector3D(axis.Direction))))
            {
                return false;
            }
            known = true;
            from = to;
        }
        return true;
    }

    // The middle of what the box holds of the line between the two parameters, if it holds any
    private static bool Inside(in BoundingBox box, in Line3D line, double from, double to, out double middle)
    {
        var along = new Vector3D(line.Direction);
        bool held = Slab(line.Origin.X, along.X, box.Minimum.X, box.Maximum.X) && Slab(line.Origin.Y, along.Y, box.Minimum.Y, box.Maximum.Y)
                    && Slab(line.Origin.Z, along.Z, box.Minimum.Z, box.Maximum.Z) && from < to;
        middle = 0.5 * (from + to);
        return held;

        bool Slab(double at, double by, double low, double high)
        {
            if (Math.Abs(by) < 1e-12)
            {
                return at > low && at < high;
            }
            double a = (low - at) / by, b = (high - at) / by;
            (from, to) = (Math.Max(from, Math.Min(a, b)), Math.Min(to, Math.Max(a, b)));
            return true;
        }
    }

    private static (double From, double To) Beside(in BoundingBox box, in Line3D line)
    {
        var along = new Vector3D(line.Direction);
        Vector3D size = box.Maximum - box.Minimum;
        double middle = (box.Minimum + size * 0.5 - line.Origin).Dot(along);
        double half = 0.5 * (size.X * Math.Abs(along.X) + size.Y * Math.Abs(along.Y) + size.Z * Math.Abs(along.Z));
        return (middle - half, middle + half);
    }

    // Where a face lies about a line: no part of it is beside the line outside From to To, which are its ends if Exact. One about
    // the line, or about an axis along it, is Low to High from it, at From and at To; any other is no further than High
    private readonly record struct About(double From, double To, bool Exact, bool Coaxial, double LowAtFrom, double LowAtTo, double HighAtFrom, double HighAtTo)
    {
        public double High => HighAtFrom;

        // A face across the line is at a slab's end, in none
        public bool Beside(double from, double to, double thin) => !(Math.Min(To, to) - Math.Max(From, from) <= (Exact ? thin : -thin));

        public double Most(double at) => Even(HighAtFrom, HighAtTo, at);

        public double Least(double at) => Even(LowAtFrom, LowAtTo, at);

        private double Even(double a, double b, double at) => To > From ? a + (b - a) * Math.Clamp((at - From) / (To - From), 0, 1) : Math.Max(a, b);
    }

    // Whether it is proved that a ray from the point to beyond the solid comes nowhere near any of its faces: of those along the
    // directions, either way, the one with the fewest boxes in its way. Nothing is counted: a ray that meets a face, or may,
    // proves nothing
    private bool IsOpen(int i, in Point3D point, params ReadOnlySpan<Vector3D> ways)
    {
        FaceOf[] faces = Faces(i);
        double[] spans = _spans[i] ??= Spans(faces);
        if (spans.Length == 0)
        {
            return false;
        }
        Line3D ray = default;
        List<FaceOf>? met = null;
        for (int n = 0; n < 2 * ways.Length; n++)
        {
            Vector3D way = n % 2 == 0 ? ways[n / 2] : -ways[n / 2];
            var inWay = new List<FaceOf>();
            for (int k = 0; k < faces.Length; k++)
            {
                double from = 0, to = double.MaxValue;
                ReadOnlySpan<double> span = spans.AsSpan(6 * k, 6);
                if (Slab(point.X, way.X, span[0], span[1], ref from, ref to) && Slab(point.Y, way.Y, span[2], span[3], ref from, ref to)
                    && Slab(point.Z, way.Z, span[4], span[5], ref from, ref to))
                {
                    inWay.Add(faces[k]);
                }
            }
            if (met is null || inWay.Count < met.Count)
            {
                (met, ray) = (inWay, new Line3D(point, new Direction3D(way)));
            }
        }
        foreach (FaceOf face in met ?? [])
        {
            if (!face.Clears(ray, 0, 1 + point.DistanceTo(face.Box.Minimum) + face.Box.Minimum.DistanceTo(face.Box.Maximum), Clearance))
            {
                return false;
            }
        }
        return met is not null;

        static bool Slab(double at, double by, double low, double high, ref double from, ref double to)
        {
            if (Math.Abs(by) < 1e-12)
            {
                return at >= low && at <= high;
            }
            double a = (low - at) / by, b = (high - at) / by;
            (from, to) = a < b ? (Math.Max(from, a), Math.Min(to, b)) : (Math.Max(from, b), Math.Min(to, a));
            return from <= to;
        }
    }

    // How far from a face a ray must pass to be clear of it
    private const double Clearance = 1e-5;

    // The faces' boxes, wider by the clearance, as numbers; none if one has no end, as then the solid has no beyond
    private static double[] Spans(FaceOf[] faces)
    {
        var spans = new double[6 * faces.Length];
        for (int k = 0; k < faces.Length; k++)
        {
            BoundingBox box = faces[k].Box;
            if (box.IsEmpty || !(box.Minimum.DistanceTo(box.Maximum) < 1e50))
            {
                return [];
            }
            (spans[6 * k], spans[6 * k + 2], spans[6 * k + 4]) = (box.Minimum.X - Clearance, box.Minimum.Y - Clearance, box.Minimum.Z - Clearance);
            (spans[6 * k + 1], spans[6 * k + 3], spans[6 * k + 5]) = (box.Maximum.X + Clearance, box.Maximum.Y + Clearance, box.Maximum.Z + Clearance);
        }
        return spans;
    }

    // The furthest of the box's corners from the line
    private static double Corner(in BoundingBox box, in Line3D line)
    {
        double most = 0;
        for (int k = 0; k < 8; k++)
        {
            most = Math.Max(most, line.DistanceTo(new Point3D((k & 1) == 0 ? box.Minimum.X : box.Maximum.X, (k & 2) == 0 ? box.Minimum.Y : box.Maximum.Y, (k & 4) == 0 ? box.Minimum.Z : box.Maximum.Z)));
        }
        return most;
    }

    // A face, with what is worked out of it once: its box, its surface, its axis and what bounds it
    private sealed class FaceOf(Face face)
    {
        private CurveSurfaceIntersector? _crossed;
        private Surface? _surface;
        private bool _read;
        private Line3D? _axis;
        // Of a cylinder, a cone or a ring: how far the face runs along the axis from its origin, and the radius at each end
        private double _from, _to, _atFrom, _atTo, _leastAtFrom, _leastAtTo;
        private Bound[]? _bounds;
        private Point3D[][]? _loops;

        public BoundingBox Box { get; } = face.BoundsOrThrow(optimal: false);

        public CurveSurfaceIntersector Crossed => _crossed ??= new CurveSurfaceIntersector(face, Tolerances.Linear);

        // The axis of a cylinder, a cone or a ring
        public Line3D? Axis
        {
            get
            {
                Read();
                return _axis;
            }
        }

        /// <summary>Whether the face is flat, with how far from its plane the point is; <see cref="Normal"/> is then the plane's.</summary>
        public bool IsFlat(in Point3D point, out double off)
        {
            Read();
            off = _surface is PlaneSurface plane ? Math.Abs((point - plane.Plane.Origin).Dot(Normal)) : 0;
            return _surface is PlaneSurface;
        }

        public Vector3D Normal => _surface is PlaneSurface plane ? new Vector3D(plane.Plane.Axis.Direction) : default;

        private void Read()
        {
            if (_read)
            {
                return;
            }
            _read = true;
            _surface = Tool.Surface(face);
            switch (_surface)
            {
                case CylindricalSurface or ConicalSurface:
                {
                    FaceSurfaceAdaptor bounded = BooleanVolumes.Bounded(face, out _, out _, out double from, out double to);
                    double sine = 0, cosine = 1, radius;
                    Axis3D axis;
                    if (_surface is ConicalSurface cone)
                    {
                        (sine, cosine, radius, axis) = (Math.Sin(cone.SemiAngle.Radians), Math.Cos(cone.SemiAngle.Radians), cone.ReferenceRadius, cone.Cone.Axis);
                    }
                    else
                    {
                        var cylinder = (CylindricalSurface)_surface;
                        (radius, axis) = (cylinder.Radius, cylinder.Cylinder.Axis);
                    }
                    if (Math.Abs(from) < 1e50 && Math.Abs(to) < 1e50 && radius + from * sine >= -Tolerances.Linear && radius + to * sine >= -Tolerances.Linear)
                    {
                        (_from, _to, _atFrom, _atTo) = (from * cosine, to * cosine, Math.Abs(radius + from * sine), Math.Abs(radius + to * sine));
                        (_leastAtFrom, _leastAtTo) = (_atFrom, _atTo);
                        _axis = new Line3D(axis);
                    }
                    break;
                }
                case ToroidalSurface torus:
                {
                    // The part of the tube the face has: from the angle of its start, a quarter turn at a time
                    BooleanVolumes.Bounded(face, out _, out _, out double from, out double to);
                    double minor = torus.MinorRadius;
                    (double low, double high, double inside, double outside) = (double.MaxValue, double.MinValue, double.MaxValue, double.MinValue);
                    void Take(double v)
                    {
                        (low, high) = (Math.Min(low, minor * Math.Sin(v)), Math.Max(high, minor * Math.Sin(v)));
                        (inside, outside) = (Math.Min(inside, torus.MajorRadius + minor * Math.Cos(v)), Math.Max(outside, torus.MajorRadius + minor * Math.Cos(v)));
                    }
                    if (!(to - from < 7) || !(to >= from))
                    {
                        break;
                    }
                    Take(from);
                    Take(to);
                    for (double v = Math.Ceiling(from / (0.5 * Math.PI)) * 0.5 * Math.PI; v < to; v += 0.5 * Math.PI)
                    {
                        Take(v);
                    }
                    (_from, _to, _atFrom, _atTo, _leastAtFrom, _leastAtTo) = (low, high, outside, outside, inside, inside);
                    _axis = new Line3D(torus.Torus.Axis);
                    break;
                }
            }
        }

        private static readonly Vector3D Near = new(1e-6, 1e-6, 1e-6);

        /// <summary>Whether the face may have the point on it, by its box.</summary>
        public bool Reaches(in Point3D point) => Box.IsEmpty || Box.Intersects(new BoundingBox(point - Near, point + Near));

        /// <summary>Where the face lies about the line.</summary>
        public About Along(in Line3D line)
        {
            Read();
            if (Box.IsEmpty)
            {
                return new About(double.NegativeInfinity, double.PositiveInfinity, false, false, 0, 0, double.PositiveInfinity, double.PositiveInfinity);
            }
            if (_axis is { } axis && axis.Direction.IsParallel(line.Direction, Angle.FromRadians(1e-9)))
            {
                double origin = (axis.Origin - line.Origin).Dot(new Vector3D(line.Direction)), off = line.DistanceTo(axis.Origin);
                return new Vector3D(axis.Direction).Dot(new Vector3D(line.Direction)) > 0
                    ? new About(origin + _from, origin + _to, true, true, _leastAtFrom - off, _leastAtTo - off, _atFrom + off, _atTo + off)
                    : new About(origin - _to, origin - _from, true, true, _leastAtTo - off, _leastAtFrom - off, _atTo + off, _atFrom + off);
            }
            double most = Furthest(line);
            if (_surface is PlaneSurface plane && plane.Plane.Axis.Direction.IsParallel(line.Direction, Angle.FromRadians(1e-9)))
            {
                double at = (plane.Plane.Origin - line.Origin).Dot(new Vector3D(line.Direction));
                return new About(at, at, true, false, 0, 0, most, most);
            }
            (double from, double to) = SolidsCrossing.Beside(Box, line);
            return new About(from, to, false, false, 0, 0, most, most);
        }

        /// <summary>No point of the face is further than this from the line.</summary>
        public double Furthest(in Line3D line)
        {
            Read();
            double corner = Box.IsEmpty ? double.PositiveInfinity : Corner(Box, line);
            // The distance from a line is convex, so it is greatest on a surface's ends, a flat face's edges or the points that
            // hold a spline
            return Math.Min(corner, _surface switch
            {
                CylindricalSurface or ConicalSurface when _axis is { } axis => Math.Max(line.DistanceTo(At(axis, _from)) + _atFrom, line.DistanceTo(At(axis, _to)) + _atTo),
                SphericalSurface sphere => line.DistanceTo(sphere.Sphere.Origin) + sphere.Radius,
                ToroidalSurface torus => line.DistanceTo(torus.Torus.Origin) + torus.MajorRadius + torus.MinorRadius,
                PlaneSurface => FurthestEdge(line),
                BSplineSurface spline => FurthestPole(spline, line),
                _ => corner,
            });
        }

        private double FurthestEdge(in Line3D line)
        {
            double most = 0;
            foreach (Bound bound in Bounds)
            {
                most = Math.Max(most, bound.Furthest(line));
            }
            return most;
        }

        private static double FurthestPole(BSplineSurface spline, in Line3D line)
        {
            double most = 0;
            for (int u = 1; u <= spline.UControlPointCount; u++)
            {
                for (int v = 1; v <= spline.VControlPointCount; v++)
                {
                    most = Math.Max(most, line.DistanceTo(spline.Pole(u, v)));
                }
            }
            return most;
        }

        /// <summary>
        /// Whether no point of the face, beside the line between the two parameters, is proved to be nearer to it than the radius.
        /// </summary>
        public bool Clears(in Line3D line, double from, double to, double radius)
        {
            Read();
            if (Box.IsEmpty)
            {
                return false;
            }
            Point3D centre = Box.Minimum + (Box.Maximum - Box.Minimum) * 0.5;
            if (line.DistanceTo(centre) - 0.5 * Box.Minimum.DistanceTo(Box.Maximum) >= radius)
            {
                return true;
            }
            var along = new Vector3D(line.Direction);
            switch (_surface)
            {
                case PlaneSurface plane:
                    return ClearsPlane(plane, line, along, from, to, radius);
                case SphericalSurface sphere:
                    // Outside it, or, with both ends of the stretch as deep, inside it
                    return line.DistanceTo(sphere.Sphere.Origin) >= sphere.Radius + radius
                           || Math.Max(At(line, from).DistanceTo(sphere.Sphere.Origin), At(line, to).DistanceTo(sphere.Sphere.Origin)) + radius <= sphere.Radius;
                case CylindricalSurface or ConicalSurface or ToroidalSurface when _axis is { } axis:
                {
                    double major = _surface is ToroidalSurface ring ? ring.MajorRadius : 0, minor = _surface is ToroidalSurface tube ? tube.MinorRadius : 0;
                    if (line.DistanceTo(axis) >= (_surface is ToroidalSurface ? major + minor : Math.Max(_atFrom, _atTo)) + radius)
                    {
                        return true;
                    }
                    // Only where the line runs beside the face: a point of the face nearer than the radius has its foot on the line
                    // no further along the axis than the radius times the sine of the angle between them
                    var up = new Vector3D(axis.Direction);
                    double cosine = along.Dot(up), sine = Math.Sqrt(Math.Max(0, 1 - cosine * cosine));
                    if (Math.Abs(cosine) > 0.1)
                    {
                        double origin = (line.Origin - axis.Origin).Dot(up), reach = radius * sine + Tolerances.Linear;
                        double a = (Math.Min(_from, _to) - reach - origin) / cosine, b = (Math.Max(_from, _to) + reach - origin) / cosine;
                        from = Math.Max(from, Math.Min(a, b));
                        to = Math.Min(to, Math.Max(a, b));
                        if (from > to)
                        {
                            return true;
                        }
                    }
                    // Inside a cylinder, a cone or a ring's hole, the distance to the wall is least at an end of the stretch; and it
                    // is no less than from there to the narrowest the face is about its axis
                    double most = Math.Max(axis.DistanceTo(At(line, from)), axis.DistanceTo(At(line, to)));
                    return Math.Min(_leastAtFrom, _leastAtTo) - most >= radius || Math.Min(Room(At(line, from)), Room(At(line, to))) >= radius;

                    double Room(in Point3D p)
                    {
                        double off = axis.DistanceTo(p);
                        switch (_surface)
                        {
                            case CylindricalSurface cylinder:
                                return cylinder.Radius - off;
                            case ConicalSurface cone:
                            {
                                double angle = cone.SemiAngle.Radians, wide = cone.ReferenceRadius + (p - axis.Origin).Dot(up) * Math.Tan(angle);
                                return wide <= 0 ? -1 : (wide - off) * Math.Cos(angle);
                            }
                            default:
                                return major - off - minor;
                        }
                    }
                }
                default:
                    return false;
            }
        }

        private bool ClearsPlane(PlaneSurface plane, in Line3D line, in Vector3D along, double from, double to, double radius)
        {
            var normal = new Vector3D(plane.Plane.Axis.Direction);
            double lean = Math.Abs(along.Dot(normal));
            double first = (At(line, from) - plane.Plane.Origin).Dot(normal), last = (At(line, to) - plane.Plane.Origin).Dot(normal);
            // The stretch all on one side, and as far from the plane
            if (first * last > 0 && Math.Min(Math.Abs(first), Math.Abs(last)) >= radius)
            {
                return true;
            }
            if (lean < 1e-6)
            {
                return false;
            }
            // Where the line goes through the plane. What the plane has within the radius is an ellipse about that: beside another
            // part of the line, or, where no edge of the face comes into it, all in the face or all out of it, as the point is
            double at = from + (to - from) * (first / (first - last)), spread = radius * Math.Sqrt(Math.Max(0, 1 - lean * lean)) / lean;
            if (!double.IsFinite(at))
            {
                return false;
            }
            if (at + spread < from || at - spread > to)
            {
                return true;
            }
            Point3D through = At(line, at);
            foreach (Bound bound in Bounds)
            {
                if (!(bound.Nearest(through) * lean >= radius))
                {
                    return false;
                }
            }
            if (InRoundHole(through) || InStraightHole(through, normal))
            {
                return true;
            }
            Crossed.Perform(new Line3D(through, line.Direction), -1, 1);
            return Crossed.IsDone && Crossed.PntCount == 0;
        }

        // Whether the point, in the plane, is inside a whole circle of the face's boundary that the face is outside of. The face
        // is all on one side of each of its loops, so any other edge that goes beyond the circle says it is outside
        private bool InRoundHole(in Point3D point)
        {
            foreach (Bound hole in Bounds)
            {
                if (!hole.Encircles(point))
                {
                    continue;
                }
                foreach (Bound other in Bounds)
                {
                    if (other.GoesBeyond(hole))
                    {
                        return true;
                    }
                }
                return false;
            }
            return false;
        }

        // Whether the point, in the plane and clear of the face's edges, is inside a loop of straight edges that the face is outside
        // of, as an end of another loop is outside it. A loop goes round a point once or not at all, by the angles its edges take
        private bool InStraightHole(in Point3D point, in Vector3D normal)
        {
            foreach (Point3D[] hole in Loops)
            {
                if (!(Math.Abs(Turns(hole, point, normal)) > 0.9))
                {
                    continue;
                }
                foreach (Point3D[] other in Loops)
                {
                    if (other != hole && Clear(hole, other[0]) && Math.Abs(Turns(hole, other[0], normal)) < 0.1)
                    {
                        return true;
                    }
                }
                // The face's outer boundary goes round it too
            }
            return false;

            static double Turns(Point3D[] loop, in Point3D point, in Vector3D normal)
            {
                double sum = 0;
                Vector3D last = loop[^1] - point;
                foreach (Point3D corner in loop)
                {
                    Vector3D next = corner - point;
                    sum += Math.Atan2(last.Cross(next).Dot(normal), last.Dot(next));
                    last = next;
                }
                return sum / (2 * Math.PI);
            }

            static bool Clear(Point3D[] loop, in Point3D point)
            {
                Point3D last = loop[^1];
                foreach (Point3D corner in loop)
                {
                    if (!(Bound.Between(last, corner, point) > 10 * Tolerances.Linear))
                    {
                        return false;
                    }
                    last = corner;
                }
                return true;
            }
        }

        // The corners of each loop that is all straight edges, each used once
        private Point3D[][] Loops => _loops ??= [.. face.AsShape().SubShapes<Wire>().Select(static wire => Corners(wire)).Where(static loop => loop.Length > 2)];

        private static Point3D[] Corners(Wire wire)
        {
            if (wire.AsShape().Orientation is not (Orientation.Forward or Orientation.Reversed))
            {
                return [];
            }
            var left = new List<(Point3D A, Point3D B)>();
            foreach (Edge edge in wire.AsShape().SubShapes<Edge>())
            {
                if (edge.AsShape().Orientation is not (Orientation.Forward or Orientation.Reversed) || !new Bound(edge).IsStraight(out Point3D a, out Point3D b))
                {
                    return [];
                }
                left.Add((a, b));
            }
            if (left.Count < 3)
            {
                return [];
            }
            // End to end, whichever way each edge runs
            var corners = new List<Point3D> { left[0].A };
            Point3D end = left[0].B;
            left.RemoveAt(0);
            while (left.Count > 0)
            {
                corners.Add(end);
                int next = left.FindIndex(edge => edge.A.DistanceTo(end) < Clearance || edge.B.DistanceTo(end) < Clearance);
                if (next < 0)
                {
                    return [];
                }
                end = left[next].A.DistanceTo(end) < Clearance ? left[next].B : left[next].A;
                left.RemoveAt(next);
            }
            return end.DistanceTo(corners[0]) < Clearance ? [.. corners] : [];
        }

        private static Point3D At(in Line3D line, double parameter) => line.Origin + new Vector3D(line.Direction) * parameter;

        private Bound[] Bounds => _bounds ??= [.. face.AsShape().SubShapes<Edge>().Select(static edge => new Bound(edge))];
    }

    // What holds an edge of a flat face: its two ends, its circle, or its box
    private readonly struct Bound
    {
        private readonly bool _straight, _whole;
        private readonly Point3D _a, _b;
        private readonly double _most, _least;

        public Bound(Edge edge)
        {
            switch (Tool.Curve(edge, out double from, out double to))
            {
                case LineCurve3D line when Math.Abs(from) < 1e50 && Math.Abs(to) < 1e50:
                    (_straight, _a, _b) = (true, line.Evaluate(from), line.Evaluate(to));
                    break;
                case CircleCurve3D circle:
                    (_a, _most, _least) = (circle.Origin, circle.Radius, circle.Radius);
                    // One drawn in the face, with the face on both sides of it, bounds nothing
                    _whole = Math.Abs(to - from) >= 2 * Math.PI - 1e-9 && edge.AsShape().Orientation is (Orientation.Forward or Orientation.Reversed);
                    break;
                case EllipseCurve3D ellipse:
                    (_a, _most, _least) = (ellipse.Origin, ellipse.MajorRadius, ellipse.MinorRadius);
                    break;
                default:
                {
                    BoundingBox box = edge.AsShape().BoundsOrThrow(optimal: false);
                    _a = box.IsEmpty ? default : box.Minimum + (box.Maximum - box.Minimum) * 0.5;
                    _most = box.IsEmpty ? double.PositiveInfinity : 0.5 * box.Minimum.DistanceTo(box.Maximum);
                    break;
                }
            }
        }

        // The point is inside this whole circle, clear of its tolerance
        public bool Encircles(in Point3D point) => _whole && _a.DistanceTo(point) < _least - 10 * Tolerances.Linear;

        // Some of this edge is outside that whole circle
        public bool GoesBeyond(in Bound circle)
        {
            double off = _a.DistanceTo(circle._a), beyond = circle._most + 10 * Tolerances.Linear;
            return _straight ? off > beyond || _b.DistanceTo(circle._a) > beyond : _whole && off + _most > beyond;
        }

        public double Furthest(in Line3D line) => _straight ? Math.Max(line.DistanceTo(_a), line.DistanceTo(_b)) : line.DistanceTo(_a) + _most;

        // No point of the edge is nearer than this to the point, which is in the plane of the edge
        public double Nearest(in Point3D point)
        {
            double off = _a.DistanceTo(point);
            if (!_straight)
            {
                return Math.Max(off - _most, _least - off);
            }
            return Between(_a, _b, point);
        }

        // How far the point is from the straight edge between two others
        public static double Between(in Point3D a, in Point3D b, in Point3D point)
        {
            Vector3D run = b - a;
            double length = run.Dot(run);
            return (length > 0 ? a + run * Math.Clamp((point - a).Dot(run) / length, 0, 1) : a).DistanceTo(point);
        }

        public bool IsStraight(out Point3D a, out Point3D b)
        {
            (a, b) = (_a, _b);
            return _straight;
        }
    }
}
