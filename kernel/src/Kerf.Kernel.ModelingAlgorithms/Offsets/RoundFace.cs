// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// A cylinder's, cone's, ball's or ring's face as it lies about its axis: the line or arc that sweeps it, as distance from the axis and
/// place along it. Two about one axis can't meet where those don't (decision 88205), which tells the walls of a turned part, a tube
/// or a bored hole apart without a mesh.
/// </summary>
internal sealed class RoundFace
{
    // An arc is cut in as many chords, each no further from it than its rise; two faces must be this much further apart than could be rounding
    private const int Chords = 16;
    private const double Clear = 1e-5;

    private readonly Point3D _origin;
    private readonly Vector3D _axis;
    private readonly bool _straight, _ball;
    private readonly (double R, double Z)[] _swept;
    private readonly double _rise, _reach;

    private RoundFace(in CoordinateSystem at, bool straight, bool ball, (double R, double Z)[] swept, double rise)
    {
        (_origin, _axis, _straight, _ball, _swept, _rise) = (at.Origin, new Vector3D(at.ZDirection), straight, ball, swept, rise);
        _reach = swept.Max(static p => Math.Abs(p.R) + Math.Abs(p.Z));
    }

    /// <summary>The face as swept about its axis, or null for one that isn't of those kinds or goes through its axis.</summary>
    internal static RoundFace? Of(Face face)
    {
        var surface = new FaceSurfaceAdaptor(face, false);
        SurfaceKind kind = surface.GetType();
        if (kind is not (SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus))
        {
            return null;
        }
        BrepTools.UVBounds(face, out _, out _, out double from, out double to);
        if (!(to > from) || !(Math.Max(Math.Abs(from), Math.Abs(to)) < 1e50))
        {
            return null;
        }
        switch (kind)
        {
            case SurfaceKind.Cylinder:
                Cylinder3D cylinder = surface.Cylinder();
                return new RoundFace(cylinder.CoordinateSystem, true, false, [(cylinder.Radius, from), (cylinder.Radius, to)], 0);
            case SurfaceKind.Cone:
                Cone3D cone = surface.Cone();
                (double sin, double cos) = Math.SinCos(cone.SemiAngle.Radians);
                (double R, double Z) a = (cone.ReferenceRadius + from * sin, from * cos), b = (cone.ReferenceRadius + to * sin, to * cos);
                return a.R < 0 || b.R < 0 ? null : new RoundFace(cone.CoordinateSystem, false, false, [a, b], 0);
            case SurfaceKind.Sphere:
                Sphere3D ball = surface.Sphere();
                return Arc(ball.CoordinateSystem, 0, ball.Radius, true);
            default:
                Torus3D ring = surface.Torus();
                return ring.MajorRadius < ring.MinorRadius ? null : Arc(ring.CoordinateSystem, ring.MajorRadius, ring.MinorRadius, false);
        }

        RoundFace Arc(in CoordinateSystem at, double middle, double radius, bool ball)
        {
            var points = new (double, double)[Chords + 1];
            for (int i = 0; i <= Chords; i++)
            {
                (double sin, double cos) = Math.SinCos(from + (to - from) * i / Chords);
                points[i] = (middle + radius * cos, radius * sin);
            }
            return new RoundFace(at, false, ball, points, radius * (1 - Math.Cos((to - from) / Chords / 2)));
        }
    }

    /// <summary>Whether the two are proved not to meet; false where that isn't shown.</summary>
    internal bool IsClearOf(RoundFace other)
    {
        Vector3D between = new(_origin, other._origin);
        double lean = _axis.Cross(other._axis).Magnitude;
        return lean <= 1e-6 && AboutOneAxis(other, between, lean) || (_ball || other._ball) && FromBall(other, between);
    }

    private bool AboutOneAxis(RoundFace other, in Vector3D between, double lean)
    {
        // How far the axes lean from each other over the length of the faces is allowed for
        double sense = _axis.Dot(other._axis) > 0 ? 1 : -1, shift = _axis.Dot(between);
        double aside = (between - shift * _axis).Magnitude, slack = lean * (_reach + other._reach + Math.Abs(shift)) + Clear;
        if (_straight && other._straight)
        {
            // Two cylinders side by side, or one within the other
            double r = _swept[0].R, q = other._swept[0].R;
            if (aside > r + q + slack || Math.Abs(r - q) > aside + slack)
            {
                return true;
            }
        }
        return Gap(other, shift, sense) > aside + slack;
    }

    /// <summary>
    /// Whether this and a flat face square to its axis are proved not to meet: at the flat face's height this one keeps within a hole of
    /// it, or outside it, as a bore does of the steps of a turned part.
    /// </summary>
    internal bool IsClearOf(FlatFace flat)
    {
        RoundFace round = this;
        Vector3D axis = _axis;
        double lean = axis.Cross(flat.Normal).Magnitude;
        if (lean > 1e-6)
        {
            if (!_ball)
            {
                return false;
            }
            // Any axis of a ball's will do, but then the face is taken for all of it
            (round, axis, lean) = (Whole(), flat.Normal, 0);
        }
        double height = axis.Dot(new Vector3D(_origin, flat.Origin));
        Point3D middle = _origin + height * axis;
        (double nearest, double furthest) = flat.Reach(middle);
        double slack = lean * (_reach + furthest + middle.DistanceTo(flat.Origin)) + round._rise + Clear;
        for (int i = 1; i < round._swept.Length; i++)
        {
            ((double r, double z), (double q, double y)) = (round._swept[i - 1], round._swept[i]);
            // The part of the piece within the slack of the height
            double t0 = 0, t1 = 1, along = y - z, low = height - slack - z, high = height + slack - z;
            if (Math.Abs(along) > 0)
            {
                (t0, t1) = (Math.Max(0, Math.Min(low / along, high / along)), Math.Min(1, Math.Max(low / along, high / along)));
            }
            else if (low > 0 || high < 0)
            {
                continue;
            }
            if (t0 <= t1)
            {
                double a = r + t0 * (q - r), b = r + t1 * (q - r);
                if (Math.Min(a, b) - slack <= furthest && (Math.Max(a, b) + slack >= nearest || flat.Holds(middle)))
                {
                    return false;
                }
            }
        }
        return true;
    }

    // A ball has every axis through its middle: seen about the other's, or the line between two, its face is taken for all of the ball
    private bool FromBall(RoundFace other, in Vector3D between)
    {
        double apart = between.Magnitude;
        Vector3D axis = !_ball ? _axis : !other._ball || apart == 0 ? other._axis : 1 / apart * between;
        double off = axis.Cross(between).Magnitude, along = axis.Dot(between);
        return (_ball ? Whole() : this).Gap(other._ball ? other.Whole() : other, along, 1) > off + Clear;
    }

    private RoundFace Whole()
    {
        double radius = Math.Sqrt(_swept[0].R * _swept[0].R + _swept[0].Z * _swept[0].Z);
        var points = new (double, double)[Chords + 1];
        for (int i = 0; i <= Chords; i++)
        {
            (double sin, double cos) = Math.SinCos(Math.PI * ((double)i / Chords - 0.5));
            points[i] = (radius * cos, radius * sin);
        }
        return new RoundFace(new CoordinateSystem(_origin, new Direction3D(_axis)), false, true, points, radius * (1 - Math.Cos(Math.PI / Chords / 2)));
    }

    // The least distance between what sweeps the two, the other's placed along this one's axis, less the arcs' rise off their chords:
    // no less than the faces' own if they had one axis
    private double Gap(RoundFace other, double shift, double sense)
    {
        double least = double.PositiveInfinity;
        for (int i = 1; i < _swept.Length; i++)
        {
            for (int j = 1; j < other._swept.Length; j++)
            {
                least = Math.Min(least, Between(new Point2D(_swept[i - 1].R, _swept[i - 1].Z), new Point2D(_swept[i].R, _swept[i].Z),
                                                Placed(other._swept[j - 1]), Placed(other._swept[j])));
            }
        }
        return least - _rise - other._rise;

        Point2D Placed((double R, double Z) p) => new(p.R, shift + sense * p.Z);
    }

    // The distance between two straight pieces in a plane
    private static double Between(Point2D a, Point2D b, Point2D c, Point2D d)
    {
        double Side(Point2D p, Point2D q, Point2D r) => (q.X - p.X) * (r.Y - p.Y) - (q.Y - p.Y) * (r.X - p.X);
        if (Side(a, b, c) * Side(a, b, d) < 0 && Side(c, d, a) * Side(c, d, b) < 0)
        {
            return 0;
        }
        return Math.Min(Math.Min(To(a, c, d), To(b, c, d)), Math.Min(To(c, a, b), To(d, a, b)));

        static double To(Point2D p, Point2D q, Point2D r)
        {
            double x = r.X - q.X, y = r.Y - q.Y, length = x * x + y * y;
            double t = length > 0 ? Math.Clamp(((p.X - q.X) * x + (p.Y - q.Y) * y) / length, 0, 1) : 0;
            double dx = p.X - q.X - t * x, dy = p.Y - q.Y - t * y;
            return Math.Sqrt(dx * dx + dy * dy);
        }
    }
}
