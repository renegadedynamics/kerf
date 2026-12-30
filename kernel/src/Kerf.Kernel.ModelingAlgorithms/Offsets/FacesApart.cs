// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// A proof that two flat or round faces lie apart (decision 86604), for <see cref="MovedFacesMeet"/>: their distance, which it otherwise
/// asks for, takes seconds where one of them is a torus, and often can't be told from none.
/// </summary>
/// <remarks>
/// One face's range of parameters is cut into cells, each held in a ball about its middle. A cell is clear where the ball is further
/// from the other face than the gap asked for: by how far its middle is off that face's surface and outside its range, both exact or too
/// low; or because the cell itself, or the part of the other surface near it, is no part of its face, by a point of it
/// that isn't on the face and is further from its edges than the ball reaches. A cell not clear is halved. All clear, and no point
/// of either is within the gap of the other. Nothing is said where they do meet, or lie nearer than the cells tried can tell.
/// </remarks>
internal static class FacesApart
{
    private const int Cells = 20000;

    /// <summary>Whether the faces are proved to lie further apart than <paramref name="reach"/>.</summary>
    public static bool Proved(Face a, Face b, double reach)
    {
        if (Patch.Of(a) is not { } one || Patch.Of(b) is not { } two)
        {
            return false;
        }
        double gap = 2 * reach + one.Loose + two.Loose;
        return Clear(one, two, gap) || Clear(two, one, gap);
    }

    private static bool Clear(Patch still, Patch cut, double gap)
    {
        var open = new Stack<(double U0, double U1, double V0, double V1)>([(cut.U0, cut.U1, cut.V0, cut.V1)]);
        for (int left = Cells; open.TryPop(out (double U0, double U1, double V0, double V1) c); left--)
        {
            if (left % 64 == 0)
            {
                Cancellation.ThrowIfRequested();
            }
            (Point3D middle, double wide, double high) = cut.Cell(c.U0, c.U1, c.V0, c.V1);
            double ball = Math.Sqrt(wide * wide + high * high);
            if (still.Away(middle) > ball + gap || cut.IsOff(middle, ball) || still.HasNoneBy(middle, ball + gap))
            {
                continue;
            }
            // At or past the last: a clear cell, passed over above, may have been the last itself
            if (left <= 0 || ball < gap)
            {
                return false;
            }
            // The half nearer the other face first, so that where the two do meet a cell there is soon as small as the gap
            double u = (c.U0 + c.U1) / 2, v = (c.V0 + c.V1) / 2;
            ((double, double, double, double) One, (double, double, double, double) Two) half = wide > high
                ? ((c.U0, u, c.V0, c.V1), (u, c.U1, c.V0, c.V1)) : ((c.U0, c.U1, c.V0, v), (c.U0, c.U1, v, c.V1));
            bool one = From(half.One) < From(half.Two);
            open.Push(one ? half.Two : half.One);
            open.Push(one ? half.One : half.Two);
        }
        return true;

        double From((double U0, double U1, double V0, double V1) c) => still.Away(cut.Cell(c.U0, c.U1, c.V0, c.V1).Middle);
    }

    // A flat or round face: its surface in its own frame, its range of parameters, and points along its edges
    private sealed class Patch
    {
        private readonly Face _face;
        private readonly SurfaceKind _kind;
        private readonly Point3D _origin;
        private readonly Vector3D _x, _y, _z;
        private readonly double _radius, _tube, _sin, _cos = 1;
        private (Point3D At, double Room)[]? _edges;
        private bool _edgesRead;

        private Patch(Face face, SurfaceKind kind, CoordinateSystem frame, double radius, double tube, double angle)
        {
            _face = face;
            _kind = kind;
            _origin = frame.Origin;
            (_x, _y, _z) = (new Vector3D(frame.XDirection), new Vector3D(frame.YDirection), new Vector3D(frame.ZDirection));
            (_radius, _tube) = (radius, tube);
            (_sin, _cos) = Math.SinCos(angle);
            BrepTools.ReachedUVBounds(face, out double u0, out double u1, out double v0, out double v1);
            (U0, U1, V0, V1) = (u0, u1, v0, v1);
            Loose = face.AllEdges().Select(static e => Tool.Tolerance(e)).Append(0).Max();
        }

        public double U0 { get; }

        public double U1 { get; }

        public double V0 { get; }

        public double V1 { get; }

        // How far the face may reach past its edges' curves
        public double Loose { get; }

        public static Patch? Of(Face face)
        {
            var surface = new FaceSurfaceAdaptor(face);
            Patch? patch = surface.GetType() switch
            {
                SurfaceKind.Plane => new(face, SurfaceKind.Plane, surface.Plane().CoordinateSystem, 0, 0, 0),
                SurfaceKind.Cylinder => new(face, SurfaceKind.Cylinder, surface.Cylinder().CoordinateSystem, surface.Cylinder().Radius, 0, 0),
                SurfaceKind.Cone => new(face, SurfaceKind.Cone, surface.Cone().CoordinateSystem, surface.Cone().ReferenceRadius, 0, surface.Cone().SemiAngle.Radians),
                SurfaceKind.Sphere => new(face, SurfaceKind.Sphere, surface.Sphere().CoordinateSystem, surface.Sphere().Radius, 0, 0),
                SurfaceKind.Torus => new(face, SurfaceKind.Torus, surface.Torus().CoordinateSystem, surface.Torus().MajorRadius, surface.Torus().MinorRadius, 0),
                _ => null,
            };
            return patch is not null && double.IsFinite(patch.U0 + patch.U1 + patch.V0 + patch.V1) && Math.Abs(patch.U0) + Math.Abs(patch.U1) + Math.Abs(patch.V0) + Math.Abs(patch.V1) < 1e10
                   // A cone on the side of its point its radius is given for, and a torus that doesn't cross itself
                   && (patch._kind != SurfaceKind.Cone || patch._radius + Math.Min(patch.V0 * patch._sin, patch.V1 * patch._sin) >= 0)
                   && (patch._kind != SurfaceKind.Torus || patch._radius > patch._tube)
                ? patch : null;
        }

        // The middle of a cell of the parameters, and how far it reaches from there along each
        public (Point3D Middle, double Wide, double High) Cell(double u0, double u1, double v0, double v1)
        {
            double u = (u0 + u1) / 2, v = (v0 + v1) / 2, du = (u1 - u0) / 2, dv = (v1 - v0) / 2;
            if (_kind == SurfaceKind.Plane)
            {
                return (_origin + _x * u + _y * v, du, dv);
            }
            (double sinV, double cosV) = Math.SinCos(v);
            (double out0, double up) = _kind switch
            {
                SurfaceKind.Cylinder => (_radius, v),
                SurfaceKind.Cone => (_radius + v * _sin, v * _cos),
                SurfaceKind.Sphere => (_radius * cosV, _radius * sinV),
                _ => (_radius + _tube * cosV, _tube * sinV),
            };
            double widest = _kind switch
            {
                SurfaceKind.Cylinder => _radius,
                SurfaceKind.Cone => _radius + Math.Max(v0 * _sin, v1 * _sin),
                SurfaceKind.Sphere => Math.Min(_radius, _radius * (Math.Abs(cosV) + dv)),
                _ => _radius + Math.Min(_tube, _tube * (cosV + dv)),
            };
            double along = _kind switch { SurfaceKind.Sphere => _radius, SurfaceKind.Torus => _tube, _ => 1 };
            (double sinU, double cosU) = Math.SinCos(u);
            return (_origin + (_x * cosU + _y * sinU) * out0 + _z * up, widest * du, along * dv);
        }

        // At least how far a point is from the face
        public double Away(Point3D at)
        {
            var from = new Vector3D(_origin, at);
            double x = from.Dot(_x), y = from.Dot(_y), z = from.Dot(_z);
            if (_kind == SurfaceKind.Plane)
            {
                double u = Outside(x, U0, U1), v = Outside(y, V0, V1);
                return Math.Sqrt(z * z + u * u + v * v);
            }
            double r = Math.Sqrt(x * x + y * y);
            // Round the axis: how far from the nearer of the two half-planes its range lies between. Turning a point about the axis onto one
            // half-plane brings two points no further apart, so the rest is asked there
            double turn = r * Math.Sin(Math.Min(Turn(Math.Atan2(y, x), U0, U1), Math.PI / 2));
            (double off, double past) = _kind switch
            {
                SurfaceKind.Cylinder => (r - _radius, Outside(z, V0, V1)),
                SurfaceKind.Cone => ((r - _radius) * _cos - z * _sin, Outside((r - _radius) * _sin + z * _cos, V0, V1)),
                SurfaceKind.Sphere => (from.Magnitude - _radius, from.Magnitude * Math.Sin(Math.Min(Turn(Math.Atan2(z, r), V0, V1), Math.PI / 2))),
                _ => Tube(r - _radius, z),
            };
            return Math.Max(turn, Math.Max(Math.Abs(off), past));

            (double, double) Tube(double a, double b)
            {
                double t = Math.Sqrt(a * a + b * b);
                return (t - _tube, t * Math.Sin(Math.Min(Turn(Math.Atan2(b, a), V0, V1), Math.PI / 2)));
            }
        }

        private static double Outside(double value, double from, double to) => Math.Max(0, Math.Max(from - value, value - to));

        // How far an angle is from a range of them, either way round
        private static double Turn(double angle, double from, double to)
        {
            double past = Math.IEEERemainder(angle - (from + to) / 2, 2 * Math.PI);
            return Math.Max(0, Math.Abs(past) - (to - from) / 2);
        }

        // Whether nothing of the face is in a cell of its parameters about a point: the cell is reached from there along the surface
        public bool IsOff(Point3D middle, double ball) => IsClearOfEdges(middle, ball) && LooseFaces.IsOn(_face, middle, Tolerances.Linear) == false;

        // Whether nothing of the face is within a distance of a point: from the point's foot on the surface, by how far a way
        // on the surface can be longer than the straight one, π / 2 times as long up to twice its least radius of curvature
        public bool HasNoneBy(Point3D at, double distance)
        {
            var from = new Vector3D(_origin, at);
            double x = from.Dot(_x), y = from.Dot(_y), z = from.Dot(_z), r = Math.Sqrt(x * x + y * y);
            if (_kind == SurfaceKind.Plane)
            {
                Point3D under = at - _z * z;
                return Math.Abs(z) > distance || IsClearOfEdges(under, distance) && LooseFaces.IsOn(_face, under, Tolerances.Linear) == false;
            }
            if (_kind == SurfaceKind.Cone || !(r > 1e-6))
            {
                return false;
            }
            Vector3D outward = (_x * x + _y * y) / r;
            Point3D center = _kind switch { SurfaceKind.Cylinder => _origin + _z * z, SurfaceKind.Sphere => _origin, _ => _origin + outward * _radius };
            double round = _kind == SurfaceKind.Torus ? _tube : _radius, least = _kind == SurfaceKind.Torus ? Math.Min(_tube, _radius - _tube) : _radius;
            var way = new Vector3D(center, at);
            double far = way.Magnitude, reached = distance + Math.Abs(far - round);
            if (!(far > 1e-6) || reached > least)
            {
                return false;
            }
            Point3D foot = center + way * (round / far);
            return IsClearOfEdges(foot, Math.PI / 2 * reached) && LooseFaces.IsOn(_face, foot, Tolerances.Linear) == false;
        }

        private bool IsClearOfEdges(Point3D at, double distance)
        {
            if (!_edgesRead)
            {
                (_edges, _edgesRead) = (Edges(), true);
            }
            if (_edges is null)
            {
                return false;
            }
            foreach ((Point3D point, double room) in _edges)
            {
                double near = distance + room;
                if (point.DistanceSquaredTo(at) <= near * near)
                {
                    return false;
                }
            }
            return true;
        }

        // Points along the edges, and how far from the nearest of them an edge can be; null where one's curve isn't bounded here
        private (Point3D, double)[]? Edges()
        {
            var points = new List<(Point3D, double)>();
            foreach (Edge edge in _face.AllEdges())
            {
                if (edge.IsDegenerate)
                {
                    points.AddRange(edge.AllVertices().Select(static v => (v.Point, 2 * Math.Max(Tolerances.Linear, Tool.Tolerance(v)))));
                    continue;
                }
                var curve = new EdgeCurveAdaptor(edge);
                double first = curve.FirstParameter(), last = curve.LastParameter();
                double? fastest = curve.GetType() switch
                {
                    CurveKind.Line => 1,
                    CurveKind.Circle => curve.Circle().Radius,
                    CurveKind.Ellipse => curve.Ellipse().MajorRadius,
                    CurveKind.BSplineCurve => Fastest(curve.BSpline()),
                    // (fastest at the end further from their tops)
                    CurveKind.Hyperbola => Hyperbolic(curve.Hyperbola(), Math.Max(Math.Abs(first), Math.Abs(last))),
                    CurveKind.Parabola => Math.Sqrt(1 + Math.Pow(Math.Max(Math.Abs(first), Math.Abs(last)) / (2 * curve.Parabola().FocalLength), 2)),
                    _ => null,
                };
                if (fastest is not { } speed || !double.IsFinite(speed * (last - first)))
                {
                    return null;
                }
                int parts = Math.Clamp((int)(speed * (last - first) / Math.Max(1e-3, Size() / 200)), 8, 400);
                double room = speed * (last - first) / parts / 2 + 2 * Math.Max(Tolerances.Linear, Tool.Tolerance(edge));
                for (int i = 0; i <= parts; i++)
                {
                    points.Add((curve.Value(first + (last - first) * i / parts), room));
                }
            }
            return [.. points];
        }

        private static double Hyperbolic(Hyperbola3D curve, double at)
        {
            double a = curve.MajorRadius * Math.Sinh(at), b = curve.MinorRadius * Math.Cosh(at);
            return Math.Sqrt(a * a + b * b);
        }

        private double Size()
        {
            (_, double wide, double high) = Cell(U0, U1, V0, V1);
            return Math.Min(wide, high) + 0.1 * Math.Max(wide, high);
        }

        // The greatest of a spline's derivative's poles, which its speed is no more than
        private static double? Fastest(BSplineCurve3D spline)
        {
            if (spline.IsRational || spline.IsPeriodic)
            {
                return null;
            }
            IReadOnlyList<Point3D> poles = spline.ControlPoints;
            IReadOnlyList<double> knots = spline.KnotSequence;
            double fastest = 0;
            for (int i = 0; i + 1 < poles.Count; i++)
            {
                double span = knots[i + spline.Degree + 1] - knots[i + 1];
                if (span > 0)
                {
                    fastest = Math.Max(fastest, spline.Degree * poles[i].DistanceTo(poles[i + 1]) / span);
                }
            }
            return fastest;
        }
    }
}
