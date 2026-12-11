using System.Globalization;
using Kerf.Measurement;

namespace Kerf.Modeling;

public static partial class ReferencePoints
{
    private static partial class Meeting
    {
        // Lower bounds on the distance from a surface over an interval of a curve's parameter, from functions g_k of the
        // point whose least magnitude is at most that distance, each with a bound L on |g'| (first order) and K on |g''|
        // (second order) over the interval: |g(x)| >= |g(m)| - min(L h, |g'(m)| h + K h^2 / 2) for x within h of m.
        //   plane: g = (C - O) . n, the signed height; L and K the curve's bounds along n.
        //   sphere: g = r - R, r = |C - O|; |r'| <= |C'|, |r''| <= |C'|^2 / r + |C''|.
        //   cylinder: g = rho - R, rho the distance from the axis; the same with the parts across the axis.
        //   cone: the distances from the two lines of the double cone in the plane through the axis and the point,
        //   g = rho cos a -+ (z sin a + R0 cos a), the cone being the two rays from the apex on them.
        //   torus: g = q - B, q the distance from the core circle, whose second derivative is at most 1/q + 1/rho.
        //   any other: g the distance the kernel projects (as the face's own distance does), first order only.
        // Each smallest value (r, rho, q) is bounded from below over the interval by its value at m less L h; where that
        // isn't above nought there is no second-order bound
        private abstract class Gauge
        {
            protected Gauge(CurveSpeed speed) => Speed = speed;

            protected CurveSpeed Speed { get; }

            public abstract int Count { get; }

            public virtual bool HasSlope => true;

            // g_k and its derivative along the curve at a point p with tangent v (the derivative NaN where it isn't had)
            public abstract (double G, double D) At(int k, Point3D p, Vector3D v);

            public abstract double First(int k, double a, double b);

            // The bound on |g''| over [a, b], whose middle is p, h from its ends
            public abstract double Second(int k, double a, double b, Point3D p, double h);

            public static Gauge Of(Surface surface, CurveSpeed speed)
            {
                while (surface is TrimmedSurface trimmed)
                    surface = trimmed.BasisSurface;
                return surface switch
                {
                    PlaneSurface plane => new PlaneGauge(speed, plane.CoordinateSystem),
                    SphericalSurface sphere => new SphereGauge(speed, sphere.Origin, sphere.Radius),
                    CylindricalSurface cylinder => new CylinderGauge(speed, cylinder.CoordinateSystem, cylinder.Radius),
                    ConicalSurface cone => new ConeGauge(speed, cone.CoordinateSystem, cone.SemiAngle.Radians, cone.ReferenceRadius),
                    ToroidalSurface torus => new TorusGauge(speed, torus.CoordinateSystem, torus.MajorRadius, torus.MinorRadius),
                    _ => new ProjectionGauge(speed, surface),
                };
            }
        }

        private sealed class PlaneGauge(CurveSpeed speed, CoordinateSystem frame) : Gauge(speed)
        {
            private readonly Vector3D _n = frame.ZDirection;
            private readonly Point3D _o = frame.Origin;
            public override int Count => 1;
            public override (double G, double D) At(int k, Point3D p, Vector3D v) => ((p - _o).Dot(_n), v.Dot(_n));
            public override double First(int k, double a, double b) => Speed.First(a, b, _n);
            public override double Second(int k, double a, double b, Point3D p, double h) => Speed.Second(a, b, _n);
        }

        private sealed class SphereGauge(CurveSpeed speed, Point3D centre, double radius) : Gauge(speed)
        {
            public override int Count => 1;
            public override (double G, double D) At(int k, Point3D p, Vector3D v)
            {
                var r = p - centre;
                double length = r.Magnitude;
                return (length - radius, length > 0 ? r.Dot(v) / length : double.NaN);
            }
            public override double First(int k, double a, double b) => Speed.First(a, b);
            public override double Second(int k, double a, double b, Point3D p, double h)
            {
                double l = Speed.First(a, b), least = (p - centre).Magnitude - l * h;
                return least > 0 ? l * l / least + Speed.Second(a, b) : double.PositiveInfinity;
            }
        }

        // The parts across an axis: rho, its derivative, and bounds on them over an interval
        private abstract class AxialGauge(CurveSpeed speed, CoordinateSystem frame) : Gauge(speed)
        {
            private readonly Vector3D _x = frame.XDirection, _y = frame.YDirection;
            private readonly Vector3D _axis = frame.ZDirection;
            private readonly Point3D _origin = frame.Origin;
            protected Vector3D Axis => _axis;

            protected (double Rho, double RhoSlope, double Z, double ZSlope) Radial(Point3D p, Vector3D v)
            {
                var r = p - _origin;
                double z = r.Dot(Axis);
                var across = r - Axis * z;
                double rho = across.Magnitude;
                return (rho, rho > 0 ? across.Dot(v) / rho : double.NaN, z, v.Dot(Axis));
            }

            protected double AcrossFirst(double a, double b) =>
                Math.Min(Speed.First(a, b), Math.Sqrt(Math.Pow(Speed.First(a, b, _x), 2) + Math.Pow(Speed.First(a, b, _y), 2)));

            protected double AcrossSecond(double a, double b) =>
                Math.Min(Speed.Second(a, b), Math.Sqrt(Math.Pow(Speed.Second(a, b, _x), 2) + Math.Pow(Speed.Second(a, b, _y), 2)));

            // |rho''| <= |C'_across|^2 / rho + |C''_across|
            protected double RhoSecond(double a, double b, Point3D p, double h)
            {
                double l = AcrossFirst(a, b), least = Radial(p, default).Rho - l * h;
                return least > 0 ? l * l / least + AcrossSecond(a, b) : double.PositiveInfinity;
            }
        }

        private sealed class CylinderGauge(CurveSpeed speed, CoordinateSystem frame, double radius) : AxialGauge(speed, frame)
        {
            public override int Count => 1;
            public override (double G, double D) At(int k, Point3D p, Vector3D v)
            {
                var (rho, slope, _, _) = Radial(p, v);
                return (rho - radius, slope);
            }
            public override double First(int k, double a, double b) => AcrossFirst(a, b);
            public override double Second(int k, double a, double b, Point3D p, double h) => RhoSecond(a, b, p, h);
        }

        private sealed class ConeGauge(CurveSpeed speed, CoordinateSystem frame, double angle, double radius) : AxialGauge(speed, frame)
        {
            private readonly double _cos = Math.Cos(angle), _sin = Math.Sin(angle);
            public override int Count => 2;
            public override (double G, double D) At(int k, Point3D p, Vector3D v)
            {
                var (rho, rhoSlope, z, zSlope) = Radial(p, v);
                double sign = k == 0 ? -1 : 1;
                return (rho * _cos + sign * (z * _sin + radius * _cos), rhoSlope * _cos + sign * zSlope * _sin);
            }
            public override double First(int k, double a, double b) => Math.Abs(_cos) * AcrossFirst(a, b) + Math.Abs(_sin) * Speed.First(a, b, Axis);
            public override double Second(int k, double a, double b, Point3D p, double h) =>
                Math.Abs(_cos) * RhoSecond(a, b, p, h) + Math.Abs(_sin) * Speed.Second(a, b, Axis);
        }

        private sealed class TorusGauge(CurveSpeed speed, CoordinateSystem frame, double major, double minor) : AxialGauge(speed, frame)
        {
            public override int Count => 1;
            public override (double G, double D) At(int k, Point3D p, Vector3D v)
            {
                var (rho, rhoSlope, z, zSlope) = Radial(p, v);
                double q = Math.Sqrt((rho - major) * (rho - major) + z * z);
                return (q - minor, q > 0 ? ((rho - major) * rhoSlope + z * zSlope) / q : double.NaN);
            }
            public override double First(int k, double a, double b) => Speed.First(a, b);
            public override double Second(int k, double a, double b, Point3D p, double h)
            {
                var (rho, _, z, _) = Radial(p, default);
                double l = Speed.First(a, b);
                double q = Math.Sqrt((rho - major) * (rho - major) + z * z) - l * h, least = rho - l * h;
                return q > 0 && least > 0 ? l * l * (1 / q + 1 / least) + Speed.Second(a, b) : double.PositiveInfinity;
            }
        }

        private sealed class ProjectionGauge(CurveSpeed speed, Surface surface) : Gauge(speed)
        {
            public override int Count => 1;
            public override bool HasSlope => false;
            public override (double G, double D) At(int k, Point3D p, Vector3D v) =>
                (surface.TryProjectNearest(p, out var on) ? on.Distance : double.NaN, double.NaN);
            public override double First(int k, double a, double b) => Speed.First(a, b);
            public override double Second(int k, double a, double b, Point3D p, double h) => double.PositiveInfinity;
        }

        // The intervals the proof may look at before it gives up, loudly: fewer where the gauge is the kernel's projection,
        // first order only and each costing a millisecond or so on a B-spline surface (decision 84001)
        private const int ProofNodes = 20000, ProjectedProofNodes = 2000;

        // The proof that every place the edge comes within the tolerance of the face has been found (decision 84001). The
        // edge's range is halved over and over; an interval is dropped where the gauge's bound puts the whole of it further
        // than the tolerance from the face's surface, where it lies in an interval already accounted for (a stretch, a
        // settled point's run, the interval round a found crossing where the gauge's function is monotonic, so that its
        // run within the tolerance is that crossing's), or where the face's own distance at a point, less how far the
        // curve can go from it, puts it beyond the tolerance. Where the curve comes within the tolerance of the face at an
        // interval's middle that isn't accounted for, that place is settled like any other candidate and accounted for.
        // An interval is halved until the curve moves no more than the tolerance across it, and then up to 30 times more;
        // one that is left neither dropped nor accounted for, or more intervals than ProofNodes, is unsettled
        private static void Complete(Curve3D curve, Interval range, double period, Surface surface, Face face, Edge edge, double? parallel,
            List<(double W, Point3D Point, bool Settled)> points, List<(double A, double B)> stretches, List<(double A, double B)> accounted)
        {
            const double tol = Constants.Tolerance;
            // The kernel says the curve keeps one distance from the surface, beyond the tolerance: nowhere near the face
            if (parallel is > tol)
                return;
            var speed = CurveSpeed.Of(curve) ?? throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.IntersectionFailed,
                    $"The edge's curve ({curve.Kind}) has no bound on its speed, so that no place where it meets the face can be shown to have been missed.")
                .WithShapes([edge, face])]);
            var gauge = Gauge.Of(surface, speed);
            double slack = 2 * speed.Slack;
            double whole = speed.First(range.Minimum, range.Maximum);
            var windows = new List<(double A, double B)>();

            bool Inside((double A, double B) i, double a, double b) =>
                period > 0 ? i.B - i.A >= period || b - a <= i.B - i.A && Within(period, i, a) && Within(period, i, b) : a >= i.A && b <= i.B;
            bool Touches((double A, double B) i, double a, double b) =>
                period > 0 ? Within(period, i, a) || Within(period, i, b) || Within(period, (a, b), i.A) : a <= i.B && b >= i.A;
            bool Accounted(double a, double b) => accounted.Any(i => Inside(i, a, b)) || windows.Any(i => Inside(i, a, b));

            // The least of |g_k| at m and the lower bound over m's interval
            (double Near, double Lower) Bound(double a, double b)
            {
                double m = (a + b) / 2, h = (b - a) / 2;
                var p = curve.Evaluate(m);
                var v = gauge.HasSlope ? curve.Derivative(m, 1) : default;
                double near = double.PositiveInfinity, lower = double.PositiveInfinity;
                for (int k = 0; k < gauge.Count; k++)
                {
                    var (g, d) = gauge.At(k, p, v);
                    if (double.IsNaN(g))
                        return (0, double.NegativeInfinity);
                    double reach = gauge.First(k, a, b) * h;
                    if (!double.IsNaN(d))
                        reach = Math.Min(reach, Math.Abs(d) * h + gauge.Second(k, a, b, p, h) * h * h / 2);
                    near = Math.Min(near, Math.Abs(g));
                    lower = Math.Min(lower, Math.Abs(g) - reach - slack);
                }
                return (near, lower);
            }

            // The interval round a crossing at w where the function nearest nought is monotonic and every other one is
            // beyond the tolerance: its run within the tolerance there is the crossing's
            (double A, double B)? Window(double w)
            {
                if (!gauge.HasSlope)
                    return null;
                var p = curve.Evaluate(w);
                var v = curve.Derivative(w, 1);
                int nearest = 0;
                for (int k = 1; k < gauge.Count; k++)
                    if (Math.Abs(gauge.At(k, p, v).G) < Math.Abs(gauge.At(nearest, p, v).G))
                        nearest = k;
                double slope = Math.Abs(gauge.At(nearest, p, v).D);
                if (!(slope > 0))
                    return null;
                for (double r = range.Maximum - range.Minimum; r > 1e-12 * Math.Max(1, Math.Abs(w)); r /= 2)
                {
                    if (slope <= 2 * gauge.Second(nearest, w - r, w + r, p, r) * r)
                        continue;
                    bool others = true;
                    for (int k = 0; k < gauge.Count && others; k++)
                        if (k != nearest)
                        {
                            var (g, d) = gauge.At(k, p, v);
                            others = Math.Abs(g) - Math.Min(gauge.First(k, w - r, w + r) * r, Math.Abs(d) * r + gauge.Second(k, w - r, w + r, p, r) * r * r / 2) - slack > tol;
                        }
                    if (others)
                        return (w - r, w + r);
                }
                return null;
            }

            // The run round each found point that is its: the window, if there is one
            foreach (var p in points)
                if (Window(p.W) is { } window)
                    accounted.Add(window);

            // A place at m within the tolerance of the face that nothing accounts for: settled like a candidate, and its run
            // accounted for (at the least a sliver round m, so that the halving goes on past it). A run that holds a point
            // or meets a stretch already found is that one's
            void Found(double m)
            {
                var point = curve.Evaluate(m);
                double sliver = tol / Math.Max(whole, 1e-300);
                accounted.Add((m - sliver, m + sliver));
                // In the run of a point already found: the curve within the tolerance of the surface at samples all the way
                // to it (as it is all the way across a crossing's run, the distance monotonic there)
                foreach (var p in points.OrderBy(p => Math.Abs(p.W - m)).Take(2))
                {
                    double from = Math.Min(m, p.W), to = Math.Max(m, p.W);
                    if (Enumerable.Range(1, 8).All(i => surface.TryProjectNearest(curve.Evaluate(from + (to - from) * i / 9), out var on) && on.Distance <= tol))
                    {
                        accounted.Add((from - sliver, to + sliver));
                        return;
                    }
                }
                var (kind, s, e, _, reach) = Settle(curve, range, period, surface, face, m);
                accounted.Add(reach);
                if (points.Any(p => Within(period, reach, p.W)) || stretches.Any(t => Touches(t, reach.A, reach.B)))
                    return;
                switch (kind)
                {
                    case Kind.Stretch:
                        stretches.Add((s, e));
                        accounted.Add((s, e));
                        return;
                    case Kind.Unsettled:
                        throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.IntersectionUnsettled, string.Create(CultureInfo.InvariantCulture,
                                $"The edge runs along the face's surface at {point.Describe()}, and whether it touches the face there or lies in it along a stretch can't be settled."))
                            .WithShapes([edge, face])]);
                }
                var touch = curve.Evaluate(s);
                if (InFace(face, touch))
                    (m, point) = (s, touch);
                if (!points.Any(q => q.Point.DistanceTo(point) <= tol))
                    points.Add((m, point, true));
            }

            // The face's distance from p: the surface's where the surface's nearest point is in the face (by the face's
            // parameters), else the face's own
            FaceParameterClassifier? classifier = null;
            double FaceDistance(Point3D p)
            {
                if (surface.TryProjectNearest(p, out var on))
                {
                    classifier ??= face.ParameterClassifier();
                    if (classifier.Classify(new Point2D(on.U, on.V)).TryGetValue(out var where) && where != Containment.Out)
                        return on.Distance;
                }
                return face.DistanceTo(p);
            }

            var stack = new Stack<(double A, double B, int Below)>();
            stack.Push((range.Minimum, range.Maximum, 0));
            int nodes = 0, cap = gauge.HasSlope ? ProofNodes : ProjectedProofNodes;
            while (stack.TryPop(out var node))
            {
                var (a, b, below) = node;
                if (Accounted(a, b))
                    continue;
                var (near, lower) = Bound(a, b);
                if (lower > tol)
                    continue;
                double m = (a + b) / 2;
                if (++nodes > cap || below > 30 || b - a <= 4e-16 * Math.Max(1, Math.Abs(m)))
                {
                    // Left at the end of halving: next to an interval accounted for, it is that one's edge
                    double width = Math.Max(b - a, 4e-16 * Math.Max(1, Math.Abs(m)));
                    if (nodes <= cap && accounted.Concat(windows).Any(i => Touches(i, a - width, b + width)))
                        continue;
                    throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.IntersectionUnsettled, string.Create(CultureInfo.InvariantCulture,
                            $"The edge comes near the face's surface at {curve.Evaluate(m).Describe()}, and whether it meets the face there can't be settled (it can't be shown that every place they meet has been found)."))
                        .WithShapes([edge, face])]);
                }
                // Near the surface at the middle, which no interval accounts for: the face's distance there. Within the
                // tolerance, a place to settle; beyond it, the interval round m that the curve can't cross in coming within
                // the tolerance (the distance changing no faster than the curve moves) is dropped
                if (near <= 2 * tol && !Accounted(m, m))
                {
                    double distance = FaceDistance(curve.Evaluate(m));
                    if (distance <= tol)
                    {
                        Found(m);
                        stack.Push((a, b, below));
                        continue;
                    }
                    double r = (distance - tol - slack) / whole;
                    if (r > 0)
                    {
                        windows.Add((m - r, m + r));
                        if (Accounted(a, b))
                            continue;
                    }
                }
                bool leaf = speed.First(a, b) * (b - a) <= tol;
                stack.Push((m, b, leaf ? below + 1 : 0));
                stack.Push((a, m, leaf ? below + 1 : 0));
            }
        }
    }
}