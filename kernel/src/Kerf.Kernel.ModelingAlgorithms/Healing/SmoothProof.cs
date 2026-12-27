// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Healing;

// Whether two faces' normals agree within an angle at every point of their edge, proved rather than looked at (decision 86406): a
// crease in one short span of the edge lies between any samples. Along the edge each normal, up to a positive factor, is a polynomial
// in each span between the knots of both faces and the edge: of a B-spline face along a line of its own parameters, the product of its
// derivatives; of a plane, cylinder, cone or sphere, the gradient of its equation, linear in the point. So are the two normals' cross
// product and their scalar product, and a polynomial lies within its Bernstein coefficients. Products of Bernstein forms are sums of
// positive multiples, so faces truly tangent give coefficients of rounding only (about 1e-15). What isn't of these kinds isn't proved.
internal static class SmoothProof
{
    // How often a span is halved where its coefficients don't settle it
    private const int Halvings = 10;

    /// <summary>
    /// Whether the normals of <paramref name="one"/> and <paramref name="other"/>, each out of its face's own side, are proved within
    /// <paramref name="within"/> radians all along <paramref name="edge"/> (<paramref name="back"/> in the other face: a seam's other side).
    /// </summary>
    internal static bool Agree(Edge edge, Face one, Edge back, Face other, double within, double apart)
    {
        Tool.Range(edge, out double first, out double last);
        if (!(last > first) || Side.Of(edge, one, first, last) is not { } a || Side.Of(back, other, first, last) is not { } b)
        {
            return false;
        }
        Point3D center = a.Middle;
        Path? path = null;
        if (a.Strip is null && b.Strip is null && !(a.IsPlane && b.IsPlane))
        {
            path = Path.Of(edge, first, last);
            if (path is null)
            {
                return false;
            }
        }
        var breaks = new List<double> { first, last };
        a.Strip?.AddBreaks(breaks, first, last);
        b.Strip?.AddBreaks(breaks, first, last);
        path?.AddBreaks(breaks, first, last);
        breaks.Sort();
        double tangent = Math.Tan(within), least = 1e-12 * (last - first);
        double from = first;
        for (int i = 1; i < breaks.Count; i++)
        {
            double to = breaks[i];
            if (to - from <= least && i < breaks.Count - 1)
            {
                continue;
            }
            Homogeneous? pa = a.Strip?.Along(from, to, center), pb = b.Strip?.Along(from, to, center), shared = path?.Along(from, to, center);
            // Two B-splines: the same point of the edge at the same place in both
            if (pa is { } p && pb is { } q && !Together(p, q, apart))
            {
                return false;
            }
            Homogeneous? point = pa ?? pb ?? shared;
            Vector na = a.Normal(from, to, center, point), nb = b.Normal(from, to, center, point);
            // A tip at an end of the edge, where a face has no normal: the factor that vanishes there is positive before it
            if (from == first)
            {
                na = na.WithoutZeroAtStart();
                nb = nb.WithoutZeroAtStart();
            }
            if (to == last)
            {
                na = na.WithoutZeroAtEnd();
                nb = nb.WithoutZeroAtEnd();
            }
            if (!Within(na.Cross(nb), na.Dot(nb), tangent, Halvings))
            {
                return false;
            }
            from = to;
        }
        return true;
    }

    private static bool Within(Vector cross, double[] dot, double tangent, int halvings)
    {
        double least = dot.Min(), most = cross.Largest();
        if (least > 0 && most <= tangent * least)
        {
            return true;
        }
        // At its ends a polynomial is its coefficients
        if (halvings == 0 || !(dot[0] > 0) || !(dot[^1] > 0) || cross.At(0) > tangent * dot[0] || cross.At(cross.Degree) > tangent * dot[^1])
        {
            return false;
        }
        (Vector c1, Vector c2) = cross.Halved();
        (double[] d1, double[] d2) = Bernstein.Halved(dot);
        return Within(c1, d1, tangent, halvings - 1) && Within(c2, d2, tangent, halvings - 1);
    }

    private static bool Together(Homogeneous p, Homogeneous q, double apart)
    {
        Vector gap = p.Point.Times(q.Weight).Minus(q.Point.Times(p.Weight));
        return gap.Largest() <= apart * Bernstein.Times(p.Weight, q.Weight).Min();
    }

    // A face beside the edge: a strip of a B-spline, or a quadric with the sign that turns its gradient out of the face
    private sealed class Side
    {
        private Surface _surface = null!;
        private double _sign;

        public Strip? Strip { get; private set; }

        public Point3D Middle { get; private set; }

        public bool IsPlane => _surface is PlaneSurface;

        public static Side? Of(Edge edge, Face face, double first, double last)
        {
            if (Tool.CurveOnSurface(edge, face, out double f, out double l) is not { } pcurve || Tool.Surface(face) is not { } surface)
            {
                return null;
            }
            while (surface is TrimmedSurface trimmed)
            {
                surface = trimmed.BasisSurface;
            }
            double turned = face.Orientation == Orientation.Reversed ? -1 : 1;
            Point2D at = pcurve.Value((f + l) / 2);
            surface.D1(at.X, at.Y, out Point3D middle, out Vector3D du, out Vector3D dv);
            var side = new Side { _surface = surface, _sign = turned, Middle = middle };
            if (surface is BSplineSurface or BezierSurface)
            {
                side.Strip = Strip.Of(surface, pcurve, f, l, first, last);
                return side.Strip is null ? null : side;
            }
            if (surface is not (PlaneSurface or CylindricalSurface or ConicalSurface or SphericalSurface))
            {
                return null;
            }
            var here = new Homogeneous(Vector.Constant(new Vector3D(0, 0, 0)), [1]);
            Vector3D gradient = side.Gradient(middle, here).First;
            double agree = gradient.Dot(du.Cross(dv));
            if (agree == 0 || double.IsNaN(agree))
            {
                return null;
            }
            side._sign = turned * Math.Sign(agree);
            return side;
        }

        public Vector Normal(double from, double to, Point3D center, Homogeneous? point) =>
            (Strip is { } strip ? strip.Normal(from, to, center) : Gradient(center, point ?? new Homogeneous(Vector.Constant(new Vector3D(0, 0, 0)), [1]))).Times(_sign);

        // The gradient of the surface's equation at a point given from the center
        private Vector Gradient(Point3D center, Homogeneous point)
        {
            Vector From(Point3D origin) => point.Point.Minus(Vector.Constant(new Vector3D(center, origin)).Times(point.Weight));
            switch (_surface)
            {
                case PlaneSurface plane:
                    return Vector.Constant(new Vector3D(plane.Plane.Axis.Direction));
                case CylindricalSurface cylinder:
                {
                    Vector r = From(cylinder.Cylinder.Origin);
                    var axis = new Vector3D(cylinder.Cylinder.Axis.Direction);
                    return r.Minus(Vector.Constant(axis).Times(r.Dot(Vector.Constant(axis))));
                }
                case ConicalSurface cone:
                {
                    Vector r = From(cone.Cone.Apex);
                    var axis = new Vector3D(cone.Cone.Axis.Direction);
                    double cos = Math.Cos(cone.Cone.SemiAngle.Radians);
                    return r.Minus(Vector.Constant(axis).Times(r.Dot(Vector.Constant(axis))).Times(1 / (cos * cos)));
                }
                default:
                    return From(((SphericalSurface)_surface).Sphere.Origin);
            }
        }
    }

    // A B-spline face along a line of its parameters: the curve there, and the derivative across it, both homogeneous B-splines
    private sealed class Strip
    {
        private Spline _curve = null!, _along = null!, _across = null!;
        private double _start, _slope, _sign;

        public static Strip? Of(Surface surface, Curve2D pcurve, double f, double l, double first, double last)
        {
            Point2D p = pcurve.Value(f), q = pcurve.Value(l);
            // A line of one parameter, run evenly
            if (pcurve is TrimmedCurve2D trimmed)
            {
                pcurve = trimmed.BasisCurve;
            }
            if (pcurve is not (LineCurve2D or BSplineCurve2D { Degree: 1, KnotCount: 2 } or BezierCurve2D { Degree: 1 }))
            {
                return null;
            }
            (int uDegree, int vDegree, double[] uKnots, double[] vKnots) = surface switch
            {
                BSplineSurface { IsUPeriodic: false, IsVPeriodic: false } s => (s.UDegree, s.VDegree, s.UKnotSequence.ToArray(), s.VKnotSequence.ToArray()),
                BezierSurface s => (s.UDegree, s.VDegree, s.UKnotSequence.ToArray(), s.VKnotSequence.ToArray()),
                _ => (0, 0, [], []),
            };
            if (uDegree < 1 || vDegree < 1)
            {
                return null;
            }
            double du = Math.Abs(q.X - p.X), dv = Math.Abs(q.Y - p.Y);
            double uRange = uKnots[^1] - uKnots[0], vRange = vKnots[^1] - vKnots[0];
            bool alongU;
            if (dv <= 1e-14 * vRange && du > 0)
            {
                alongU = true;
            }
            else if (du <= 1e-14 * uRange && dv > 0)
            {
                alongU = false;
            }
            else
            {
                return null;
            }
            (int degree, double[] knots, int cross, double[] crossKnots, double at) = alongU
                ? (uDegree, uKnots, vDegree, vKnots, p.Y) : (vDegree, vKnots, uDegree, uKnots, p.X);
            if (Basis(crossKnots, cross, at) is not { } basis)
            {
                return null;
            }
            int count = knots.Length - degree - 1;
            var curve = new double[count][];
            var across = new double[count][];
            for (int j = 0; j < count; j++)
            {
                double[] c = new double[4], d = new double[4];
                for (int i = 0; i <= cross; i++)
                {
                    int k = basis.First + i;
                    (Point3D pole, double w) = alongU ? Pole(surface, j, k) : Pole(surface, k, j);
                    double[] h = [pole.X * w, pole.Y * w, pole.Z * w, w];
                    for (int x = 0; x < 4; x++)
                    {
                        c[x] += basis.Values[i] * h[x];
                        d[x] += basis.Slopes[i] * h[x];
                    }
                }
                curve[j] = c;
                across[j] = d;
            }
            (double start, double end) = alongU ? (p.X, q.X) : (p.Y, q.Y);
            double slope = (end - start) / (last - first);
            var spline = new Spline(degree, knots, curve);
            return new Strip
            {
                _curve = spline, _along = spline.Derivative(), _across = new Spline(degree, knots, across),
                _start = start - slope * first, _slope = slope, _sign = alongU ? 1 : -1,
            };
        }

        public void AddBreaks(List<double> breaks, double first, double last)
        {
            double before = double.NaN;
            foreach (double knot in _curve.Knots)
            {
                double t = (knot - _start) / _slope;
                if (knot != before && t > first && t < last)
                {
                    breaks.Add(t);
                }
                before = knot;
            }
        }

        public Homogeneous Along(double from, double to, Point3D center) => _curve.Piece(_start + _slope * from, _start + _slope * to, center);

        // The homogeneous derivatives' product, w X' x Y - w_Y X' x X - w' X x Y, which is w^3 times the normal: (X, w) the curve,
        // (X', w') its derivative and (Y, w_Y) the derivative across it
        public Vector Normal(double from, double to, Point3D center)
        {
            (double a, double b) = (_start + _slope * from, _start + _slope * to);
            Homogeneous c = _curve.Piece(a, b, center), along = _along.Piece(a, b, center), across = _across.Piece(a, b, center);
            Vector normal = along.Point.Cross(across.Point);
            if (!_curve.IsPolynomial || !_across.IsWeightless)
            {
                normal = normal.Times(c.Weight).Minus(along.Point.Cross(c.Point).Times(across.Weight)).Minus(c.Point.Cross(across.Point).Times(along.Weight));
            }
            return normal.Times(_sign);
        }

        private static (Point3D, double) Pole(Surface surface, int i, int j) => surface is BSplineSurface s
            ? (s.Pole(i + 1, j + 1), s.Weight(i + 1, j + 1)) : (((BezierSurface)surface).Pole(i + 1, j + 1), ((BezierSurface)surface).Weight(i + 1, j + 1));

        // The basis functions that aren't nought at a parameter, and their derivatives; null at a knot where the derivative may break
        private static (int First, double[] Values, double[] Slopes)? Basis(double[] knots, int degree, double at)
        {
            int count = knots.Length - degree - 1;
            double low = knots[degree], high = knots[count], near = 1e-12 * (high - low);
            if (Math.Abs(at - low) <= near)
            {
                at = low;
            }
            else if (Math.Abs(at - high) <= near)
            {
                at = high;
            }
            else if (at < low || at > high || knots.Count(k => Math.Abs(k - at) <= near) >= degree)
            {
                return null;
            }
            int span = degree;
            while (span < count - 1 && knots[span + 1] <= at)
            {
                span++;
            }
            while (span > degree && knots[span + 1] <= knots[span])
            {
                span--;
            }
            double[] values = [1], lower = [];
            for (int d = 1; d <= degree; d++)
            {
                lower = values;
                values = new double[d + 1];
                for (int i = 0; i < d; i++)
                {
                    double left = knots[span - d + 1 + i], right = knots[span + 1 + i], part = lower[i] / (right - left);
                    values[i] += part * (right - at);
                    values[i + 1] += part * (at - left);
                }
            }
            var slopes = new double[degree + 1];
            for (int i = 0; i < degree; i++)
            {
                double part = degree * lower[i] / (knots[span + 1 + i] - knots[span - degree + 1 + i]);
                slopes[i] -= part;
                slopes[i + 1] += part;
            }
            return (span - degree, values, slopes);
        }
    }

    // The edge's own curve, where neither face gives one: a line, an arc of a circle or an ellipse, or a B-spline
    private sealed class Path
    {
        private Curve3D _curve = null!;
        private Spline? _spline;

        public static Path? Of(Edge edge, double first, double last)
        {
            if (Tool.Curve(edge, out _, out _) is not { } curve)
            {
                return null;
            }
            while (curve is TrimmedCurve3D trimmed)
            {
                curve = trimmed.BasisCurve;
            }
            return curve switch
            {
                LineCurve3D or CircleCurve3D or EllipseCurve3D => new Path { _curve = curve },
                BSplineCurve3D { IsPeriodic: false } s => new Path
                {
                    _curve = s,
                    _spline = new Spline(s.Degree, s.KnotSequence.ToArray(), [.. s.ControlPoints.Zip(s.Weights, static (p, w) => new[] { p.X * w, p.Y * w, p.Z * w, w })]),
                },
                _ => null,
            };
        }

        public void AddBreaks(List<double> breaks, double first, double last)
        {
            if (_spline is { } spline)
            {
                breaks.AddRange(spline.Knots.Distinct().Where(k => k > first && k < last));
            }
            else if (_curve is not LineCurve3D)
            {
                int parts = (int)Math.Ceiling((last - first) / (Math.PI / 2));
                for (int i = 1; i < parts; i++)
                {
                    breaks.Add(first + (last - first) * i / parts);
                }
            }
        }

        public Homogeneous Along(double from, double to, Point3D center)
        {
            if (_spline is { } spline)
            {
                return spline.Piece(from, to, center);
            }
            Vector3D a = new(center, _curve.Value(from)), b = new(center, _curve.Value(to));
            if (_curve is LineCurve3D)
            {
                return new Homogeneous(new Vector([a.X, b.X], [a.Y, b.Y], [a.Z, b.Z]), [1]);
            }
            // An arc: the tangents at its ends meet at the middle control point, of weight the cosine of half its angle
            double half = (to - from) / 2, w = Math.Cos(half);
            Vector3D m = w * a + Math.Sin(half) * _curve.DN(from, 1);
            return new Homogeneous(new Vector([a.X, m.X, b.X], [a.Y, m.Y, b.Y], [a.Z, m.Z, b.Z]), [1, w, 1]);
        }
    }

    // A B-spline of homogeneous points (x, y, z, w)
    private sealed class Spline(int degree, double[] knots, double[][] poles)
    {
        public double[] Knots => knots;

        public bool IsPolynomial { get; } = poles.All(p => p[3] == poles[0][3]);

        public bool IsWeightless { get; } = poles.All(p => p[3] == 0);

        public Spline Derivative()
        {
            var slopes = new double[poles.Length - 1][];
            for (int i = 0; i < slopes.Length; i++)
            {
                double span = knots[i + degree + 1] - knots[i + 1], factor = span > 0 ? degree / span : 0;
                slopes[i] = [.. Enumerable.Range(0, 4).Select(x => factor * (poles[i + 1][x] - poles[i][x]))];
            }
            return new Spline(degree - 1, knots[1..^1], slopes);
        }

        // Its Bernstein coefficients between two parameters of one span (the second may be the lesser), from a center
        public Homogeneous Piece(double a, double b, Point3D center)
        {
            double middle = (a + b) / 2;
            int count = poles.Length, span = degree;
            while (span < count - 1 && knots[span + 1] <= middle)
            {
                span++;
            }
            var pieces = new double[4][];
            for (int x = 0; x < 4; x++)
            {
                pieces[x] = new double[degree + 1];
            }
            double[] c = [center.X, center.Y, center.Z, 0];
            var work = new double[degree + 1];
            for (int x = 0; x < 4; x++)
            {
                for (int i = 0; i <= degree; i++)
                {
                    for (int j = 0; j <= degree; j++)
                    {
                        double[] pole = poles[span - degree + j];
                        work[j] = pole[x] - c[x] * pole[3];
                    }
                    // The blossom at a, degree - i times, and b, i times
                    for (int r = 1; r <= degree; r++)
                    {
                        double at = r <= i ? b : a;
                        for (int j = degree; j >= r; j--)
                        {
                            double left = knots[span - degree + j], right = knots[span + 1 + j - r], part = (at - left) / (right - left);
                            work[j] = (1 - part) * work[j - 1] + part * work[j];
                        }
                    }
                    pieces[x][i] = work[degree];
                }
            }
            return new Homogeneous(new Vector(pieces[0], pieces[1], pieces[2]), pieces[3]);
        }
    }

    private readonly record struct Homogeneous(Vector Point, double[] Weight);

    // Three polynomials of one degree, in Bernstein form
    private readonly record struct Vector(double[] X, double[] Y, double[] Z)
    {
        public int Degree => X.Length - 1;

        public Vector3D First => new(X[0], Y[0], Z[0]);

        public static Vector Constant(Vector3D v) => new([v.X], [v.Y], [v.Z]);

        public double At(int i) => Math.Sqrt(X[i] * X[i] + Y[i] * Y[i] + Z[i] * Z[i]);

        public double Largest() => Enumerable.Range(0, X.Length).Max(At);

        public Vector Times(double factor) => new([.. X.Select(c => c * factor)], [.. Y.Select(c => c * factor)], [.. Z.Select(c => c * factor)]);

        public Vector Times(double[] p) => new(Bernstein.Times(X, p), Bernstein.Times(Y, p), Bernstein.Times(Z, p));

        public Vector Minus(Vector v) => new(Bernstein.Minus(X, v.X), Bernstein.Minus(Y, v.Y), Bernstein.Minus(Z, v.Z));

        public Vector Cross(Vector v) => new(
            Bernstein.Minus(Bernstein.Times(Y, v.Z), Bernstein.Times(Z, v.Y)),
            Bernstein.Minus(Bernstein.Times(Z, v.X), Bernstein.Times(X, v.Z)),
            Bernstein.Minus(Bernstein.Times(X, v.Y), Bernstein.Times(Y, v.X)));

        public double[] Dot(Vector v) => Bernstein.Plus(Bernstein.Plus(Bernstein.Times(X, v.X), Bernstein.Times(Y, v.Y)), Bernstein.Times(Z, v.Z));

        public (Vector, Vector) Halved()
        {
            (double[] x1, double[] x2) = Bernstein.Halved(X);
            (double[] y1, double[] y2) = Bernstein.Halved(Y);
            (double[] z1, double[] z2) = Bernstein.Halved(Z);
            return (new Vector(x1, y1, z1), new Vector(x2, y2, z2));
        }

        // Divided by t while it is nought at 0, and by 1 - t while it is nought at 1
        public Vector WithoutZeroAtStart()
        {
            Vector v = this;
            while (v.Degree > 0 && v.At(0) <= 1e-13 * v.Largest())
            {
                v = new Vector(Without(v.X), Without(v.Y), Without(v.Z));
            }
            return v;

            static double[] Without(double[] c) => [.. Enumerable.Range(1, c.Length - 1).Select(i => c[i] * (c.Length - 1) / i)];
        }

        public Vector WithoutZeroAtEnd()
        {
            Vector r = new Vector([.. X.Reverse()], [.. Y.Reverse()], [.. Z.Reverse()]).WithoutZeroAtStart();
            return new Vector([.. r.X.Reverse()], [.. r.Y.Reverse()], [.. r.Z.Reverse()]);
        }
    }

    private static class Bernstein
    {
        public static double[] Times(double[] a, double[] b)
        {
            int m = a.Length - 1, n = b.Length - 1;
            if (m == 0 || n == 0)
            {
                (double[] many, double one) = m == 0 ? (b, a[0]) : (a, b[0]);
                return [.. many.Select(c => c * one)];
            }
            double[] of = Row(m), by = Row(n), whole = Row(m + n), product = new double[m + n + 1];
            for (int i = 0; i <= m; i++)
            {
                for (int j = 0; j <= n; j++)
                {
                    product[i + j] += a[i] * of[i] * (b[j] * by[j]);
                }
            }
            for (int k = 0; k <= m + n; k++)
            {
                product[k] /= whole[k];
            }
            return product;
        }

        public static double[] Plus(double[] a, double[] b) => Sum(a, b, 1);

        public static double[] Minus(double[] a, double[] b) => Sum(a, b, -1);

        public static (double[], double[]) Halved(double[] c)
        {
            int n = c.Length;
            double[] left = new double[n], right = [.. c];
            for (int r = 0; r < n; r++)
            {
                left[r] = right[0];
                for (int i = 0; i < n - 1 - r; i++)
                {
                    right[i] = (right[i] + right[i + 1]) / 2;
                }
            }
            return (left, right);
        }

        private static double[] Sum(double[] a, double[] b, double sign)
        {
            int degree = Math.Max(a.Length, b.Length) - 1;
            double[] x = Raised(a, degree), y = Raised(b, degree);
            return [.. x.Zip(y, (p, q) => p + sign * q)];
        }

        private static double[] Raised(double[] c, int degree) => c.Length - 1 == degree ? c : Times(c, [.. Enumerable.Repeat(1.0, degree - c.Length + 2)]);

        // The binomial coefficients of a degree
        private static double[] Row(int n)
        {
            var row = new double[n + 1];
            row[0] = 1;
            for (int i = 1; i <= n; i++)
            {
                row[i] = row[i - 1] * (n - i + 1) / i;
            }
            return row;
        }
    }
}
