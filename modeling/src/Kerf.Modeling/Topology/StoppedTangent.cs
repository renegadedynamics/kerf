namespace Kerf.Modeling;

/// <summary>
/// The direction of a curve where its speed falls to nothing (decision 83503): there the first derivative is nought, or what
/// rounding leaves of it, which points anywhere, and the direction is that of the first derivative that isn't.
/// </summary>
internal static class StoppedTangent
{
    /// <summary>The share of a curve's speed along the way under which it may be stopping, and is looked at.</summary>
    internal const double Slow = 1e-5;

    /// <summary>The curve's speed along the way: the largest of three.</summary>
    internal static double Speed(EdgeCurve curve)
    {
        var (first, last) = (curve.Range.Minimum, curve.Range.Maximum);
        double speed = 0;
        foreach (double at in (ReadOnlySpan<double>)[0.25, 0.5, 0.75])
            speed = Math.Max(speed, curve.Derivative(first + at * (last - first), 1).Magnitude);
        return speed;
    }

    /// <summary>Whether the edge's curve comes to a stop at either end, its speed falling to nothing there.</summary>
    internal static bool StopsAtAnEnd(Edge edge)
    {
        if (edge.IsDegenerate)
            return false;
        var curve = edge.OcctParamAt(0).Curve;
        double slow = Slow * Speed(curve);
        return !(curve.Derivative(curve.Range.Minimum, 1).Magnitude > slow && curve.Derivative(curve.Range.Maximum, 1).Magnitude > slow);
    }

    /// <summary>The way the curve runs, along its own parameter, where it is slow, or null where it has no one direction.</summary>
    internal static Vector3D? At(EdgeCurve curve, double param, Vector3D derivative, double way)
    {
        var (first, last) = (curve.Range.Minimum, curve.Range.Maximum);
        double range = last - first;
        if (!(way > 0) || !(range > 0) || double.IsInfinity(range))
            return derivative.Magnitude > 0 ? derivative : null;
        // An end found by length can lie a hair short of it or past it, where the curve hardly moves, and past it runs back
        bool atEnd = param > 0.5 * (first + last);
        double end = atEnd ? last : first;
        var there = curve.Evaluate(end);
        double far = Math.Max(Math.Abs(there.X), Math.Max(Math.Abs(there.Y), Math.Abs(there.Z)));
        bool isEnd = Math.Abs(param - end) <= 1e-3 * range
                     && curve.Evaluate(param).DistanceTo(there) <= 1e-12 * way * range + 4e-16 * far;
        if (isEnd)
            (param, derivative) = (end, curve.Derivative(end, 1));
        // What rounding leaves of a speed of nought, the curve's distance from the origin counted
        double nought = 1e-12 * way + 1e-14 * far / range;
        if (derivative.Magnitude > nought)
            return derivative;
        double scale = 1;
        for (int order = 2; order <= 3; order++)
        {
            scale *= range;
            var next = curve.Derivative(param, order);
            if (next.Magnitude * scale <= Math.Max(1e-9 * way, 1e3 * nought))
                continue;
            if (order % 2 == 1)
                return next;
            // One that is even points into the curve from either end: out of it at the last. Along the way it is a cusp
            return !isEnd ? null : atEnd ? -next : next;
        }
        return null;
    }
}
