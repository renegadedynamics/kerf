namespace Kerf.Modeling;

internal static partial class QuietChecks
{
    /// <summary>
    /// Warns where a flat section starts the sweep more than 1° off square to the path (decision 3675). Two ways to draw one
    /// off square on purpose are left alone: a thread's or a coil's, drawn in a plane through its axis, which leans by the
    /// lead angle all the way along, on a cone or a flat spiral too; and one that stands along the direction the sweep keeps
    /// (<see cref="ModelSweepFrame.Up(Vector3D)"/>), as a rail's plumb section does on a slope. At a
    /// corner, a section square to either edge meeting there is square (decision 89211). The angle said, or 0.
    /// </summary>
    internal static Angle StartSquare(IEnumerable<Face> sections, Wire path, ModelSweepOptions options)
    {
        if (path.Edges() is not { Count: > 0 } edges)
            return default;
        if (!TryTangentAt(path, edges, out var start, out var tangent, out var axis, out var normal, out double drift))
            return default;
        foreach (var section in sections)
        {
            if (!section.TryGetPlane(out var plane))
                continue;
            var square = plane.Axis.Direction.ToVector();
            double tilt = LeansFrom(square, tangent);
            if (tilt <= Leaning)
                continue;
            // In a plane through the axis the path winds round: along that axis, and off the way the path bends only as far as
            // its radius changes along it, on a cone or a flat spiral. The path's own figures are near a cone's to second order
            double slack = Leaning + 0.2 * tilt;
            if (axis != default && Math.Abs(square.Dot(axis)) <= Math.Sin(slack)
                && Math.Abs(Math.Asin(Math.Min(1, Math.Abs(square.Dot(normal)))) - drift) <= slack)
                continue;
            if (options.Frame is ModelSweepFrame.UpFrame up && Math.Abs(square.Dot(up.Direction.Normalized())) <= 1e-6)
                continue;
            if (SquareWhereItIs(section, square, edges, start))
                continue;
            double degrees = tilt * 180 / Math.PI;
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.SweepTilted,
                    Text($"The section starts {degrees:G4}° off square to the path, at ({start.X:G6}, {start.Y:G6}, {start.Z:G6}), so what is swept is narrower across the path than the section. Draw the section square to the path where it starts, on path.PlacementAt(0) for one."))
                .WithValue("degrees", degrees).WithValue("x", start.X).WithValue("y", start.Y).WithValue("z", start.Z).WithShapes(section));
            return Angle.FromRadians(tilt);
        }
        return default;
    }

    // A section drawn away from the path's start is swept from where the path passes it, so it is judged there: at the path's
    // nearest place to it; else where the kernel puts it, the nearest of the places the section's plane meets the path, or the
    // nearer end where it meets none (SurfaceSectionPlacement). Where that is a join, or a closed path's start, it is judged
    // against both edges meeting there: square to either, it is mitred with the other as at any corner, and sweeps all of itself
    // (decision 89211)
    private static bool SquareWhereItIs(Face section, Vector3D square, ShapeList<Edge> edges, Point3D start)
    {
        const int samples = 32;
        var middle = section.Center();
        var (edge, at) = edges.SelectMany(e => Enumerable.Range(0, samples + 1).Select(i => (Edge: e, At: (double)i / samples)))
                              .MinBy(s => s.Edge.PositionAt(s.At).DistanceTo(middle));
        (at, double nearest) = Numerics.MinimizeBounded(u => edge.PositionAt(u).DistanceTo(middle),
                                                       Math.Max(0, at - 1.0 / samples), Math.Min(1, at + 1.0 / samples));
        if (nearest < start.DistanceTo(middle) - Constants.Tolerance && LeansFrom(square, edge.TangentAt(at)) <= Leaning)
            return true;

        double Off(Edge e, double u) => (e.PositionAt(u) - middle).Dot(square);
        var met = new List<(Edge Edge, double At)>();
        foreach (var e in edges)
        {
            met.AddRange(new[] { 0.0, 1.0 }.Where(end => Math.Abs(Off(e, end)) <= Constants.Tolerance).Select(end => (e, end)));
            for (int i = 0; i < samples; i++)
            {
                (double low, double high) = ((double)i / samples, (i + 1.0) / samples);
                double below = Off(e, low);
                if (Math.Abs(below) <= Constants.Tolerance || Math.Abs(Off(e, high)) <= Constants.Tolerance || below * Off(e, high) > 0)
                    continue;
                for (int halving = 0; halving < 40; halving++)
                {
                    double half = (low + high) / 2;
                    (low, high) = below * Off(e, half) > 0 ? (half, high) : (low, half);
                }
                met.Add((e, low));
            }
        }
        if (met.Count == 0)
            met.AddRange(edges.SelectMany(e => new[] { (e, 0.0), (e, 1.0) }));
        double Far((Edge Edge, double At) m) => m.Edge.PositionAt(m.At).DistanceTo(middle);
        double least = met.Min(Far);
        return met.Any(m => Far(m) <= least + Constants.Tolerance && LeansFrom(square, m.Edge.TangentAt(m.At)) <= Leaning);
    }

    // The angle from square to a direction, either way round
    private static double LeansFrom(Vector3D square, Vector3D along) => Math.Atan2(square.CrossMagnitude(along), Math.Abs(square.Dot(along)));

    // The path's start, the way it leaves it, the axis it winds round there (its Darboux vector's direction, a helix's own axis),
    // the way it bends, and the angle at which its radius of curvature changes along it (0 on a circle or a helix, the angle
    // between the path and the circle round the axis on a cone or a spiral). No axis where it is straight
    private static bool TryTangentAt(Wire path, ShapeList<Edge> edges, out Point3D start, out Vector3D tangent, out Vector3D axis, out Vector3D normal, out double drift)
    {
        (start, tangent, axis, normal, drift) = (path.PositionAt(0), default, default, default, 0);
        // The curve of the edge the path starts on, at that end of it
        foreach (var edge in edges)
        {
            if (!edge.TryGetCurve(out var curve, out var range))
                continue;
            foreach (double at in new[] { range.Minimum, range.Maximum })
            {
                if (curve.Evaluate(at).DistanceTo(start) > Constants.Tolerance)
                    continue;
                var d = curve.Derivatives(at, 3);
                double speed = d.FirstDerivative.Magnitude;
                if (speed <= Constants.Tolerance)
                    return false;
                tangent = d.FirstDerivative / speed;
                var binormal = d.FirstDerivative.Cross(d.SecondDerivative);
                double bend = binormal.Magnitude;
                if (bend > 1e-9 * speed * speed * speed)
                {
                    double curvature = bend / (speed * speed * speed), torsion = binormal.Dot(d.ThirdDerivative) / (bend * bend);
                    axis = (tangent * torsion + binormal * (curvature / bend)).Normalized();
                    normal = (binormal / bend).Cross(tangent);
                    double changing = binormal.Dot(d.FirstDerivative.Cross(d.ThirdDerivative)) / (bend * speed * speed * speed)
                                      - 3 * bend * d.FirstDerivative.Dot(d.SecondDerivative) / Math.Pow(speed, 5);
                    drift = Math.Atan(Math.Abs(changing) / (speed * curvature * curvature));
                }
                return true;
            }
        }
        return false;
    }
}
