namespace Kerf.Modeling;

internal static partial class QuietChecks
{
    /// <summary>
    /// Warns where a flat section starts the sweep more than 1° off square to the path (decision 83502). Two ways to draw one
    /// off square on purpose are left alone: a thread's or a coil's, drawn in a plane through its axis, which leans by the
    /// lead angle all the way along; and one that stands along the direction the sweep keeps
    /// (<see cref="ModelSweepFrame.Up(Vector3D)"/>), as a rail's plumb section does on a slope.
    /// </summary>
    internal static void StartSquare(IEnumerable<Face> sections, Wire path, ModelSweepOptions options)
    {
        if (path.Edges() is not { Count: > 0 } edges)
            return;
        if (!TryTangentAt(path, edges, out var start, out var tangent, out double lead, out var normal))
            return;
        foreach (var section in sections)
        {
            if (!section.TryGetPlane(out var plane))
                continue;
            var square = plane.Axis.Direction.ToVector();
            double tilt = Math.Atan2(square.CrossMagnitude(tangent), Math.Abs(square.Dot(tangent)));
            if (tilt <= Leaning)
                continue;
            if (lead > Leaning && Math.Abs(tilt - lead) <= Leaning && Math.Abs(square.Dot(normal)) <= Math.Sin(Leaning))
                continue;
            if (options.Frame is ModelSweepFrame.UpFrame up && Math.Abs(square.Dot(up.Direction.Normalized())) <= 1e-6)
                continue;
            if (SquareWhereItIs(section, square, edges, start))
                continue;
            double degrees = tilt * 180 / Math.PI;
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.SweepTilted,
                    Text($"The section starts {degrees:G4}° off square to the path, at ({start.X:G6}, {start.Y:G6}, {start.Z:G6}), so what is swept is narrower across the path than the section. Draw the section square to the path where it starts, on path.PlacementAt(0) for one."))
                .WithValue("degrees", degrees).WithValue("x", start.X).WithValue("y", start.Y).WithValue("z", start.Z).WithShapes(section));
            return;
        }
    }

    // A section drawn away from the path's start is swept from where the path passes it, so it is judged there: whether the path's
    // nearest place to it is another than its start, and square to it
    private static bool SquareWhereItIs(Face section, Vector3D square, ShapeList<Edge> edges, Point3D start)
    {
        const int samples = 32;
        var middle = section.Center();
        var (edge, at) = edges.SelectMany(e => Enumerable.Range(0, samples + 1).Select(i => (Edge: e, At: (double)i / samples)))
                              .MinBy(s => s.Edge.PositionAt(s.At).DistanceTo(middle));
        (at, double nearest) = Numerics.MinimizeBounded(u => edge.PositionAt(u).DistanceTo(middle),
                                                       Math.Max(0, at - 1.0 / samples), Math.Min(1, at + 1.0 / samples));
        if (nearest >= start.DistanceTo(middle) - Constants.Tolerance)
            return false;
        var along = edge.TangentAt(at);
        return Math.Atan2(square.CrossMagnitude(along), Math.Abs(square.Dot(along))) <= Leaning;
    }

    // The path's start, the way it leaves it, the angle it climbs at there round its own axis (atan of torsion over
    // curvature, 0 for a flat path), and the way it bends
    private static bool TryTangentAt(Wire path, ShapeList<Edge> edges, out Point3D start, out Vector3D tangent, out double lead, out Vector3D normal)
    {
        (start, tangent, lead, normal) = (path.PositionAt(0), default, 0, default);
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
                    lead = Math.Atan2(Math.Abs(torsion), curvature);
                    normal = (binormal / bend).Cross(tangent);
                }
                return true;
            }
        }
        return false;
    }
}
