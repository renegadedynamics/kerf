// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

// A chamfer by a distance and an angle whose distance runs off its reference face onto a face tangent to it (lane FF round 6;
// decision 3200). ChFi3d puts the contact on the face chain at the distance, as a chord (decision 3199), and then
// measures the angle from the chain's tangent there: past a flat onto a round, from the round's, not the reference face's. A
// 45° chamfer of 1.5 on a fin 2 thick whose far top edge is rounded 1 came out with a setback of 0.542 down the wall, not 1.5,
// 25.7 mm³ off, valid and silent. Until it's measured from the reference face (0.13.0), it's refused, saying why and how far
// from the edge the face meets the tangent one. A contact that stays on the face is as before; one past a face's end at a sharp
// edge is 3183's. Exact on a straight edge, and on a whole circle with the face's tangent edges circles about its centre or
// lines; elsewhere refused wherever a tangent edge comes within the length of the edge (review 4's S1)
internal static partial class FilletLimits
{
    /// <summary>
    /// The refusal of the first chamfer by a distance and an angle, with a planar reference face, whose contact at the distance
    /// leaves that face across an edge to a face the algorithm takes as tangent to it; null if none does.
    /// </summary>
    public static Diagnostic? AngleOffFace(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces)
    {
        Neighbours? neighbours = null;
        for (int i = 0; i < specs.Length; i++)
        {
            EdgeChamfer spec = specs[i];
            if (spec.Angle is null || referenceFaces[i].IsDefault)
            {
                continue;
            }
            if (OffFaceWidth(shape, spec.Edge, referenceFaces[i], spec.Distance, ref neighbours) is not { } off)
            {
                continue;
            }
            double tolerance = Math.Max(Tolerance, Tool.Tolerance(referenceFaces[i]));
            string asked = $"The chamfer with a length of {spec.Distance:G12} at {spec.Angle.Value.Degrees:G6}° on {Edges([spec.Edge])}";
            const string instead = "or chamfer by two lengths, which follows the tangent face.";
            Diagnostic refused;
            if (off.Width <= tolerance)
            {
                // The face narrows to nothing where a tangent edge meets the edge (an ellipse's ends on it): no length fits, so no
                // limit is given (review 5's N4)
                refused = Diagnostic.Error(FilletDiagnostics.TooLarge,
                    $"{asked} runs off the face it's measured on onto a face tangent to it, which meets the edge itself, so the face narrows to "
                    + $"nothing there: its angle would be measured from the tangent face, not this one. No length keeps it on the face; {instead}");
            }
            else if (off.Bound)
            {
                // A part of a circle, or another edge: only that a tangent edge comes that near is known (review 5's N3)
                refused = Diagnostic.Error(FilletDiagnostics.TooLarge,
                    $"{asked} may run off the face it's measured on onto a face tangent to it: an edge of the face with a tangent face across it "
                    + $"comes within {off.Width:G6} of the edge, and on an edge like this one where the chamfer meets the face isn't followed, so it "
                    + $"isn't built, as its angle could be measured from the tangent face, not this one. A length of {off.Width:G6} or less "
                    + $"keeps it clear; {instead}")
                    .WithValue(DiagnosticValue.Limit, off.Width);
            }
            else
            {
                refused = Diagnostic.Error(FilletDiagnostics.TooLarge,
                    $"{asked} runs off the face it's measured on onto a face tangent to it, which that face meets {off.Width:G6} from the edge: its "
                    + $"angle would be measured from the tangent face, not this one. A length of {off.Width:G6} or less keeps it on the face; {instead}")
                    .WithValue(DiagnosticValue.Limit, off.Width);
            }
            return refused.WithShapes([spec.Edge, referenceFaces[i]]);
        }
        return null;
    }

    // How far from the edge, into the face, its contacts at this distance first reach an edge of the face with a tangent face across
    // it: the least such depth, or null where none does. Only the face's edges with a curved face across that ChFi3d takes as
    // tangent are asked, so a face with none costs a look at its neighbours (review 4's S3). The region the chamfer takes from the
    // face, the edge's points to their depth along the way in square to the edge, is a rectangle on a straight edge and a ring on a
    // whole circle: a tangent edge is asked where it runs in that region's inside, exactly for lines and circles (each piece of it
    // between where its depth or its place along the edge reaches the region's bounds, or turns, is in or out as its middle is);
    // other curves at 65 points. Such a piece counts where the contact on the way in through it, at its ends or middle, is off the
    // face: a length that spans a hole with a rounded rim lands on the face beyond it, measured from it as asked
    // Bound: only that a tangent edge comes this near the edge is known (a part of a circle, or another edge)
    // outerOnly: only the edges of the face's outer wire (the cut's question, where a hole within the face is the cut's own)
    private static (double Width, bool Bound)? OffFaceWidth(Shape shape, Edge edge, Face face, double distance, ref Neighbours? neighbours, bool outerOnly = false)
    {
        var surface = new FaceSurfaceAdaptor(face);
        if (surface.GetType() != SurfaceKind.Plane)
        {
            return null;
        }
        neighbours ??= new Neighbours(shape);
        List<Edge>? tangent = null;
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        // On a straight edge, a straight boundary whose two ends lie on one side of the edge's line, in the face's plane, further from
        // it than the distance (and the tolerance), lies wholly outside the region the chamfer takes (its distance from the line is
        // linear along it), so whether its face across is tangent needn't be asked: ChFi3d's tangency test samples the edge, and a
        // flat's far edge onto a round, beside a chamfer that stays on the flat, is the common case (lane SCP's cost; decision 93503,
        // placeholder). Exact: it skips only edges the region can't reach, so the answer is unchanged
        var straight = new EdgeCurveAdaptor(edge);
        Line3D? line = straight.GetType() == CurveKind.Line ? straight.Line() : null;
        Vector3D sideways = line is { } onLine ? new Vector3D(surface.Plane().Axis.Direction.Cross(onLine.Direction)) : default;
        double clear = distance + Math.Max(Tolerance, Tool.Tolerance(face));
        foreach (Edge boundary in outerOnly ? BrepTools.OuterWire(face).AllEdges() : face.AllEdges())
        {
            if (boundary.IsSame(edge) || !seen.Add(boundary) || Tool.Degenerated(boundary))
            {
                continue;
            }
            if (line is { } l && new EdgeCurveAdaptor(boundary) is { } far && far.GetType() == CurveKind.Line)
            {
                double s0 = new Vector3D(l.Origin, far.Value(far.FirstParameter())).Dot(sideways);
                double s1 = new Vector3D(l.Origin, far.Value(far.LastParameter())).Dot(sideways);
                if ((s0 > clear && s1 > clear) || (s0 < -clear && s1 < -clear))
                {
                    continue;
                }
            }
            Face[] beyond = [.. neighbours.Faces(boundary).Where(f => !f.IsSame(face))];
            // A plane across is tangent only where it's the same plane, whose angle is this face's
            if (beyond.Length == 1 && new FaceSurfaceAdaptor(beyond[0]).GetType() != SurfaceKind.Plane
                && Kerf.Engine.Fillets.ChFi3d.IsTangentFaces(boundary, face, beyond[0]))
            {
                (tangent ??= []).Add(boundary);
            }
        }
        if (tangent is null)
        {
            return null;
        }
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(face));
        Direction3D normal = surface.Plane().Axis.Direction;
        var curve = new EdgeCurveAdaptor(edge);
        double first = curve.FirstParameter(), last = curve.LastParameter();
        Point3D middle = curve.Value((first + last) / 2);
        double probe = Math.Min(distance, tolerance * 1e3);
        Region? region = null;
        if (curve.GetType() == CurveKind.Line)
        {
            Direction3D along = curve.Line().Direction;
            Direction3D across = normal.Cross(along);
            if (!Inside(face, middle.Translated(new Vector3D(across) * probe), tolerance))
            {
                across = across.Reversed();
                if (!Inside(face, middle.Translated(new Vector3D(across) * probe), tolerance))
                {
                    return null;
                }
            }
            region = new Region(curve.Value(first), along, across, null, last - first, distance);
        }
        else if (curve.GetType() == CurveKind.Circle && last - first >= 2 * Math.PI - 1e-9)
        {
            Circle3D circle = curve.Circle();
            if (Math.Abs(circle.Axis.Direction.Dot(normal)) >= 1 - 1e-9)
            {
                var radial = new Vector3D(circle.Origin, middle);
                radial -= new Vector3D(normal) * radial.Dot(new Vector3D(normal));
                double side = Inside(face, middle.Translated(radial.Normalized() * probe), tolerance) ? 1
                            : Inside(face, middle.Translated(radial.Normalized() * -probe), tolerance) ? -1 : 0;
                if (side == 0)
                {
                    return null;
                }
                region = new Region(circle.Origin, normal, normal, (circle.Radius, side), 0, distance);
            }
        }
        double? least = null;
        bool bound = region is null;
        foreach (Edge boundary in tangent)
        {
            double? depth;
            if (region is { } known)
            {
                depth = known.Entered(face, new EdgeCurveAdaptor(boundary), tolerance);
            }
            else
            {
                // A part of a circle, or another curve: refused wherever the tangent edge comes within the length of the edge, which is
                // never short of where the contact meets it
                var gap = new DistanceShapeShape(edge, boundary);
                depth = gap.IsDone && gap.Value() < distance - tolerance ? gap.Value() : null;
            }
            if (depth is { } d)
            {
                least = Math.Min(least ?? double.MaxValue, d);
            }
        }
        return least is { } width ? (width, bound) : null;
    }

    // The region a chamfer takes from its reference face: on a straight edge from Origin along Along for Length, the way in Across;
    // on a whole circle (Ring: its radius, and +1 where the face lies outside it) about Origin, its plane square to Along
    private readonly record struct Region(Point3D Origin, Direction3D Along, Direction3D Across, (double Radius, double Side)? Ring, double Length,
                                          double Depth)
    {
        // Where a point is: along the edge (nought on a ring) and its depth in from it
        private (double Place, double In) At(in Point3D p)
        {
            var from = new Vector3D(Origin, p);
            if (Ring is not { } ring)
            {
                return (from.Dot(new Vector3D(Along)), from.Dot(new Vector3D(Across)));
            }
            Vector3D flat = from - new Vector3D(Along) * from.Dot(new Vector3D(Along));
            return (0, ring.Side * (flat.Magnitude - ring.Radius));
        }

        // Whether the contact on the way in through this point, at the region's depth, is off the face
        private bool ContactOff(Face face, in Point3D p, double tolerance)
        {
            Point3D contact;
            if (Ring is not { } ring)
            {
                contact = Origin.Translated(new Vector3D(Along) * At(p).Place + new Vector3D(Across) * Depth);
            }
            else
            {
                var from = new Vector3D(Origin, p);
                Vector3D flat = from - new Vector3D(Along) * from.Dot(new Vector3D(Along));
                if (flat.Magnitude <= 1e-12)
                {
                    return true;
                }
                contact = Origin.Translated(flat.Normalized() * (ring.Radius + ring.Side * Depth));
            }
            return !Inside(face, contact, tolerance);
        }

        private bool InsideOpen((double Place, double In) q, double tolerance) =>
            q.In > tolerance && q.In < Depth - tolerance && (Ring is not null || (q.Place > tolerance && q.Place < Length - tolerance));

        // The least depth at which the curve runs inside the region, or null where it doesn't
        public double? Entered(Face face, EdgeCurveAdaptor c, double tolerance)
        {
            double t0 = c.FirstParameter(), t1 = c.LastParameter();
            var cuts = new List<double> { t0, t1 };
            switch (c.GetType())
            {
                case CurveKind.Line:
                    LineCuts(c.Line(), t0, t1, cuts);
                    break;
                case CurveKind.Circle:
                    CircleCuts(c.Circle(), t0, t1, cuts);
                    break;
                default:
                    for (int k = 1; k < 64; k++)
                    {
                        cuts.Add(t0 + (t1 - t0) * k / 64);
                    }
                    break;
            }
            cuts.Sort();
            double? least = null;
            for (int k = 0; k + 1 < cuts.Count; k++)
            {
                if (cuts[k + 1] - cuts[k] <= 1e-12)
                {
                    continue;
                }
                if (!InsideOpen(At(c.Value((cuts[k] + cuts[k + 1]) / 2)), tolerance))
                {
                    continue;
                }
                // And the contact there, at the length on the way in that crosses the tangent edge, off the face: past it, not back on
                // the face beyond (a hole with a rounded rim that the length spans), where the angle is measured from the face
                if (!ContactOff(face, c.Value(cuts[k]), tolerance) && !ContactOff(face, c.Value((cuts[k] + cuts[k + 1]) / 2), tolerance)
                    && !ContactOff(face, c.Value(cuts[k + 1]), tolerance))
                {
                    continue;
                }
                double a = At(c.Value(cuts[k])).In, b = At(c.Value(cuts[k + 1])).In;
                least = Math.Min(least ?? double.MaxValue, Math.Max(0, Math.Min(a, b)));
            }
            return least;
        }

        // A line's parameters where its place or depth reaches a bound, or its depth turns (on a ring, the nearest point to the centre)
        private void LineCuts(Line3D line, double t0, double t1, List<double> cuts)
        {
            var p0 = new Vector3D(Origin, line.Origin);
            var d = new Vector3D(line.Direction);
            if (Ring is not { } ring)
            {
                foreach ((Direction3D way, double[] bounds) in new[] { (Along, new[] { 0.0, Length }), (Across, new[] { 0.0, Depth }) })
                {
                    double a = p0.Dot(new Vector3D(way)), b = d.Dot(new Vector3D(way));
                    if (Math.Abs(b) > 1e-12)
                    {
                        foreach (double v in bounds)
                        {
                            Add((v - a) / b, t0, t1, cuts);
                        }
                    }
                }
                return;
            }
            // In the plane: |p0 + t d|² against the ring's bounds' radii, squared
            var n = new Vector3D(Along);
            Vector3D q = p0 - n * p0.Dot(n), e = d - n * d.Dot(n);
            double ee = e.Dot(e), qe = q.Dot(e), qq = q.Dot(q);
            if (ee <= 1e-24)
            {
                return;
            }
            Add(-qe / ee, t0, t1, cuts);
            foreach (double radius in new[] { ring.Radius, ring.Radius + ring.Side * Depth })
            {
                double disc = qe * qe - ee * (qq - radius * radius);
                if (radius > 0 && disc >= 0)
                {
                    Add((-qe - Math.Sqrt(disc)) / ee, t0, t1, cuts);
                    Add((-qe + Math.Sqrt(disc)) / ee, t0, t1, cuts);
                }
            }
        }

        // A circle's angles where its place or depth reaches a bound, or its depth turns: each a + b cos θ + c sin θ
        private void CircleCuts(Circle3D circle, double t0, double t1, List<double> cuts)
        {
            var c0 = new Vector3D(Origin, circle.Origin);
            var x = new Vector3D(circle.XAxis.Direction) * circle.Radius;
            var y = new Vector3D(circle.YAxis.Direction) * circle.Radius;
            if (Ring is not { } ring)
            {
                foreach ((Direction3D way, double[] bounds) in new[] { (Along, new[] { 0.0, Length }), (Across, new[] { 0.0, Depth }) })
                {
                    var w = new Vector3D(way);
                    Trig(c0.Dot(w), x.Dot(w), y.Dot(w), bounds, t0, t1, cuts);
                }
                return;
            }
            var n = new Vector3D(Along);
            Vector3D q = c0 - n * c0.Dot(n), xf = x - n * x.Dot(n), yf = y - n * y.Dot(n);
            // |q + x cos θ + y sin θ|², the circle in the ring's plane (x and y square, the same length there)
            double r0 = ring.Radius, r1 = ring.Radius + ring.Side * Depth;
            Trig(q.Dot(q) + xf.Dot(xf), 2 * q.Dot(xf), 2 * q.Dot(yf), [r0 * r0, r1 * r1], t0, t1, cuts);
        }

        // Where a + b cos θ + c sin θ is each bound, and where it turns, as angles in the curve's range
        private static void Trig(double a, double b, double c, double[] bounds, double t0, double t1, List<double> cuts)
        {
            double rho = Math.Sqrt(b * b + c * c);
            if (rho <= 1e-12)
            {
                return;
            }
            double phi = Math.Atan2(c, b);
            AddAngle(phi, t0, t1, cuts);
            AddAngle(phi + Math.PI, t0, t1, cuts);
            foreach (double v in bounds)
            {
                double cos = (v - a) / rho;
                if (Math.Abs(cos) <= 1)
                {
                    double off = Math.Acos(cos);
                    AddAngle(phi + off, t0, t1, cuts);
                    AddAngle(phi - off, t0, t1, cuts);
                }
            }
        }

        private static void AddAngle(double theta, double t0, double t1, List<double> cuts)
        {
            double turned = t0 + ((theta - t0) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI);
            Add(turned, t0, t1, cuts);
        }

        private static void Add(double t, double t0, double t1, List<double> cuts)
        {
            if (t > t0 && t < t1)
            {
                cuts.Add(t);
            }
        }
    }

    private static bool Inside(Face face, in Point3D point, double tolerance) =>
        new Kerf.Engine.Classification.FaceClassifier(face, point, tolerance).State() is Containment.In or Containment.On;
}
