// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

// A chamfer by a distance and an angle whose distance runs off its reference face onto a face tangent to it (lane FF round 6;
// decision 90626, placeholder). ChFi3d puts the contact on the face chain at the distance, as a chord (decision 90625), and then
// measures the angle from the chain's tangent there: past a flat onto a round, from the round's, not the reference face's. A
// 45° chamfer of 1.5 on a fin 2 thick whose far top edge is rounded 1 came out with a setback of 0.542 down the wall, not 1.5,
// 25.7 mm³ off, valid and silent. Until it's measured from the reference face (0.13.0), it's refused, saying why and how wide
// the face is. A contact that stays on the face is as before; one past a face's end at a sharp edge is 90609's
internal static partial class FilletLimits
{
    /// <summary>
    /// The refusal of the first chamfer by a distance and an angle, on a straight edge with a planar reference face, whose
    /// contact at the distance leaves that face across an edge to a face the algorithm takes as tangent to it; null if none does.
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
            if (OffFaceWidth(shape, spec.Edge, referenceFaces[i], spec.Distance, ref neighbours) is { } width)
            {
                return Diagnostic.Error(FilletDiagnostics.TooLarge,
                    $"The chamfer with a length of {spec.Distance:G6} at {spec.Angle.Value.Degrees:G6}° on {Edges([spec.Edge])} runs off the face it's measured on, "
                    + $"which is {width:G6} wide there, onto a face tangent to it, where its angle would be measured from that face, not this one. "
                    + $"A length of {width:G6} or less keeps it on the face; or chamfer by two lengths, which follows the tangent face.")
                    .WithShapes([spec.Edge, referenceFaces[i]])
                    .WithValue(DiagnosticValue.Limit, width);
            }
        }
        return null;
    }

    // Where the contact at this distance leaves the reference face, at five points along the edge, onto a tangent face: the
    // least distance at which it does (the face's width there), or null. The way in is square to the edge in the face's plane,
    // the side the face lies; the exit is found by halving, and the face's edge there, a line or a circle, by its distance
    private static double? OffFaceWidth(Shape shape, Edge edge, Face face, double distance, ref Neighbours? neighbours)
    {
        var curve = new EdgeCurveAdaptor(edge);
        var surface = new FaceSurfaceAdaptor(face);
        if (curve.GetType() != CurveKind.Line || surface.GetType() != SurfaceKind.Plane)
        {
            return null;
        }
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(face));
        double first = curve.FirstParameter(), last = curve.LastParameter();
        Direction3D along = curve.Line().Direction;
        Direction3D across = surface.Plane().Axis.Direction.Cross(along);
        Point3D middle = curve.Value((first + last) / 2);
        double probe = Math.Min(distance, last - first) * 1e-3;
        if (!Inside(face, middle.Translated(new Vector3D(across) * probe), tolerance))
        {
            across = across.Reversed();
            if (!Inside(face, middle.Translated(new Vector3D(across) * probe), tolerance))
            {
                return null;
            }
        }
        var way = new Vector3D(across);
        double? least = null;
        for (int k = 1; k <= 5; k++)
        {
            Point3D at = curve.Value(first + (last - first) * k / 6);
            if (Inside(face, at.Translated(way * distance), tolerance))
            {
                continue;
            }
            double lo = 0, hi = distance;
            for (int n = 0; n < 60 && hi - lo > tolerance * 1e-3; n++)
            {
                double mid = (lo + hi) / 2;
                if (Inside(face, at.Translated(way * mid), tolerance))
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            Point3D exit = at.Translated(way * lo);
            if (EdgeAt(face, exit, tolerance) is not { } boundary)
            {
                continue;
            }
            neighbours ??= new Neighbours(shape);
            Face[] beyond = [.. neighbours.Faces(boundary).Where(f => !f.IsSame(face))];
            if (beyond.Length == 1 && Kerf.Engine.Fillets.ChFi3d.IsTangentFaces(boundary, face, beyond[0]))
            {
                least = Math.Min(least ?? double.MaxValue, lo);
            }
        }
        return least;
    }

    private static bool Inside(Face face, in Point3D point, double tolerance) =>
        new Kerf.Engine.Classification.FaceClassifier(face, point, tolerance).State() is Containment.In or Containment.On;

    // The face's edge through the point, to ten times the tolerance: a line or a circle, by its distance
    private static Edge? EdgeAt(Face face, in Point3D point, double tolerance)
    {
        Edge? nearest = null;
        double best = 10 * tolerance;
        foreach (Edge edge in face.AllEdges())
        {
            var curve = new EdgeCurveAdaptor(edge);
            double gap;
            switch (curve.GetType())
            {
                case CurveKind.Line:
                    gap = curve.Line().DistanceTo(point);
                    break;
                case CurveKind.Circle:
                    Circle3D circle = curve.Circle();
                    var from = new Vector3D(circle.Origin, point);
                    double up = from.Dot(new Vector3D(circle.Axis.Direction));
                    Vector3D flat = from - new Vector3D(circle.Axis.Direction) * up;
                    gap = Math.Sqrt(up * up + Math.Pow(flat.Magnitude - circle.Radius, 2));
                    break;
                default:
                    continue;
            }
            if (gap <= best)
            {
                best = gap;
                nearest = edge;
            }
        }
        return nearest;
    }
}
