using System.Globalization;

namespace Kerf.Modeling;

/// <summary>Frames measured off a part's faces (lane PFA, decision 81212): the plane that touches one at a point, and the plane midway between two.</summary>
public static class DatumFrames
{
    extension(Frame3D)
    {
        /// <summary>
        /// The plane that touches <paramref name="face"/> at <paramref name="at"/>, a point on it: its origin there, Z out of the face's material,
        /// and X along the surface's own U direction. (<c>face.PlacementAt(point)</c> takes the nearest point of the surface, wherever it is.)
        /// </summary>
        /// <returns>The frame, or the failure <see cref="ModelingDiagnostics.DatumFailed"/>: the point isn't on the face, with how far off it is as the
        /// <see cref="DiagnosticValue.Bound"/>, or the face has no one tangent plane there (a cone's tip).</returns>
        /// <exception cref="ArgumentException">The face is empty.</exception>
        public static Result<Frame3D> TangentTo(Face face, Point3D at)
        {
            if (face.IsEmpty)
                throw new LayerArgumentException("The face to touch is empty.", nameof(face));
            return Failures.Try(() =>
            {
                var box = face.BoxWithWarnings();
                var off = face.DistanceTo(at);
                if (off > Within(box, at))
                    throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.DatumFailed, string.Create(CultureInfo.InvariantCulture,
                        $"The point {Formatting.Point(at)} is {off:G6} from the face, so no plane touches the face there. Give a point on it.")).WithShapes([face]).WithValue(DiagnosticValue.Bound, off)]);
                if (!face.AsSurface().TryProjectNearest(at, out var nearest))
                    throw Failures.Expected(DiagnosticCode.NotConverged, "The point couldn't be projected onto the face's surface.", shapes: face);
                var d = face.AsSurface().Derivatives(nearest.U, nearest.V, 1);
                // At a sphere's pole U goes nowhere, though the plane there is plain: from the sphere itself
                if (face.ToSurface().ValueOrFailure().TryGetSphere(out var sphere))
                {
                    var outwards = (nearest.Point - sphere.Origin).Normalized();
                    var middle = face.PositionAt(0.5, 0.5) - sphere.Origin;
                    var normal = face.NormalAt(0.5, 0.5).Dot(middle) < 0 ? -outwards : outwards;
                    return d.DerivativeU.Magnitude > 1e-6 * sphere.Radius ? Frame3D.At(nearest.Point, d.DerivativeU, normal) : Frame3D.At(nearest.Point, zDirection: normal);
                }
                var z = d.DerivativeU.Cross(d.DerivativeV);
                if (!(z.Magnitude > 1e-9 * d.DerivativeV.Magnitude * Math.Max(d.DerivativeV.Magnitude, box.Diagonal)))
                    throw Failures.Expected(ModelingDiagnostics.DatumFailed, $"The face has no one tangent plane at {Formatting.Point(at)}: it comes to a point there.", shapes: face);
                return Frame3D.At(nearest.Point, d.DerivativeU, face.Orientation == Orientation.Reversed ? -z : z);
            });
        }

        /// <summary>
        /// The plane midway between two flat faces: halfway between parallel ones, or halving the angle between two that aren't, the way that has a
        /// face each side of it. Its origin is midway between the faces' centers (moved square onto it), its Z from the first towards the
        /// second, and its X along the first's own X direction or, where the faces' planes cross, along their crossing.
        /// </summary>
        /// <returns>The frame, or a failure: <see cref="ModelingDiagnostics.NotPlanar"/> for a face that isn't flat, and
        /// <see cref="ModelingDiagnostics.DatumFailed"/> where a face's center lies on the line their planes cross in, so which of the two halving planes is
        /// between them isn't told.</returns>
        /// <exception cref="ArgumentException">A face is empty.</exception>
        public static Result<Frame3D> Between(Face first, Face second)
        {
            if (first.IsEmpty || second.IsEmpty)
                throw new LayerArgumentException("A face to go between is empty.", first.IsEmpty ? nameof(first) : nameof(second));
            return Failures.Try(() =>
            {
                Shape[] bent = [.. new[] { first, second }.Where(f => !f.TryGetPlane(out _)).Select(f => (Shape)f)];
                if (bent.Length > 0)
                    throw Failures.Expected(ModelingDiagnostics.NotPlanar, "The plane midway between two faces needs both to be flat.", shapes: bent);
                var (a, b) = (Frame3D.Of(first), Frame3D.Of(second));
                var (n, m) = (a.ZDirection.ToVector(), b.ZDirection.ToVector());
                var middle = a.Origin + (b.Origin - a.Origin) * 0.5;
                var line = n.Cross(m);
                if (line.Magnitude < 1e-9)
                {
                    var apart = (b.Origin - a.Origin).Dot(n);
                    return Frame3D.At(middle, a.XDirection.ToVector(), apart < 0 ? -n : n);
                }
                // A point of the line the planes cross in, near the faces: from the middle, by each plane's distance
                var (da, db) = ((middle - a.Origin).Dot(n), (middle - b.Origin).Dot(m));
                var k = n.Dot(m);
                var s2 = line.Dot(line);
                var on = middle - n * ((da - k * db) / s2) - m * ((db - k * da) / s2);
                line = line.Normalized();
                Vector3D Out(Point3D center) => center - on - line * (center - on).Dot(line);
                var (u, w) = (Out(a.Origin), Out(b.Origin));
                foreach (var (way, face) in new[] { (u, first), (w, second) })
                    if (way.Magnitude <= Math.Max(1e-7, 1e-9 * face.BoxWithWarnings().Diagonal))
                        throw Failures.Expected(ModelingDiagnostics.DatumFailed, "The center of one of the faces lies on the line their planes cross in, so which of the two "
                                                + "planes that halve the angle is between them isn't told.", shapes: [first, second]);
                var towards = w.Normalized() - u.Normalized();
                // The plane's points are as far from the one face's plane as from the other's: worked from the faces, not from the crossing
                // line, which for nearly parallel ones is far off and known poorly
                var side = Math.Abs((n + m).Normalized().Dot(towards)) >= Math.Abs((n - m).Normalized().Dot(towards)) ? 1 : -1;
                var z = n + m * side;
                var move = ((a.Origin - middle).Dot(n) + (b.Origin - middle).Dot(m) * side) / z.Dot(z);
                return Frame3D.At(middle + z * move, line, z.Dot(towards) < 0 ? -z : z);
            });
        }
    }

    private static double Within(in BoundingBox box, Point3D at) =>
        Math.Max(1e-6, 1e-9 * box.Diagonal) + 1e-12 * (Math.Abs(at.X) + Math.Abs(at.Y) + Math.Abs(at.Z));
}
