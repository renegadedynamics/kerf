using Kerf.Sketching.Numerics;

namespace Kerf.Sketching.Solving;

/// <summary>A dimension's value on a sketch's geometry (sketching/docs/equations.md, "Measured values").</summary>
internal static class Measures
{
    public static double Of(SketchConstraint dimension, ConstrainedSketch sketch)
    {
        var refs = dimension.References;
        switch (dimension.Kind)
        {
            case SketchConstraintKind.Distance:
            {
                bool firstLine = IsLine(sketch, refs[0]), secondLine = IsLine(sketch, refs[1]);
                if (firstLine && secondLine)
                {
                    var l1 = (SketchLine)sketch.Entity(refs[0]);
                    return Math.Abs(SignedDistance(l1.Start, (SketchLine)sketch.Entity(refs[1])));
                }

                if (firstLine || secondLine)
                {
                    var line = (SketchLine)sketch.Entity(firstLine ? refs[0] : refs[1]);
                    return Math.Abs(SignedDistance(sketch.Position(firstLine ? refs[1] : refs[0]), line));
                }

                return SketchEntity.Distance(sketch.Position(refs[0]), sketch.Position(refs[1]));
            }

            case SketchConstraintKind.HorizontalDistance:
                return Math.Abs(sketch.Position(refs[1]).X - sketch.Position(refs[0]).X);
            case SketchConstraintKind.VerticalDistance:
                return Math.Abs(sketch.Position(refs[1]).Y - sketch.Position(refs[0]).Y);
            case SketchConstraintKind.Length:
                return ((SketchLine)sketch.Entity(refs[0])).Length;
            case SketchConstraintKind.Radius:
                return Radius(sketch.Entity(refs[0]));
            case SketchConstraintKind.Diameter:
                return 2.0 * Radius(sketch.Entity(refs[0]));
            case SketchConstraintKind.Angle:
            {
                var a = SketchEntity.Axis(sketch.Entity(refs[0]));
                var b = SketchEntity.Axis(sketch.Entity(refs[1]));
                double ux = a.End.X - a.Start.X, uy = a.End.Y - a.Start.Y, vx = b.End.X - b.Start.X, vy = b.End.Y - b.Start.Y;
                return KerfAngles.Atan2Degrees(ux * vy - uy * vx, ux * vx + uy * vy);
            }

            case SketchConstraintKind.SweepAngle:
                var arc = (SketchArc)sketch.Entity(refs[0]);
                return SketchArc.Sweep(arc.Center, arc.Start, arc.End);
            case SketchConstraintKind.MajorRadius:
            {
                var ellipse = (IEllipse)sketch.Entity(refs[0]);
                return SketchEntity.Distance(ellipse.Center, ellipse.MajorAxisEnd);
            }

            case SketchConstraintKind.MinorRadius:
                return ((IEllipse)sketch.Entity(refs[0])).MinorRadius;
            default:
                throw new LayerArgumentException($"'{dimension.Id}' is a {dimension.Kind} constraint, not a dimension.", nameof(dimension));
        }
    }

    private static bool IsLine(ConstrainedSketch sketch, string reference) =>
        !reference.Contains('.') && sketch.TryGetEntity(reference, out var e) && e is SketchLine;

    private static double Radius(SketchEntity entity) => entity is SketchCircle c ? c.Radius : ((SketchArc)entity).Radius;

    // cross(B − A, P − A)/|B − A|: positive on the line's left
    private static double SignedDistance(Point2D p, SketchLine line)
    {
        double dx = line.End.X - line.Start.X, dy = line.End.Y - line.Start.Y;
        double ex = p.X - line.Start.X, ey = p.Y - line.Start.Y;
        double length = Math.Sqrt(dx * dx + dy * dy);
        return length == 0 ? Math.Sqrt(ex * ex + ey * ey) : (dx * ey - dy * ex) / length;
    }
}
