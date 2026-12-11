using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>The side of a face or shell a piece of a split lies on, as <see cref="SplitSides"/> reads it.</summary>
internal enum SplitSide
{
    /// <summary>The piece has no face on the splitter: the splitter didn't reach it, so its faces can't say.</summary>
    None,

    /// <summary>On the side the splitter's normal points to.</summary>
    Top,

    /// <summary>On the side away from the splitter's normal.</summary>
    Bottom,

    /// <summary>Against the splitter from both sides (a twisted sheet, a shell whose faces disagree): no side to sort it by.</summary>
    Unsided,

    /// <summary>Against a face of the splitter whose way round couldn't be told (no point inside its image was found): no
    /// side read, so none is given.</summary>
    Unknown,
}

/// <summary>
/// Which side of a face or shell each solid piece of a split lies on, read from the pieces' own faces on the splitter
/// (decision 82004, placeholder).
/// </summary>
/// <remarks>
/// <para>
/// Where a piece meets the splitter, one of its faces is a split image of a splitter face: the split's history names it
/// (<see cref="ShapeHistory.Modified"/> of the splitter face, or the face itself where it came through whole). The piece lies
/// on the side of that face opposite its own outward normal, so it is on top (the side the splitter's normal points to)
/// exactly where its face there faces against the splitter face, and beneath where it faces the same way. That is read in
/// two steps, each said explicitly. The piece's face and the image are one face (<see cref="Shape.IsSame"/>), so how the
/// piece takes it is their orientations: equal, or one reversed. How the image faces against the splitter face, as the
/// splitter has it (its own orientation and its shell's composed in, as its faces are explored), is read once per image by
/// their normals at a point inside the image, which lies on the splitter face's surface (OCCT's own test of a split, its
/// <c>IsSplitToReverse</c>): the normals there are on one line, so their sign is the answer. The point is looked for first
/// at a few fixed fractions of the image's parameter box (its middle and around it), then, as OCCT's <c>PointInFace</c>
/// hatches, from the middle and quarter points of each of the image's edges, a little to either side of the edge's curve in
/// the face's parameters, nearer and nearer: so a face in a band at its box's edge (a ring, a frame, an L or a C section) is
/// found. Only where none of those is in the image with normals on one line is the image doubted. The history's own orientation of an image isn't relied on: it
/// follows the face as the Boolean stored it, which needn't be as the splitter has it. No point off the splitter is
/// projected and no margin is needed.
/// </para>
/// <para>
/// Every such face of a piece must agree. A piece touching the splitter from both sides (a sheet with a half twist through a
/// ring, a shell whose faces' normals disagree) is <see cref="SplitSide.Unsided"/>; one against a doubted image, otherwise
/// agreeing, is <see cref="SplitSide.Unknown"/>: neither is sorted by a guess. A piece with no face on the splitter is <see cref="SplitSide.None"/>, for the split to judge as one the
/// splitter didn't reach. Faces a piece holds internal or external (a splitter ending inside it) aren't counted.
/// </para>
/// <para>Immutable once made; one per split.</para>
/// </remarks>
internal sealed class SplitSides
{
    // Each image of a splitter face in the split's result: the splitter face, and whether the image faces as it does (null:
    // couldn't be told)
    private readonly Dictionary<Shape, (Face Image, Face Of, bool? Along)> _images = new(ShapeComparer.Same);

    /// <summary>The sides of a split's pieces by <paramref name="splitter"/>, a face or shell, from the split's history.</summary>
    internal SplitSides(Shape splitter, ShapeHistory history)
    {
        foreach (var face in splitter.SubShapes<Face>())
        {
            var shape = face.AsShape();
            var modified = history.Modified(shape);
            IEnumerable<Shape> images = modified.Count > 0 ? modified : history.IsRemoved(shape) ? [] : [shape];
            foreach (var image in images)
                if (image.Type == ShapeKind.Face && !_images.ContainsKey(image))
                    _images[image] = ((Face)image, face, Facing((Face)image, face));
        }
    }

    /// <summary>The side <paramref name="piece"/> lies on, and the splitter faces it lies against.</summary>
    internal (SplitSide Side, IReadOnlyList<Face> Against) SideOf(Shape piece)
    {
        bool top = false, bottom = false, doubted = false;
        var against = new List<Face>();
        foreach (var face in piece.SubShapes<Face>())
        {
            if (face.Orientation is not (Orientation.Forward or Orientation.Reversed) || !_images.TryGetValue(face.AsShape(), out var image))
                continue;
            if (!against.Any(f => f.AsShape().IsSame(image.Of.AsShape())))
                against.Add(image.Of);
            if (image.Along is not { } along)
            {
                doubted = true;
                continue;
            }
            // The piece's outward normal there along the splitter's (the piece takes the image as it is and the image faces
            // as the splitter, or both the other way): the piece is beneath it
            bool outwardAlong = (face.Orientation == image.Image.Orientation) == along;
            if (outwardAlong)
                bottom = true;
            else
                top = true;
        }
        var side = top && bottom ? SplitSide.Unsided : doubted ? SplitSide.Unknown : top ? SplitSide.Top : bottom ? SplitSide.Bottom : SplitSide.None;
        return (side, against);
    }

    // Whether the image faces as the splitter face does: their normals at a point inside the image, which is on both their
    // surfaces; null where no point tried gives normals on one line
    private static bool? Facing(Face image, Face of)
    {
        if (!image.UVBounds().TryGetValue(out var bounds) || !image.ToSurface().TryGetValue(out var surface)
            || !of.TryGetSurface(out var ofSurface) || ofSurface is null)
            return null;
        double diagonal = Math.Sqrt(Math.Pow(bounds.U.Maximum - bounds.U.Minimum, 2) + Math.Pow(bounds.V.Maximum - bounds.V.Minimum, 2));
        foreach (var uv in Candidates(image, bounds.U, bounds.V, diagonal))
        {
            if (image.Classify(uv) is not { IsSuccess: true, Diagnostics.Length: 0 } state || state.Value != Containment.In)
                continue;
            var normal = TopoUtil.FaceNormalVector(image, uv.X, uv.Y);
            if (!(normal.Magnitude > 0) || !ofSurface.TryProjectNearest(surface.Evaluate(uv.X, uv.Y), out var foot))
                continue;
            var ofNormal = TopoUtil.FaceNormalVector(of, foot.U, foot.V);
            if (!(ofNormal.Magnitude > 0))
                continue;
            double cos = normal.Normalized().Dot(ofNormal.Normalized());
            if (Math.Abs(cos) >= 0.5)
                return cos > 0;
        }
        return null;
    }

    // Points of an image's parameters to try, lazily: the fixed fractions of its box, then beside each of its edges (the
    // middle, then the quarter points, of the edge's curve on the face), either side of it, a thousandth, a hundred
    // thousandth and ten millionth of the box's diagonal off, as OCCT's PointInFace steps in from an edge
    private static IEnumerable<Point2D> Candidates(Face image, Interval us, Interval vs, double diagonal)
    {
        foreach (var (fu, fv) in Fractions)
            yield return new Point2D(us.Minimum + fu * (us.Maximum - us.Minimum), vs.Minimum + fv * (vs.Maximum - vs.Minimum));
        if (!(diagonal > 0))
            yield break;
        var curves = new List<(Curve2D Curve, Interval Range)>();
        foreach (var edge in image.SubShapes<Edge>())
            if (!edge.IsDegenerate && edge.CurveOnFace(image) is { IsSuccess: true, Value: { } onFace })
                curves.Add(onFace);
        foreach (double step in Steps)
            foreach (double at in At)
                foreach (var (curve, range) in curves)
                {
                    double t = range.Minimum + at * (range.Maximum - range.Minimum);
                    var d = curve.Derivatives(t, 1);
                    double length = d.FirstDerivative.Magnitude;
                    if (!(length > 0))
                        continue;
                    var across = new Vector2D(-d.FirstDerivative.Y / length, d.FirstDerivative.X / length) * (step * diagonal);
                    yield return d.Point + across;
                    yield return d.Point - across;
                }
    }

    // Where along an edge, and how far off it, a point beside it is tried
    private static readonly double[] At = [0.5, 0.25, 0.75];
    private static readonly double[] Steps = [1e-3, 1e-5, 1e-7];

    // Where in an image's parameters a point inside it is looked for: the middle, then around it
    private static readonly (double U, double V)[] Fractions =
    [
        (0.5, 0.5), (0.25, 0.5), (0.75, 0.5), (0.5, 0.25), (0.5, 0.75),
        (0.25, 0.25), (0.75, 0.25), (0.25, 0.75), (0.75, 0.75),
        (0.1, 0.5), (0.9, 0.5), (0.5, 0.1), (0.5, 0.9),
    ];
}
