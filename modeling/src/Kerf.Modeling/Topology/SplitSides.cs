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

    /// <summary>Against the splitter from both sides (a twisted sheet, a shell whose faces disagree), or against a face whose
    /// way round couldn't be told: no side to sort it by.</summary>
    Unsided,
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
/// <c>IsSplitToReverse</c>): the normals there are on one line, so their sign is the answer, and where no point inside the
/// image gives normals on one line the image is doubted. The history's own orientation of an image isn't relied on: it
/// follows the face as the Boolean stored it, which needn't be as the splitter has it. No point off the splitter is
/// projected and no margin is needed.
/// </para>
/// <para>
/// Every such face of a piece must agree. A piece touching the splitter from both sides (a sheet with a half twist through a
/// ring, a shell whose faces' normals disagree), or against a doubted image, is <see cref="SplitSide.Unsided"/>: never sorted
/// by a guess. A piece with no face on the splitter is <see cref="SplitSide.None"/>, for the split to judge as one the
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
        var side = doubted || (top && bottom) ? SplitSide.Unsided : top ? SplitSide.Top : bottom ? SplitSide.Bottom : SplitSide.None;
        return (side, against);
    }

    // Whether the image faces as the splitter face does: their normals at a point inside the image, which is on both their
    // surfaces; null where no point tried gives normals on one line
    private static bool? Facing(Face image, Face of)
    {
        if (!image.UVBounds().TryGetValue(out var bounds) || !image.ToSurface().TryGetValue(out var surface)
            || !of.TryGetSurface(out var ofSurface) || ofSurface is null)
            return null;
        foreach (var (fu, fv) in Fractions)
        {
            double u = bounds.U.Minimum + fu * (bounds.U.Maximum - bounds.U.Minimum);
            double v = bounds.V.Minimum + fv * (bounds.V.Maximum - bounds.V.Minimum);
            if (image.Classify(new Point2D(u, v)) is not { IsSuccess: true, Diagnostics.Length: 0 } state || state.Value != Containment.In)
                continue;
            var normal = TopoUtil.FaceNormalVector(image, u, v);
            if (!(normal.Magnitude > 0) || !ofSurface.TryProjectNearest(surface.Evaluate(u, v), out var foot))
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

    // Where in an image's parameters a point inside it is looked for: the middle, then around it
    private static readonly (double U, double V)[] Fractions =
    [
        (0.5, 0.5), (0.25, 0.5), (0.75, 0.5), (0.5, 0.25), (0.5, 0.75),
        (0.25, 0.25), (0.75, 0.25), (0.25, 0.75), (0.75, 0.75),
        (0.1, 0.5), (0.9, 0.5), (0.5, 0.1), (0.5, 0.9),
    ];
}
