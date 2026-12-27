using Kerf.Construction;
using Kerf.Healing;

namespace Kerf.Modeling;

/// <summary>The transformations both forms of a shape's operations share.</summary>
internal static class ShapeTransforms
{
    internal static Transform3D Mirror(Frame3D mirror)
    {
        var ax2 = new Frame3D(mirror.Origin, mirror.ZDirection.ToDirection());
        return new Transform3D().WithMirror(ax2);
    }

    internal static Transform3D Rotation(Axis3D axis, double angle) =>
        new Transform3D().WithRotation(axis, Angle.FromDegrees(angle));

    internal static Transform3D Translation(Vector3D vector) => new Transform3D().WithTranslation(vector);

    internal static Transform3D ScaleAbout(Point3D point, double factor)
    {
        CheckScale(factor);
        return new Transform3D().WithScale(point, factor);
    }

    // A factor of zero collapses a shape to nothing that is still a shape of its kind
    private static void CheckScale(double factor)
    {
        if (factor == 0 || !double.IsFinite(factor))
            throw new LayerArgumentException($"A scale factor must be finite and not zero: this one is {factor}.");
    }

    // Zero is allowed only along an axis the shape has no extent on: a sketch in XY scaled by (2, 1, 0)
    private static void CheckScale(Shape shape, Vector3D factors)
    {
        if (factors.X == 0 || factors.Y == 0 || factors.Z == 0)
        {
            Vector3D size = shape.BoxWithWarnings().Size;
            if (factors.X == 0 && size.X > Constants.Tolerance || factors.Y == 0 && size.Y > Constants.Tolerance || factors.Z == 0 && size.Z > Constants.Tolerance)
                throw new LayerArgumentException($"A scale factor of zero would collapse this shape: {factors.X}, {factors.Y}, {factors.Z} on a size of {size.X}, {size.Y}, {size.Z}.");
        }
        if (factors.X != 0)
            CheckScale(factors.X);
        if (factors.Y != 0)
            CheckScale(factors.Y);
        if (factors.Z != 0)
            CheckScale(factors.Z);
    }

    internal static GeneralTransform3D ScaleMatrix(Shape shape, Vector3D factors, Point3D p)
    {
        CheckScale(shape, factors);
        return ScaleValues(factors, p);
    }

    private static GeneralTransform3D ScaleValues(Vector3D factors, Point3D p) => GeneralTransform3D.FromValues(new double[,]
    {
        { factors.X, 0, 0, p.X * (1 - factors.X) },
        { 0, factors.Y, 0, p.Y * (1 - factors.Y) },
        { 0, 0, factors.Z, p.Z * (1 - factors.Z) },
        { 0, 0, 0, 1 },
    });

    /// <summary>The geometry itself transformed (not just the placement).</summary>
    internal static ShapeWithHistory<Shape> Apply(Shape shape, Transform3D transformation) =>
        Failures.Get(shape.Transformed(transformation, copyGeometry: true), () => "transform");

    /// <summary>The shape with the matrix applied as its affine transform.</summary>
    internal static Shape TransformGeometry(Shape shape, GeneralTransform3D matrix)
    {
        if (matrix.Form == TransformForm.Other)
            // A general affine transform (stretch, shear): only GTransform can apply it, converting geometry to splines
            return Failures.Get(shape.Transformed(matrix, copyGeometry: true), () => "transform").Shape;
        // A similarity: Transform applies it exactly and keeps the geometry types; GTransform would drop its
        // scale factor, which a gp_GTrsf of any recognised form keeps apart from its matrix
        return Failures.Get(shape.Transformed(matrix.ToTransform(), copyGeometry: true), () => "transform").Shape;
    }

    /// <summary>The shape with the matrix applied by the kernel's <c>Transformed</c>, as a plane repositions shapes.</summary>
    internal static Shape TransformedBy(Shape shape, GeneralTransform3D matrix) =>
        TopoUtil.IsNothing(shape) ? shape : Failures.Get(shape.Transformed(matrix.ToTransform()), () => "transform").Shape;

    /// <summary>The shape with the matrix applied keeping every geometry type.</summary>
    internal static Shape TransformShape(Shape shape, GeneralTransform3D matrix) =>
        shape.TryAs(out Vertex vertex) && shape.IsVertex()
            ? Vertex.VertexAt(matrix * vertex.Point)
            : Failures.Get(shape.Transformed(Rigid(matrix.ToTransform())), () => "transform").Shape;

    // The kernel's ToTransform takes a similarity given as a matrix since its decision 1931; keeping the geometry needs it rigid
    private static Transform3D Rigid(Transform3D transform) =>
        Math.Abs(Math.Abs(transform.ScaleFactor) - 1) <= 1e-12
            ? transform
            : throw new InvalidOperationException($"A transformation of the shape keeps its geometry, so it must be rigid; this one scales by {transform.ScaleFactor}.");

    internal static Shape ToSplines(Shape shape, int degree, double? tolerance, bool nurbs)
    {
        if (TopoUtil.IsNothing(shape))
            throw new InvalidOperationException("Cannot approximate an empty shape");
        // The tolerance given, or the fit rule's for the shape (decision 3706, the review of TOL's F7: ModelingTolerances.Curve,
        // 1e-5 of the shape's size, at least 1e-6; 1e-3 whatever the size before)
        double fit = tolerance ?? FitDefault(shape);
        var options = new BSplineApproximationOptions
        {
            Tolerance3D = fit,
            Tolerance2D = fit,
            MaxDegree = degree,
            MaxSegments = 1,
            Continuity3D = Continuity.C0,
            Continuity2D = Continuity.C0,
            LimitDegreeFirst = true,
            Polynomial = !nurbs,
        };
        return Failures.Get(shape.ApproximateBSplines(options), () => "approximate as splines").Shape;
    }

    // The fit rule's tolerance for a shape approximated as splines, stated as a default is (decision 3702)
    private static double FitDefault(Shape shape)
    {
        var (size, extent) = ToleranceSizes.Of(shape);
        return ToleranceSizes.Applied(null, ModelingTolerances.Current.Curve, "spline approximation", size, double.PositiveInfinity, extent, state: false).Value;
    }

    /// <summary>The shape cleaned (best effort: on failure the uncleaned shape is still usable), and the kernel's record.</summary>
    /// <param name="shape">The shape.</param>
    /// <param name="kept">Its edges and vertices to keep as they are, and so the faces and edges either side of them apart; none by default.</param>
    internal static (Shape Shape, ModelHistory? Record) Clean(Shape shape, System.Collections.Immutable.ImmutableArray<Shape> kept = default) =>
        InFrame.Run(CleanNear, WarningLog.OpenIn, shape, kept);

    [NearOrigin]
    private static (Shape Shape, ModelHistory? Record) CleanNear(Shape shape, System.Collections.Immutable.ImmutableArray<Shape> kept)
    {
        if (!shape.Simplify(kept.IsDefaultOrEmpty ? ShapeExtensions.CleanOptions : ShapeExtensions.CleanOptions with { KeptShapes = kept }).TryKeep(out var built))
        {
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.NotCleaned, $"Unable to clean {shape.Describe()}").WithShapes(shape));
            return (shape, null);
        }
        return (TopoUtil.Downcast(built.Shape), ModelHistory.FromHistory(built.History));
    }

    /// <summary>The record after a transformation: the one before, then what the transformation did.</summary>
    internal static ModelHistory ThroughTransform(ModelHistory record, ModelHistory transformation) =>
        new ModelHistory(record.ExistingInputs, record.AddedInputs)
            .Merge(record)
            .Merge(transformation);
}

/// <summary>
/// The operations on the kernel's shapes that return a shape of the same type: <c>edge.Moved(loc)</c> is an
/// <see cref="Edge"/>. They stand for build123d's methods returning <c>Self</c>, and for its mutators (<c>locate</c>,
/// <c>move</c>, setters), which here return a changed copy instead.
/// </summary>
public static class ShapeOperations
{
    extension<T>(T shape) where T : struct, IShape<T>
    {
        private T Narrowed(Shape result) => TopoUtil.IsNothing(result) ? default : result.As<T>();

        /// <summary>A copy placed at <paramref name="placement"/> in the absolute sense, sharing this shape's geometry.</summary>
        public T Located(Placement placement) => shape.IsEmpty ? shape : shape.Narrowed(shape.AsShape().Located(placement));

        /// <summary>A copy moved by <paramref name="placement"/> relative to where it is now, sharing this shape's geometry.</summary>
        public T Moved(Placement placement) => shape.IsEmpty ? shape : shape.Narrowed(shape.AsShape().Moved(placement));

        /// <summary>A copy moved onto <paramref name="frame"/>, relative to where it is now.</summary>
        public T Moved(Frame3D frame) => shape.Moved(Placement.FromFrame(frame));

        /// <summary>A copy with extraneous internal edges removed (the kernel's <c>Simplify</c>).</summary>
        public T Clean()
        {
            if (shape.IsEmpty)
                return shape;
            var before = HistoryLog.Current?.Find(shape.AsShape());
            // A kernel shape can't carry what cleaning warns of (decision 3031)
            var (result, unified) = Failures.Uncarried(() => ShapeTransforms.Clean(shape.AsShape()));
            if (unified is not null)
                result.MadeBy(before is null ? unified : before.Merge(unified.WithInputs([shape.AsShape()], [])));
            return shape.Narrowed(result);
        }

        /// <summary>The shape fixed by the kernel's healing if it isn't valid, else this shape.</summary>
        public T Fix() => shape.IsEmpty || shape.IsValid ? shape : shape.Narrowed(Failures.Uncarried(() => TopoUtil.Fix(shape.AsShape())));

        /// <summary>A copy mirrored about <paramref name="mirrorPlane"/>, without the original (the plane is written out:
        /// decision 3122, the owner's Q5).</summary>
        public T Mirrored(Frame3D mirrorPlane)
        {
            if (shape.IsEmpty)
                return shape;
            var built = Failures.Uncarried(() => ShapeTransforms.Apply(shape.AsShape(), ShapeTransforms.Mirror(mirrorPlane)));
            // Each sub-shape of the copy is its original mirrored, which the transformation's own record says
            return shape.Narrowed(built.Shape.MadeFrom(built.History, [shape.AsShape()]));
        }

        /// <summary>
        /// A copy rotated about <paramref name="axis"/> by <paramref name="angle"/>. With <paramref name="transformGeometry"/>
        /// the geometry is regenerated instead of just changing the placement.
        /// </summary>
        public T Rotated(Axis3D axis, Angle angle, bool transformGeometry = false)
        {
            if (shape.IsEmpty)
                return shape;
            var t = ShapeTransforms.Rotation(axis, angle.Degrees);
            return transformGeometry ? shape.Narrowed(Failures.Uncarried(() => ShapeTransforms.Apply(shape.AsShape(), t).Shape)) : shape.Moved(Placement.FromTransform(t));
        }

        /// <summary>
        /// A copy moved by <paramref name="vector"/>. With <paramref name="transformGeometry"/> the geometry is regenerated instead
        /// of just changing the placement.
        /// </summary>
        public T Translated(Vector3D vector, bool transformGeometry = false)
        {
            if (shape.IsEmpty)
                return shape;
            var t = ShapeTransforms.Translation(vector);
            return transformGeometry ? shape.Narrowed(Failures.Uncarried(() => ShapeTransforms.Apply(shape.AsShape(), t).Shape)) : shape.Moved(Placement.FromTransform(t));
        }

        /// <summary>A copy scaled uniformly about the shape's position. About another center, the kernel's
        /// <c>Scaled(factor, center)</c> (<c>Kerf.Construction</c>), or <c>Operations.Scale(shape, factor, center)</c>.</summary>
        public T Scaled(double factor) => shape.ScaledBy(factor);

        /// <summary>
        /// A copy scaled uniformly about <paramref name="center"/> (default the shape's position). Internal: on a kernel
        /// shape the public <c>Scaled(factor, center)</c> is the kernel's (<c>Kerf.Construction</c>), so code with both
        /// namespaces in scope has one to call (review 2 of R1); Kerf.Modeling's own shapes have theirs.
        /// </summary>
        internal T ScaledBy(double factor, Point3D? center = null) =>
            shape.IsEmpty ? shape : shape.Narrowed(Failures.Uncarried(() => ShapeTransforms.Apply(shape.AsShape(), ShapeTransforms.ScaleAbout(center ?? shape.Placement.Origin, factor)).Shape));

        /// <summary>
        /// A copy scaled by separate factors in X, Y and Z about <paramref name="center"/> (default the shape's position).
        /// Non-uniform scaling may turn the geometry into splines.
        /// </summary>
        public T Scaled(Vector3D factors, Point3D? center = null) =>
            shape.IsEmpty ? shape : shape.Narrowed(Failures.Uncarried(() => ShapeTransforms.TransformGeometry(shape.AsShape(), ShapeTransforms.ScaleMatrix(shape.AsShape(), factors, center ?? shape.Placement.Origin))));

        /// <summary>
        /// A copy with an affine transform applied to its geometry. Handles stretch and skew, at the cost of sometimes
        /// turning lines and circles into splines; <see cref="TransformShape"/> keeps the geometry types.
        /// </summary>
        public T TransformGeometry(GeneralTransform3D matrix) => shape.IsEmpty ? shape : shape.Narrowed(Failures.Uncarried(() => ShapeTransforms.TransformGeometry(shape.AsShape(), matrix)));

        /// <summary>A copy transformed (translation and rotation, chiefly) keeping every geometry type.</summary>
        public T TransformShape(GeneralTransform3D matrix) => shape.IsEmpty ? shape : shape.Narrowed(Failures.Uncarried(() => ShapeTransforms.TransformShape(shape.AsShape(), matrix)));

        /// <summary>A copy with its free-form geometry made B-splines of at most <paramref name="degree"/>; planes and elementary surfaces stay as they are, by ShapeCustom's defaults. A null <paramref name="tolerance"/>, the default, is the fit rule's for the shape (<see cref="ModelingTolerances.Curve"/>, decision 3706: 1e-5 of its size, at least 1e-6; 1e-3 before 0.13).</summary>
        public T ToSplines(int degree = 3, double? tolerance = null, bool nurbs = false) => shape.Narrowed(Failures.Uncarried(() => ShapeTransforms.ToSplines(shape.AsShape(), degree, tolerance, nurbs)));

        /// <summary>A copy with its placement's origin replaced, its turn kept (build123d's <c>position</c> setter). A vertex is moved with its placement: its point (<c>Position</c>) goes to <paramref name="position"/> only where it was at that origin.</summary>
        public T WithPosition(Point3D position) => shape.IsEmpty ? shape : shape.Located(shape.Placement.WithOrigin(position));

        /// <summary>A copy with its placement turned to Euler angles applied in <paramref name="sequence"/> (by default
        /// intrinsic X, then Y, then Z), its origin kept (build123d's <c>orientation</c> setter).</summary>
        public T WithEulerAngles(Angle x, Angle y, Angle z, EulerSequence sequence = EulerSequence.IntrinsicXYZ)
            => shape.IsEmpty ? shape : shape.Located(shape.Placement.WithEulerAngles(x, y, z, sequence));

        /// <summary>This shape as the object of its dimension (<see cref="ModelShape.For"/>), with a label: a kernel shape can't hold one.</summary>
        public ModelShape WithLabel(string label) => ModelShape.For(shape.AsShape()).WithLabel(label);

        /// <summary>This shape as the object of its dimension (<see cref="ModelShape.For"/>), with a colour.</summary>
        public ModelShape WithColor(Color? color) => ModelShape.For(shape.AsShape()).WithColor(color);

        /// <summary>This shape as the object of its dimension (<see cref="ModelShape.For"/>), marked (or not) as construction geometry.</summary>
        public ModelShape WithForConstruction(bool forConstruction = true) => ModelShape.For(shape.AsShape()).WithForConstruction(forConstruction);

        /// <summary>The shape moved by a placement (build123d's <c>placement * shape</c>).</summary>
        public static T operator *(Placement placement, T s) => s.Moved(placement);

        /// <summary>The shape moved onto a plane (build123d's <c>plane * shape</c>).</summary>
        public static T operator *(Frame3D frame, T s) => s.Moved(frame);

        /// <summary>A copy of the shape moved by each placement.</summary>
        public static IReadOnlyList<T> operator *(IEnumerable<Placement> placements, T s) => [.. placements.Select(l => s.Moved(l))];

        /// <summary>A copy of the shape moved onto each plane.</summary>
        public static IReadOnlyList<T> operator *(IEnumerable<Frame3D> frames, T s) => [.. frames.Select(p => s.Moved(p))];
    }
}

/// <summary>
/// The operations on the modelling layer's objects that return an object of the caller's own class: <c>box.Moved(loc)</c>
/// is a Box, with its label, colour and history.
/// </summary>
public static partial class ModelShapeOperations
{
    extension<T>(T shape) where T : ModelShape
    {
        // Placed somewhere else: a copy that may be used beside the original, so its sub-shapes are told apart from the
        // original's (decision 2759, round 4), and the positions it keeps moved with it (decision 3120)
        // A placement that scales leaves no figure true: the copy states nothing, Unverified (decision 3430, round 3)
        private T MovedAs(Shape result, in Transform3D delta)
        {
            var moved = shape.Placed(result).AsMovedCopy().MovedSinceBuilt(delta);
            return (T)(Math.Abs(Math.Abs(delta.ScaleFactor) - 1) > 1e-12 ? moved.WithAssurance(null) : moved);
        }

        // Placed at a placement in the absolute sense: moved by the difference from where it is
        private T LocatedAs(Placement placement)
        {
            if (shape.IsEmpty)
                return shape.MovedAs(TopoUtil.EmptyCompound(), new Transform3D());
            var delta = placement.Transform.Multiplied(shape.Shape.Placement.Transform.Inverted());
            return shape.IsMirroredBy(delta) ? (T)ModelShapeTransforms.Applied(shape, delta, placed: true) : shape.MovedAs(shape.Shape.Located(placement), delta);
        }

        // A placement that mirrors is made part of the geometry of an object with faces, as Mirrored does, with its record of
        // which sub-shape became which: left in the placement, the solid would be inside out (kernel decision 3659). An edge
        // or a wire has no side, and keeps it as its placement
        private bool IsMirroredBy(in Transform3D delta) => delta.IsNegative && !shape.IsEmpty && !shape.Shape.AllFaces().IsEmpty;

        /// <summary>A copy placed at <paramref name="placement"/> in the absolute sense, sharing this object's geometry.</summary>
        /// <remarks>A placement that mirrors is made part of an object's geometry where it has faces, as <c>Moved</c>
        /// says. The copy's own placement then doesn't hold the mirror, so <c>Located(Placement.Identity)</c> doesn't undo it.</remarks>
        public T Located(Placement placement) =>
            // Nothing is nothing wherever it is put
            shape.LocatedAs(placement);

        /// <summary>A copy moved by <paramref name="placement"/> relative to where it is now, sharing this object's geometry.</summary>
        /// <remarks>A placement that mirrors is made part of an object's geometry where it has faces, as <c>Mirrored</c> does, so the
        /// copy is a sound solid sharing nothing with this one, and its placement doesn't hold the mirror (kernel decision 3659).
        /// To place a mirrored part many times, mirror it once and move the copy. Mirroring an assembly does that for the parts
        /// it holds more than once. <c>Reversed</c> isn't needed: it turns the copy inside out.</remarks>
        public T Moved(Placement placement) =>
            shape.IsMirroredBy(placement.Transform) ? (T)ModelShapeTransforms.Applied(shape, placement.Transform, placed: true)
            : shape.MovedAs(shape.IsEmpty ? TopoUtil.EmptyCompound() : shape.Shape.Moved(placement), placement.Transform);

        /// <summary>A copy moved onto <paramref name="frame"/>, relative to where it is now.</summary>
        public T Moved(Frame3D frame) => shape.Moved(Placement.FromFrame(frame));

        /// <summary>
        /// A copy with extraneous internal edges removed (the kernel's <c>Simplify</c>): faces on one surface and edges on one
        /// curve are merged where they meet. What has a tag stays itself: a tagged face or edge is merged only with one that has
        /// the same tags, and a tagged edge or vertex isn't merged away (decision 77003). Without tags nothing is kept apart.
        /// </summary>
        /// <param name="mergeTagged">Whether tagged faces, edges and vertices are merged like any others, as the clean at the end
        /// of a Boolean or an extrusion merges them: what is merged has the tags of all its pieces, and a tag on an edge or vertex
        /// merged away is lost (<see cref="ModelingDiagnostics.TagLost"/>). False by default.</param>
        public T Clean(bool mergeTagged = false)
        {
            if (shape.IsEmpty)
                return shape;
            // A step (decision 3032): what cleaning warns of is the cleaned object's
            return Failures.Step(() =>
            {
                var (cleaned, unified) = ShapeTransforms.Clean(shape.Shape, mergeTagged ? default : shape.KeptByTags());
                if (unified is null)
                    return shape;
                var record = shape.HistoryHere();
                return (T)shape.ThroughStep(cleaned, record is null ? unified : record.Merge(unified.WithInputs([shape.Shape], [])), unified);
            });
        }

        /// <summary>The object fixed by the kernel's healing if it isn't valid, else this object.</summary>
        public T Fix() => shape.IsEmpty || shape.IsValid ? shape : Failures.Step(() => (T)shape.Rewrapped(TopoUtil.Fix(shape.Shape)));

        /// <summary>
        /// A copy mirrored about <paramref name="mirrorPlane"/>, without the original (the plane is written out: decision
        /// 3122, the owner's Q5). A transformation, as a move is: the same step, which still made every face of it
        /// (<see cref="ModelShape.FacesMadeBy(ModelShape, MadeByIncluding)"/>). <see cref="Operations.Mirror(Part, Frame3D)"/> is a
        /// copying step, whose faces are its own. For what was derived from what, both are copies alike: what they copy placed
        /// again (<see cref="ModelShape.FacesDerivedFrom{T}(IEnumerable{T}, ModelShape, bool)"/>).
        /// </summary>
        public T Mirrored(Frame3D mirrorPlane) => (T)ModelShapeTransforms.Applied(shape, ShapeTransforms.Mirror(mirrorPlane));

        /// <summary>
        /// A copy rotated about <paramref name="axis"/> by <paramref name="angle"/>. With <paramref name="transformGeometry"/>
        /// the geometry is regenerated instead of just changing the placement.
        /// </summary>
        public T Rotated(Axis3D axis, Angle angle, bool transformGeometry = false)
        {
            if (shape.IsEmpty)
                return shape;
            var t = ShapeTransforms.Rotation(axis, angle.Degrees);
            return transformGeometry ? (T)ModelShapeTransforms.Applied(shape, t) : shape.Moved(Placement.FromTransform(t));
        }

        /// <summary>
        /// A copy moved by <paramref name="vector"/>. With <paramref name="transformGeometry"/> the geometry is regenerated instead
        /// of just changing the placement.
        /// </summary>
        public T Translated(Vector3D vector, bool transformGeometry = false)
        {
            if (shape.IsEmpty)
                return shape;
            var t = ShapeTransforms.Translation(vector);
            return transformGeometry ? (T)ModelShapeTransforms.Applied(shape, t) : shape.Moved(Placement.FromTransform(t));
        }

        /// <summary>A copy with its placement's origin replaced, its turn kept (build123d's <c>position</c> setter). A vertex is moved with its placement: its point (<c>Position</c>) goes to <paramref name="position"/> only where it was at that origin.</summary>
        public T WithPosition(Point3D position) => shape.IsEmpty ? shape : shape.LocatedAs(shape.Placement.WithOrigin(position));

        /// <summary>A copy with its placement turned to Euler angles applied in <paramref name="sequence"/> (by default
        /// intrinsic X, then Y, then Z), its origin kept (build123d's <c>orientation</c> setter).</summary>
        public T WithEulerAngles(Angle x, Angle y, Angle z, EulerSequence sequence = EulerSequence.IntrinsicXYZ)
            => shape.IsEmpty ? shape : shape.LocatedAs(shape.Placement.WithEulerAngles(x, y, z, sequence));

        /// <summary>A copy with another label.</summary>
        public T WithLabel(string label) => (T)shape.WithLabelCore(label);

        /// <summary>A copy with another colour (or none).</summary>
        public T WithColor(Color? color) => (T)shape.WithColorCore(color);

        /// <summary>A copy marked (or not) as construction geometry.</summary>
        public T WithForConstruction(bool forConstruction = true) => (T)shape.WithForConstructionCore(forConstruction);

        /// <summary>The object moved by a placement (build123d's <c>placement * shape</c>).</summary>
        public static T operator *(Placement placement, T s) => s.Moved(placement);

        /// <summary>The object moved onto a plane (build123d's <c>plane * shape</c>).</summary>
        public static T operator *(Frame3D frame, T s) => s.Moved(frame);

        /// <summary>
        /// A copy of the object moved by each placement: a pattern, one step that made every copy, each remembering what it
        /// copies (<see cref="ModelShape.FacesMadeBy(ModelShape, MadeByIncluding)"/> with <see cref="MadeByIncluding.Copies"/>).
        /// A list of one placement is a pattern of one copy, credited to the pattern; one placement alone moves the object
        /// (<c>placement * part</c>), which stays what its step made. Each copy is the object moved, as a move makes it, so it
        /// answers "derived from" as a moved copy does (<see cref="ModelShape.FacesDerivedFrom{T}(IEnumerable{T}, ModelShape, bool)"/>).
        /// </summary>
        public static IReadOnlyList<T> operator *(IEnumerable<Placement> placements, T s)
        {
            var step = new HistoryStep("Pattern");
            return [.. placements.Select(l => (T)s.Moved(l).CopiedBy(step))];
        }

        /// <summary>A copy of the object moved onto each plane: a pattern, as for placements.</summary>
        public static IReadOnlyList<T> operator *(IEnumerable<Frame3D> frames, T s)
        {
            var step = new HistoryStep("Pattern");
            return [.. frames.Select(p => (T)s.Moved(p).CopiedBy(step))];
        }
    }

    extension(Part shape)
    {
        /// <summary>
        /// A copy scaled uniformly about <paramref name="center"/> (default the object's position). A Part: a scaled object
        /// isn't the object its class describes (a box of other sizes), so the class is given up (decision 3119); label,
        /// colour, history and warnings are kept.
        /// </summary>
        public Part Scaled(double factor, Point3D? center = null) => (Part)ModelShapeTransforms.Scaled(shape, factor, center);

        /// <summary>
        /// A copy scaled by separate factors in X, Y and Z about <paramref name="center"/> (default the object's position), as a
        /// Part (decision 3119). Non-uniform scaling may turn the geometry into splines.
        /// </summary>
        public Part Scaled(Vector3D factors, Point3D? center = null) => (Part)ModelShapeTransforms.Scaled(shape, factors, center);

        /// <summary>
        /// A copy with an affine transform applied to its geometry, as a Part (decision 3119). Handles stretch and skew, at
        /// the cost of sometimes turning lines and circles into splines; <c>TransformShape</c> keeps the geometry types.
        /// </summary>
        public Part TransformGeometry(GeneralTransform3D matrix) => (Part)ModelShapeTransforms.Matrix(shape, matrix, keepTypes: false);

        /// <summary>A copy transformed (translation and rotation, chiefly) keeping every geometry type, as a Part (decision 3119).</summary>
        public Part TransformShape(GeneralTransform3D matrix) => (Part)ModelShapeTransforms.Matrix(shape, matrix, keepTypes: true);

        /// <summary>
        /// A copy with its free-form geometry made B-splines of at most <paramref name="degree"/>, as a Part (decision 3119);
        /// planes and elementary surfaces stay as they are, by ShapeCustom's defaults. It is new geometry, without a record or
        /// lineage: what made it is unknown to <c>Select.New</c> and <c>FacesMadeBy</c>, which say so.
        /// </summary>
        public Part ToSplines(int degree = 3, double? tolerance = null, bool nurbs = false) => (Part)ModelShapeTransforms.Splines(shape, degree, tolerance, nurbs);
    }

    extension(Sketch shape)
    {
        /// <summary>
        /// A copy scaled uniformly about <paramref name="center"/> (default the object's position). A Sketch: a scaled object
        /// isn't the object its class describes (a box of other sizes), so the class is given up (decision 3119); label,
        /// colour, history and warnings are kept.
        /// </summary>
        public Sketch Scaled(double factor, Point3D? center = null) => (Sketch)ModelShapeTransforms.Scaled(shape, factor, center);

        /// <summary>
        /// A copy scaled by separate factors in X, Y and Z about <paramref name="center"/> (default the object's position), as a
        /// Sketch (decision 3119). Non-uniform scaling may turn the geometry into splines.
        /// </summary>
        public Sketch Scaled(Vector3D factors, Point3D? center = null) => (Sketch)ModelShapeTransforms.Scaled(shape, factors, center);

        /// <summary>
        /// A copy with an affine transform applied to its geometry, as a Sketch (decision 3119). Handles stretch and skew, at
        /// the cost of sometimes turning lines and circles into splines; <c>TransformShape</c> keeps the geometry types.
        /// </summary>
        public Sketch TransformGeometry(GeneralTransform3D matrix) => (Sketch)ModelShapeTransforms.Matrix(shape, matrix, keepTypes: false);

        /// <summary>A copy transformed (translation and rotation, chiefly) keeping every geometry type, as a Sketch (decision 3119).</summary>
        public Sketch TransformShape(GeneralTransform3D matrix) => (Sketch)ModelShapeTransforms.Matrix(shape, matrix, keepTypes: true);

        /// <summary>
        /// A copy with its free-form geometry made B-splines of at most <paramref name="degree"/>, as a Sketch (decision 3119);
        /// planes and elementary surfaces stay as they are, by ShapeCustom's defaults. It is new geometry, without a record or
        /// lineage: what made it is unknown to <c>Select.New</c> and <c>FacesMadeBy</c>, which say so.
        /// </summary>
        public Sketch ToSplines(int degree = 3, double? tolerance = null, bool nurbs = false) => (Sketch)ModelShapeTransforms.Splines(shape, degree, tolerance, nurbs);
    }

    extension(Curve shape)
    {
        /// <summary>
        /// A copy scaled uniformly about <paramref name="center"/> (default the object's position). A Curve: a scaled object
        /// isn't the object its class describes (a box of other sizes), so the class is given up (decision 3119); label,
        /// colour, history and warnings are kept.
        /// </summary>
        public Curve Scaled(double factor, Point3D? center = null) => (Curve)ModelShapeTransforms.Scaled(shape, factor, center);

        /// <summary>
        /// A copy scaled by separate factors in X, Y and Z about <paramref name="center"/> (default the object's position), as a
        /// Curve (decision 3119). Non-uniform scaling may turn the geometry into splines.
        /// </summary>
        public Curve Scaled(Vector3D factors, Point3D? center = null) => (Curve)ModelShapeTransforms.Scaled(shape, factors, center);

        /// <summary>
        /// A copy with an affine transform applied to its geometry, as a Curve (decision 3119). Handles stretch and skew, at
        /// the cost of sometimes turning lines and circles into splines; <c>TransformShape</c> keeps the geometry types.
        /// </summary>
        public Curve TransformGeometry(GeneralTransform3D matrix) => (Curve)ModelShapeTransforms.Matrix(shape, matrix, keepTypes: false);

        /// <summary>A copy transformed (translation and rotation, chiefly) keeping every geometry type, as a Curve (decision 3119).</summary>
        public Curve TransformShape(GeneralTransform3D matrix) => (Curve)ModelShapeTransforms.Matrix(shape, matrix, keepTypes: true);

        /// <summary>
        /// A copy with its free-form geometry made B-splines of at most <paramref name="degree"/>, as a Curve (decision 3119);
        /// planes and elementary surfaces stay as they are, by ShapeCustom's defaults. It is new geometry, without a record or
        /// lineage: what made it is unknown to <c>Select.New</c> and <c>FacesMadeBy</c>, which say so.
        /// </summary>
        public Curve ToSplines(int degree = 3, double? tolerance = null, bool nurbs = false) => (Curve)ModelShapeTransforms.Splines(shape, degree, tolerance, nurbs);
    }

    extension(Assembly shape)
    {
        /// <summary>
        /// A copy scaled uniformly about <paramref name="center"/> (default the object's position). A Assembly: a scaled object
        /// isn't the object its class describes (a box of other sizes), so the class is given up (decision 3119); label,
        /// colour, history and warnings are kept.
        /// </summary>
        public Assembly Scaled(double factor, Point3D? center = null) => (Assembly)ModelShapeTransforms.Scaled(shape, factor, center);

        /// <summary>
        /// A copy scaled by separate factors in X, Y and Z about <paramref name="center"/> (default the object's position), as a
        /// Assembly (decision 3119). Non-uniform scaling may turn the geometry into splines.
        /// </summary>
        public Assembly Scaled(Vector3D factors, Point3D? center = null) => (Assembly)ModelShapeTransforms.Scaled(shape, factors, center);

        /// <summary>
        /// A copy with an affine transform applied to its geometry, as a Assembly (decision 3119). Handles stretch and skew, at
        /// the cost of sometimes turning lines and circles into splines; <c>TransformShape</c> keeps the geometry types.
        /// </summary>
        public Assembly TransformGeometry(GeneralTransform3D matrix) => (Assembly)ModelShapeTransforms.Matrix(shape, matrix, keepTypes: false);

        /// <summary>A copy transformed (translation and rotation, chiefly) keeping every geometry type, as a Assembly (decision 3119).</summary>
        public Assembly TransformShape(GeneralTransform3D matrix) => (Assembly)ModelShapeTransforms.Matrix(shape, matrix, keepTypes: true);

        /// <summary>
        /// A copy with its free-form geometry made B-splines of at most <paramref name="degree"/>, as a Assembly (decision 3119);
        /// planes and elementary surfaces stay as they are, by ShapeCustom's defaults. It is new geometry, without a record or
        /// lineage: what made it is unknown to <c>Select.New</c> and <c>FacesMadeBy</c>, which say so.
        /// </summary>
        public Assembly ToSplines(int degree = 3, double? tolerance = null, bool nurbs = false) => (Assembly)ModelShapeTransforms.Splines(shape, degree, tolerance, nurbs);
    }

    extension(ModelShape shape)
    {
        /// <summary>
        /// A copy scaled uniformly about <paramref name="center"/> (default the object's position). A ModelShape: a scaled object
        /// isn't the object its class describes (a box of other sizes), so the class is given up (decision 3119); label,
        /// colour, history and warnings are kept.
        /// </summary>
        public ModelShape Scaled(double factor, Point3D? center = null) => (ModelShape)ModelShapeTransforms.Scaled(shape, factor, center);

        /// <summary>
        /// A copy scaled by separate factors in X, Y and Z about <paramref name="center"/> (default the object's position), as a
        /// ModelShape (decision 3119). Non-uniform scaling may turn the geometry into splines.
        /// </summary>
        public ModelShape Scaled(Vector3D factors, Point3D? center = null) => (ModelShape)ModelShapeTransforms.Scaled(shape, factors, center);

        /// <summary>
        /// A copy with an affine transform applied to its geometry, as a ModelShape (decision 3119). Handles stretch and skew, at
        /// the cost of sometimes turning lines and circles into splines; <c>TransformShape</c> keeps the geometry types.
        /// </summary>
        public ModelShape TransformGeometry(GeneralTransform3D matrix) => (ModelShape)ModelShapeTransforms.Matrix(shape, matrix, keepTypes: false);

        /// <summary>A copy transformed (translation and rotation, chiefly) keeping every geometry type, as a ModelShape (decision 3119).</summary>
        public ModelShape TransformShape(GeneralTransform3D matrix) => (ModelShape)ModelShapeTransforms.Matrix(shape, matrix, keepTypes: true);

        /// <summary>
        /// A copy with its free-form geometry made B-splines of at most <paramref name="degree"/>, as a ModelShape (decision 3119);
        /// planes and elementary surfaces stay as they are, by ShapeCustom's defaults. It is new geometry, without a record or
        /// lineage: what made it is unknown to <c>Select.New</c> and <c>FacesMadeBy</c>, which say so.
        /// </summary>
        public ModelShape ToSplines(int degree = 3, double? tolerance = null, bool nurbs = false) => (ModelShape)ModelShapeTransforms.Splines(shape, degree, tolerance, nurbs);
    }
}

/// <summary>
/// The transformations of objects (decisions 3119 and 3120): a rigid one keeps the class, its history carried and the
/// positions the object keeps moved with it; a scale, a general matrix and splines give the base kind. An assembly's
/// children are transformed each in the assembly's own coordinates and the assembly rebuilt from them, so its
/// <see cref="Assembly.Children"/> stay what it is made of (decision 3123).
/// </summary>
internal static class ModelShapeTransforms
{
    /// <summary>A rigid transformation of the geometry itself (a mirror, a turn or a move with the geometry): the same class.</summary>
    /// <param name="shape">The object.</param>
    /// <param name="transformation">The transformation.</param>
    /// <param name="placed">It is a placement that mirrors: a part an assembly holds more than once is mirrored once.</param>
    internal static ModelShape Applied(ModelShape shape, Transform3D transformation, bool placed = false)
    {
        if (shape.IsEmpty)
            return shape;
        // A step (decision 3032): what the transformation warns of is the copy's; it keeps the object's assurance (3430)
        return Failures.Step(() =>
        {
            Assured.Keeps();
            return AppliedCore(shape, transformation, toBase: false, placed ? new MirroredParts(shape) : null);
        });
    }

    internal static ModelShape Scaled(ModelShape shape, double factor, Point3D? center)
    {
        if (shape.IsEmpty)
            return shape.AsBaseKind();
        var scale = ShapeTransforms.ScaleAbout(center ?? shape.Placement.Origin, factor);
        // A uniform scale keeps the geometry's kind and exactness: the object's assurance stands (decision 3430)
        return Failures.Step(() =>
        {
            Assured.Keeps();
            // Its figures and tolerances scale with it (AppliedCore, each child of an assembly too); its verified result is
            // the original's, not this copy's (rounds 3 and 4)
            return AppliedCore(shape, scale, toBase: true);
        });
    }

    internal static ModelShape Scaled(ModelShape shape, Vector3D factors, Point3D? center) =>
        // The same factor along every axis is a uniform scale, as Scaled(k) (round 4)
        factors.X == factors.Y && factors.Y == factors.Z ? Scaled(shape, factors.X, center)
        : shape.IsEmpty ? shape.AsBaseKind() : Matrix(shape, ShapeTransforms.ScaleMatrix(shape.Shape, factors, center ?? shape.Placement.Origin), keepTypes: false);

    internal static ModelShape Matrix(ModelShape shape, GeneralTransform3D matrix, bool keepTypes) =>
        shape.IsEmpty ? shape.AsBaseKind() : Failures.Step(() => MatrixCore(shape, matrix, keepTypes));

    internal static ModelShape Splines(ModelShape shape, int degree, double? tolerance, bool nurbs) =>
        // The record and lineage name sub-shapes this copy doesn't have, so kept they would answer wrongly
        Failures.Step(() => SplinesCore(shape, degree, tolerance, nurbs));

    private static ModelShape AppliedCore(ModelShape shape, Transform3D transformation, bool toBase, MirroredParts? mirrored = null)
    {
        if (shape is Assembly { Children.Count: > 0 } assembly)
        {
            var local = Local(assembly, transformation);
            var rebuilt = Rebuilt(assembly, c => c.IsEmpty ? (toBase ? c.AsBaseKind() : c) : AppliedCore(c, local, toBase, mirrored));
            // The assembly's own assurance scaled as its children's are (round 4)
            if (Math.Abs(Math.Abs(transformation.ScaleFactor) - 1) > 1e-12)
                rebuilt = (Assembly)rebuilt.WithAssurance(assembly.AssuranceHeld?.Scaled(Math.Abs(transformation.ScaleFactor), transformation));
            // Only a rigid transformation is composed: the field is where the geometry has gone rigidly (decision 3120);
            // AsBaseKind clears it after one that isn't
            rebuilt = (Assembly)rebuilt.WithTagsCopiedFrom(assembly, transformation);
            return toBase ? rebuilt.AsBaseKind() : rebuilt.MovedSinceBuilt(transformation);
        }
        var (made, images) = mirrored?.Of(shape, transformation) ?? Transformed(shape.Shape, transformation);
        ModelShape result;
        if (shape.History is null && shape.Lineage is null)
            result = shape.Rewrapped(made, rigid: true);
        else
        {
            // The same step, moved: its record and who made what, carried through what the transformation did
            // A transformation removes nothing
            var moved = ModelHistory.FromAlgorithm(images, _ => [], _ => false, [shape.Shape], made);
            var record = shape.History is { } before ? ShapeTransforms.ThroughTransform(before, moved) : null;
            result = shape.ThroughStep(TopoUtil.Downcast(made), record, moved, copies: true);
        }
        // A scale carries the object's figures and tolerances scaled, never as they were (rounds 3 and 4)
        if (Math.Abs(Math.Abs(transformation.ScaleFactor) - 1) > 1e-12)
            result = result.WithAssurance(shape.AssuranceHeld?.Scaled(Math.Abs(transformation.ScaleFactor), transformation));
        result = result.WithTagsCopiedFrom(shape, transformation);
        return toBase ? result.AsBaseKind() : result.MovedSinceBuilt(transformation);
    }

    // The shape with its geometry transformed, and what each of its sub-shapes became
    private static (Shape Made, Func<Shape, IReadOnlyList<Shape>> Images) Transformed(Shape shape, in Transform3D transformation)
    {
        var built = ShapeTransforms.Apply(shape, transformation);
        return (built.Shape, s => built.History.Modified(s));
    }

    // The parts an assembly holds more than once, for a placement that mirrors it: each is mirrored once, where it was made,
    // and that copy placed at each of its places, so they share their geometry as the originals do. A part held once is
    // mirrored where it is, as a part on its own is, and keeps its placement
    private sealed class MirroredParts
    {
        private static readonly Transform3D Flip = Transform3D.Mirror(new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitZ));
        private readonly Dictionary<(Shape, Orientation), int> _held = new(HomeComparer.Instance);
        private readonly Dictionary<(Shape, Orientation), Shape> _made = new(HomeComparer.Instance);

        public MirroredParts(ModelShape shape) => Count(shape);

        private void Count(ModelShape shape)
        {
            if (shape is Assembly { Children.Count: > 0 } assembly)
                foreach (var child in assembly.Children)
                    Count(child);
            else if (!shape.IsEmpty)
                _held[Home(shape.Shape)] = _held.GetValueOrDefault(Home(shape.Shape)) + 1;
        }

        private static (Shape, Orientation) Home(Shape shape) => (shape.Located(Placement.Identity), shape.Orientation);

        /// <summary>The mirrored part, sharing its geometry with the others; null for a part held once.</summary>
        public (Shape Made, Func<Shape, IReadOnlyList<Shape>> Images)? Of(ModelShape shape, in Transform3D mirror)
        {
            var at = shape.Shape.Placement.Transform;
            if (at.IsNegative)
                return null;
            var home = Home(shape.Shape);
            if (_held.GetValueOrDefault(home) < 2)
                return null;
            if (!_made.TryGetValue(home, out var flipped))
                _made[home] = flipped = ShapeTransforms.Apply(home.Item1, Flip).Shape;
            var made = flipped.Moved(Placement.FromTransform(mirror.Multiplied(at).Multiplied(Flip)));
            return ModelShape.ImagesOf(shape.Shape, made) is { } images ? (made, s => images.TryGetValue(s, out var image) ? [image] : []) : null;
        }

        private sealed class HomeComparer : IEqualityComparer<(Shape Shape, Orientation Orientation)>
        {
            public static readonly HomeComparer Instance = new();

            public bool Equals((Shape Shape, Orientation Orientation) a, (Shape Shape, Orientation Orientation) b) =>
                a.Orientation == b.Orientation && ShapeComparer.Same.Equals(a.Shape, b.Shape);

            public int GetHashCode((Shape Shape, Orientation Orientation) a) => ShapeComparer.Same.GetHashCode(a.Shape);
        }
    }

    private static ModelShape MatrixCore(ModelShape shape, GeneralTransform3D matrix, bool keepTypes)
    {
        if (shape is Assembly { Children.Count: > 0 } assembly)
        {
            var at = new GeneralTransform3D(assembly.Shape.Placement.Transform);
            var local = at.Inverted().Multiplied(matrix).Multiplied(at);
            return Rebuilt(assembly, c => c.IsEmpty ? c.AsBaseKind() : MatrixCore(c, local, keepTypes)).AsBaseKind();
        }
        var made = keepTypes ? ShapeTransforms.TransformShape(shape.Shape, matrix) : ShapeTransforms.TransformGeometry(shape.Shape, matrix);
        return shape.Rewrapped(made).AsBaseKind();
    }

    private static ModelShape SplinesCore(ModelShape shape, int degree, double? tolerance, bool nurbs)
    {
        if (shape is Assembly { Children.Count: > 0 } assembly)
            return Rebuilt(assembly, c => c.IsEmpty ? c.AsBaseKind() : SplinesCore(c, degree, tolerance, nurbs)).AsBaseKind();
        return shape.Rewrapped(ShapeTransforms.ToSplines(shape.Shape, degree, tolerance, nurbs)).AsBaseKind();
    }

    // The transformation in an assembly's own coordinates, where its children are: P⁻¹·T·P for its placement P
    private static Transform3D Local(Assembly assembly, in Transform3D transformation)
    {
        var at = assembly.Shape.Placement.Transform;
        return at.Inverted().Multiplied(transformation).Multiplied(at);
    }

    // The assembly rebuilt from its children, each transformed, at its own placement (Assembly.WithChildren)
    private static Assembly Rebuilt(Assembly assembly, Func<ModelShape, ModelShape> transform) =>
        assembly.WithChildren([.. assembly.Children.Select(transform)]);
}
