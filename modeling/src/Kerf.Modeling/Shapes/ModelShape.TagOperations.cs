namespace Kerf.Modeling;

public static partial class ModelShapeOperations
{
    extension<T>(T shape) where T : ModelShape
    {
        /// <summary>
        /// A copy whose given vertices, edges or faces carry <paramref name="tag"/> as well, so that other features can find
        /// them by it (<see cref="ModelShape.Tagged(string)"/>, <see cref="Selector.Tagged"/>). A tag may be on many
        /// sub-shapes, and a sub-shape may carry many tags; tagging one again with the tag it has changes nothing. The tags
        /// go with this object's copies and on to what operations make of the sub-shapes (<see cref="ModelShape.Tagged(string)"/>).
        /// A tag that couldn't be told on this object (<see cref="ModelingDiagnostics.TagUnknown"/>) is settled by this: it is on
        /// what is known of it and on what is given here.
        /// </summary>
        /// <exception cref="ArgumentNullException"><paramref name="tag"/> or <paramref name="subShapes"/> is null.</exception>
        /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text (1 to 32 letters, digits, '-' and '_',
        /// starting with a letter); nothing is given; or a sub-shape isn't a vertex, edge or face of this object as it is
        /// now.</exception>
        public T WithTag(string tag, params IEnumerable<IShape> subShapes)
        {
            TagTable.Checked(tag, nameof(tag));
            LayerArgumentNullException.ThrowIfNull(subShapes);
            return (T)shape.WithTagsCore(subShapes.Select(s => (tag, s)), nameof(subShapes));
        }

        /// <summary>
        /// A copy whose given vertices, edges or faces carry <paramref name="tag"/> as well: the form for a list of one kind,
        /// such as <c>part.WithTag("A", part.Faces().GroupBy(Axis.Z).Last())</c>; see <c>WithTag</c>.
        /// </summary>
        /// <exception cref="ArgumentNullException"><paramref name="tag"/> or <paramref name="subShapes"/> is null.</exception>
        /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text; nothing is given; or a sub-shape isn't
        /// a vertex, edge or face of this object as it is now.</exception>
        public T WithTag<TSub>(string tag, params IEnumerable<TSub> subShapes) where TSub : IShape
        {
            TagTable.Checked(tag, nameof(tag));
            LayerArgumentNullException.ThrowIfNull(subShapes);
            return (T)shape.WithTagsCore(subShapes.Select(s => (tag, (IShape)s)), nameof(subShapes));
        }

        /// <summary>A copy carrying every tag given, each on its vertex, edge or face (see <c>WithTag</c>), made at once.</summary>
        /// <exception cref="ArgumentNullException"><paramref name="tags"/> is null.</exception>
        /// <exception cref="ArgumentException">A tag isn't a tag's text, nothing is given, or a sub-shape isn't a vertex, edge
        /// or face of this object as it is now.</exception>
        public T WithTags(IEnumerable<(string Tag, IShape SubShape)> tags) => (T)shape.WithTagsCore(tags, nameof(tags));

        /// <summary>
        /// A copy carrying <paramref name="tag"/> on the point at <paramref name="fraction"/> of <paramref name="edge"/>'s arc
        /// length from its start, as it runs (decision 3416): a point the edge passes through that is no vertex, and doesn't
        /// split it. <see cref="ModelShape.TaggedPoints(string)"/> finds it, with its edge and fraction; <c>Tagged</c>, which
        /// gives vertices, edges and faces, doesn't. Carried by operations to the piece of the edge that holds the point, as
        /// other tags are.
        /// </summary>
        /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text, <paramref name="edge"/> isn't an edge
        /// of this object as it is now, or <paramref name="fraction"/> isn't from 0 to 1.</exception>
        public T WithTag(string tag, Edge edge, double fraction) => (T)shape.WithMarkCore(tag, edge, fraction, nameof(edge));

        /// <summary>A copy without <paramref name="tag"/> on anything; this object if it hasn't the tag.</summary>
        /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text.</exception>
        public T WithoutTag(string tag) => (T)shape.WithoutTagCore(tag);
    }
}
