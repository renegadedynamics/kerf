namespace Kerf.Modeling;

public static partial class ModelShapeOperations
{
    extension<T>(T shape) where T : ModelShape
    {
        /// <summary>
        /// A copy whose given vertices, edges or faces carry <paramref name="tag"/> as well, so that other features can find
        /// them by it (<see cref="ModelShape.Tagged(string)"/>, <see cref="Selector.Tagged"/>). A tag may be on many
        /// sub-shapes, and a sub-shape may carry many tags; tagging one again with the tag it has changes nothing. The tags
        /// stay with this object and its placed copies (<c>Moved</c>, <c>Located</c>), not with what operations build from it
        /// (decision 83003).
        /// </summary>
        /// <exception cref="ArgumentNullException"><paramref name="tag"/> or <paramref name="subShapes"/> is null.</exception>
        /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text (1 to 32 letters, digits, '-' and '_',
        /// starting with a letter); nothing is given; or a sub-shape isn't a vertex, edge or face of this object as it is
        /// now.</exception>
        public T WithTag(string tag, params IEnumerable<IShape> subShapes)
        {
            TagTable.Checked(tag, nameof(tag));
            ArgumentNullException.ThrowIfNull(subShapes);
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
            ArgumentNullException.ThrowIfNull(subShapes);
            return (T)shape.WithTagsCore(subShapes.Select(s => (tag, (IShape)s)), nameof(subShapes));
        }

        /// <summary>A copy carrying every tag given, each on its vertex, edge or face (see <c>WithTag</c>), made at once.</summary>
        /// <exception cref="ArgumentNullException"><paramref name="tags"/> is null.</exception>
        /// <exception cref="ArgumentException">A tag isn't a tag's text, nothing is given, or a sub-shape isn't a vertex, edge
        /// or face of this object as it is now.</exception>
        public T WithTags(IEnumerable<(string Tag, IShape SubShape)> tags) => (T)shape.WithTagsCore(tags, nameof(tags));

        /// <summary>A copy without <paramref name="tag"/> on anything; this object if it hasn't the tag.</summary>
        /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text.</exception>
        public T WithoutTag(string tag) => (T)shape.WithoutTagCore(tag);
    }
}
