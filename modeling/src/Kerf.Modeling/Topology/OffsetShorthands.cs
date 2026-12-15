namespace Kerf.Modeling;

/// <summary>
/// The offset shorthands on Kerf.Modeling's parts: <c>part.OffsetFaces(faces, distance)</c>, giving what
/// <see cref="Operations.OffsetFaces(Part, IEnumerable{Face}, double)"/> gives and throwing its failure as a
/// <see cref="ModelingException"/>.
/// </summary>
public static class OffsetShorthands
{
    extension(Part part)
    {
        /// <summary>This part with the faces moved by <paramref name="distance"/> along their normals, as
        /// <see cref="Operations.OffsetFaces(Part, IEnumerable{Face}, double)"/> moves them.</summary>
        /// <exception cref="ArgumentNullException"><paramref name="faces"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">No faces are given, or <paramref name="distance"/> is zero or not a
        /// number.</exception>
        /// <exception cref="ArgumentException">The part isn't one solid.</exception>
        /// <exception cref="ModelingException">The faces can't be moved (the kernel's <c>offset.failed</c>, saying why), or a
        /// face isn't this part's own (<see cref="ModelingDiagnostics.ForeignSelection"/>).</exception>
        public Part OffsetFaces(IEnumerable<Face> faces, double distance) =>
            Failures.Step(() =>
            {
                using var checks = Kerf.Booleans.BooleanChecks.Use();
                return Operations.FacesOffsetOrThrow(part, faces, distance);
            });
    }
}
