namespace Kerf.Modeling;

internal static partial class QuietChecks
{
    /// <summary>
    /// Warns where <see cref="ModelThickenOptions.NormalOverride"/> doesn't say which side of a face is up (decision 83505): a
    /// flat face it lies in, or a curved one that faces both ways along it, whose middle decided alone.
    /// </summary>
    internal static void ThickenSide(Face face, Vector3D up)
    {
        if (!(up.Magnitude > 0))
            return;
        up = up.Normalized();
        bool flat = face.TryGetPlane(out _);
        bool unclear;
        if (flat)
            unclear = Math.Abs(face.NormalAt().Dot(up)) <= 1e-6;
        else
        {
            bool with = false, against = false;
            for (int i = 0; i < 6 && !(with && against); i++)
                for (int j = 0; j < 6 && !(with && against); j++)
                {
                    double u = (i + 0.5) / 6, v = (j + 0.5) / 6, along = face.NormalAt(u, v).Dot(up);
                    // Only points of the face count, which a trimmed one hasn't everywhere its parameters go
                    if (Math.Abs(along) > Math.Sin(Leaning) && !(along > 0 ? with : against) && face.IsInside(face.PositionAt(u, v)))
                        (with, against) = (with || along > 0, against || along < 0);
                }
            unclear = with && against;
        }
        if (unclear)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.ThickenSideUnclear,
                    (flat ? "The face lies along NormalOverride, which so doesn't say which side of it is up"
                          : "The face looks both with and against NormalOverride, which so doesn't say which side of it is up: the middle of the face decided")
                    + ". Leave NormalOverride out to thicken along the face's own normal, and give the thickness a sign for the side.")
                .WithShapes(face));
    }
}
