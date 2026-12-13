using System.Collections.Immutable;

namespace Kerf.Modeling;

// A Curvature end's proof on B-spline and Bézier faces (decision 90202): not yet read; their pieces are searched only.
internal static partial class ControlledLoft
{
    /// <summary>A face's B-spline or Bézier patches as the proof reads them.</summary>
    private sealed class PatchFace
    {
        public static PatchFace? Of(Surface surface, Vector3D origin) => null;
    }

    private static PieceOutcome PatchBounded(ProofRow row, Column column, double v, double a, double b, in LoftOnPiece loft, PatchFace patch, Face faceShape, EndProof proof, FaceCache cache, double size, double holds) =>
        new(double.PositiveInfinity, default, default, "");

    /// <summary>Where a span is first cut for the proof: its ends.</summary>
    private static List<double> ProofBreaks(Section section, ImmutableArray<Face> faces, Column column, double v, double lo, double hi, Face hint, FaceCache cache, EndProof proof, double holds) => [lo, hi];
}
