// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Topology;

namespace Kerf.Offsets;

public static partial class OffsetOperations
{
    /// <summary>
    /// Whether two faces of <paramref name="shape"/> cross or touch away from the edges and vertices they share, which its
    /// validity doesn't tell (each face is checked by itself there): null where none do, the error
    /// <see cref="OffsetDiagnostics.FacesMeet"/> naming two that do, or the warning <see cref="OffsetDiagnostics.Unverified"/>
    /// where it couldn't be told (decision 88806). For a caller that chooses between an offset's or a thickening's solid and
    /// another it has, as Kerf.Modeling does; it costs about as much as a Boolean of the shape.
    /// </summary>
    public static Diagnostic? CheckFacesMeet(Shape shape)
    {
        var faces = shape.AllFaces();
        MovedFacesMeet.Meeting met = MovedFacesMeet.Among([.. faces], out Shape[] where);
        return met switch
        {
            MovedFacesMeet.Meeting.Apart => null,
            MovedFacesMeet.Meeting.Unknown => Diagnostic.Warning(OffsetDiagnostics.Unverified, "Whether the shape's faces cross or touch each other away from their edges couldn't be told.").WithShapes(where),
            _ => Diagnostic.Error(OffsetDiagnostics.FacesMeet, $"The shape's faces {(met == MovedFacesMeet.Meeting.Crossing ? "cross" : "touch")} each other away from the edges they share.").WithShapes(where),
        };
    }
}
