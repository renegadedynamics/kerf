// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Topology;

namespace Kerf.Offsets;

public static partial class OffsetOperations
{
    /// <summary>
    /// Whether two faces of a thickened sheet that share a corner, or lie on one surface, cross or touch away from what they share, which neither its
    /// validity nor the general check of a result tells (<see cref="FoldedFaces"/>, decision 88806): null where none do, the error
    /// <see cref="OffsetDiagnostics.FacesMeet"/> naming two that do, or the warning <see cref="DiagnosticCode.CrossingUndecided"/> where it couldn't be told.
    /// </summary>
    internal static Diagnostic? CheckFacesMeet(Shape shape, CancellationToken cancellationToken = default)
    {
        MovedFacesMeet.Meeting met = FoldedFaces.Among([.. shape.AllFaces()], cancellationToken, out Shape[] where);
        return met switch
        {
            MovedFacesMeet.Meeting.Apart => null,
            MovedFacesMeet.Meeting.Unknown => Diagnostic.Warning(DiagnosticCode.CrossingUndecided, "Whether faces of the thickened solid beside each other fold over one another couldn't be told.").WithShapes(where),
            _ => Diagnostic.Error(OffsetDiagnostics.FacesMeet, "The thickened solid can't be made: two of its faces lie over or cross each other away from the edges they share.").WithShapes(where),
        };
    }
}
