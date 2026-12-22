// Port of: src/ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_GlueEnum.hxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2017-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Booleans;

/// <summary>
/// The gluing option of the Boolean component's algorithms, which speeds up the intersection of arguments that
/// overlap without real intersections. <see cref="None"/> (the default) switches it off;
/// <see cref="Partial"/> is for partially coinciding shapes (their faces are split, the face/face
/// intersections are skipped); <see cref="Full"/> for fully coinciding ones (vertex/face, edge/face and
/// face/face intersections are skipped). The caller guarantees that the arguments really coincide: the algorithms
/// don't check it, and a wrong option is likely to give a wrong result.
/// </summary>
public enum CoincidentFaces
{
    /// <summary>No gluing: the full intersection, and the default.</summary>
    None,
    /// <summary>For arguments that partially coincide, touching without their faces crossing.</summary>
    Partial,
    /// <summary>For arguments whose coinciding faces are the same faces.</summary>
    Full,
}
