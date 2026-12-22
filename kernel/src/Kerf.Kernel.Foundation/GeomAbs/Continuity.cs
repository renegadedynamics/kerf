// Port of: src/FoundationClasses/TKMath/GeomAbs/GeomAbs_Shape.hxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Geometry;

/// <summary>The continuity of a curve or surface, in increasing order.</summary>
public enum Continuity
{
    /// <summary>Only geometric continuity.</summary>
    C0 = 0,
    /// <summary>The tangent vectors on either side are collinear with the same orientation.</summary>
    G1 = 1,
    /// <summary>Continuity of the first derivative (so also G1).</summary>
    C1 = 2,
    /// <summary>The normalized normal vectors on either side are equal (for surfaces: B-splines only, the main curvature radii and directions agree at a knot).</summary>
    G2 = 3,
    /// <summary>Continuity of the second derivative.</summary>
    C2 = 4,
    /// <summary>Continuity of the third derivative.</summary>
    C3 = 5,
    /// <summary>Continuity of the derivatives of every order.</summary>
    CN = 6,
}
