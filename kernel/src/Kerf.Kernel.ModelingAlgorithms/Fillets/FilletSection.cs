// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Fillets;

/// <summary>The curve of a fillet's section, square to the edge.</summary>
public enum FilletSection
{
    /// <summary>The arc of the rolling ball: tangent to the faces beside the edge, its curvature 1 / r. The default.</summary>
    Circular,

    /// <summary>
    /// A section that leaves each face with that face's own curvature (G2), so that reflections run on over the join without a kink.
    /// </summary>
    /// <remarks>
    /// <para><b>The size is not this section's own radius.</b> It is the radius of the ball whose contacts the section runs between: the
    /// round starts and ends on the lines where the circular round of the same radius does. Between them it isn't an arc: its
    /// curvature is the faces' own at the ends and rises to a peak near each, with a flatter strip between: between square flat faces a radius of
    /// 0.60 r at 13% of the section's length from each contact, and 1.39 r in the middle.</para>
    /// <para>Between flat faces the section takes off, or on an inside edge adds, the same area as the circular round's. Beside a curved face the area
    /// differs a little from the circular round's (2.368 mm² against 2.250 for a ball of 2 between a plate and a pipe of radius 10 sunk 4 into it).</para>
    /// <para><b>Built</b> on straight edges between two flat faces, or a flat face and the outside of a cylinder along the edge (the ball outside it), and on
    /// circular edges between a cylinder and a plane square to its axis, each with nothing else in the round's way: a straight edge's ends on planes at 2.9 degrees or more
    /// to the edge, or on cylinders whose axis is at 12.9 degrees or more to it and that the round's border doesn't only just touch; an arc's on planes through its axis. <b>Refused</b>, with <see cref="FilletDiagnostics.SectionNotBuilt"/>: edges that meet at a corner, join
    /// smoothly or turn by less than about 5.7 degrees aren't made with this section yet (round them with the circular section, or choose edges that don't meet), nor are radii that vary, a straight edge with the ball inside a cylinder (this section would pass through the flat face close to its contact) or between two
    /// cylinders, and any other face or curve. A circular round may do there.</para>
    /// <para><b>After a round of this section</b>, this section can't be used on an edge that meets it at a sharp corner. Nor is the circular one built there at the
    /// first round's size or near it; a clearly smaller circular one may be. Round such corners with the circular section throughout, or keep rounds of this section to edges that stand
    /// alone.</para>
    /// </remarks>
    Curvature,
}
