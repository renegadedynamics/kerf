// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// The causes of the known items of the oracle's replays (<see cref="Tape.KnownItem"/>, decision 2994): each a decision of
/// Kerf's that moved the port's results away from native's after the recordings, with the merge it came in by, found by
/// bisecting each item on Windows x64 over <c>a84c2d4c7..055188589</c>.
/// </summary>
internal static class KnownCauses
{
    /// <summary>Cause A: decision 2950.</summary>
    public const string LooseBoxes =
        "decision 2950's loose boxes (41aa2c690): an analytic face's box encloses its arcs, so the port's results that feed native's arguments changed";

    /// <summary>Cause B: decision 2686.</summary>
    public const string BoxesPastTheKnots =
        "decision 2686's boxes past a B-spline's knots (21f26b033), so the port's results that feed native's arguments changed";

    /// <summary>Cause F: decision 2917.</summary>
    public const string SweepsBySections =
        "decision 2917's sweeps through several sections (d2a587c08: 896ea447d, 824ef5617): blended by length and the sections placed where the sweep shows them, so the port's results differ from native's and feed its arguments";

    /// <summary>Decision 84801.</summary>
    public const string CrossingsOverSeams =
        "decision 84801: the ellipses two tubes cross in are found whole over their seams, so the corner is mitred and valid (area 190.590); native leaves it untrimmed, the tubes through each other, and invalid (423.386)";

    /// <summary>Cause C: decision 2793.</summary>
    public const string ExactForms =
        "decision 2793's approximations kept only within their tolerance (7eb774e08, the loud batch): a primitive's B-spline form is GeomConvert's exact one where OCCT's approximation was kept, so the port's results that feed native's arguments changed";

    /// <summary>Decision 2792.</summary>
    public const string PointJustInside =
        "decision 2792 (56e2b2aad, the loud batch): a vertex less than 0.001 inside a solid is inside, at no distance, where native gave its distance to the boundary";

    /// <summary>Decision 2852.</summary>
    public const string SearchCredit =
        "decision 2852's search credit (e188a8175): every distance search credited with the bound it proves, so the port settles a distance where native's search found none";

    /// <summary>Lane EXT's nearer feet (branch fix/extps-far-feet): the point/surface extrema add the nearest point where native's end further.</summary>
    public const string NearerFoot =
        "lane EXT's nearer feet (fix/extps-far-feet): the point/surface extrema add the surface's nearest point where native's search ends further, so the port's distances that feed native's arguments changed";

    /// <summary>Lane GCS's nearer pairs (branch fix/extcs-far-feet): the curve/surface extrema add the nearest pair where native's search ends further.</summary>
    public const string NearerPair =
        "lane GCS's nearer pairs (fix/extcs-far-feet): the curve/surface extrema add the nearest pair of the curve and the surface where native's search ends further";

    /// <summary>Lane CFD's nearest points on a crease (branch fix/corner-face-distance).</summary>
    public const string Creases =
        "lane CFD's nearest points on a crease (fix/corner-face-distance): the searches look for the nearest point on a corner line inside a face, where native's search ends further";

    /// <summary>Lane DVF's feet in narrow faces (branch fix/far-vertex-face-distance).</summary>
    public const string NarrowFace =
        "lane DVF's feet in narrow faces (fix/far-vertex-face-distance): an infinite plane is cut to a square 8e-7 across round the edge that crosses it, under the 1e-5 by which native's classifier takes a crossing for one at an edge's end, so native puts the crossing out of the plane and gives a distance where the two meet";

    /// <summary>Cause I: decision 2719.</summary>
    public const string DistancePairs =
        "decision 2719's distance pairs (d3cd51256): an edge's or face's nearest points searched by branch and bound, which finds a nearer pair or one where native's search failed";

    /// <summary>Decisions 3333 and 3334 (lane PLATEBULGE; the owner's direction of 11 December 2026).</summary>
    public const string IsotropicPlate =
        "decisions 3333 and 3334's plate (fix/plate-bulge; the owner's direction of 11 December 2026): its radial kernel takes one length in u and v where OCCT stretched each to the box, and a regularised solve that misses its constraints past the 3D tolerance is refused, so every filling's plate moved away from native's, intentionally";

    /// <summary>Decision 2893 (the owner's decision 9).</summary>
    public const string StraightMitre =
        "decision 2893's straight mitre (fix/straight-mitre; the owner's decision 9 of 5 December 2026): a mitred offset carries each curved face on along its tangent past its edge, where native OCCT carried it on round its own curve, so the port's result differs from native's (build123d's Offset3D cup: the cone's wall carried on straight, the same cone, exact to 1.5e-15) and feeds its arguments";

    /// <summary>Decisions 84601 and 84603 to 84609 (lane SWC).</summary>
    public const string SweepCorners =
        "decisions 84601 and 84603 to 84609's sweep corners (m3/swc): a section drawn square to one side of the path's corner goes to that side, where native OCCT carried it lying flat along the other, and a corner's fillings and cuts are made another way, so the raw pipe's result differs from native's; at each of these corners native's own result is invalid, or a section swept flat";

    /// <summary>Lane SPM's honest SameParameter (branch fix/same-parameter-honest).</summary>
    public const string HonestSameParameter =
        "lane SPM's honest SameParameter (fix/same-parameter-honest): an edge's tolerance from SameParameter covers its curve on a face's distance from its 3D curve measured on every knot span, where OCCT stated its 23 or 45 even samples, so some edges' and vertices' stated tolerances are higher (only those: with the stated figures put back the item replays as recorded)";
}
