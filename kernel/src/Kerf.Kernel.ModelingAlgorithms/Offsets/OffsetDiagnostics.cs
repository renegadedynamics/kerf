// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>The codes of offsets, shells and thickening: <c>offset.*</c>, one property per code (design-rules 1, N7).</summary>
public static class OffsetDiagnostics
{
    /// <summary>
    /// A warning: an offset in the plane is near its distance, not exact, as a polyline stood in for an edge (not a line or a
    /// circle) bending tighter than the distance on the side offset to: <c>offset.approximated</c>. Its values are
    /// <c>largest</c>, the furthest a point of the offset was measured from its distance, <c>distance</c>, and
    /// <c>deflection</c>, the polyline's: a thousandth of the distance, or a hundredth where that finer polyline failed.
    /// </summary>
    public static DiagnosticCode Approximated { get; } = new("offset.approximated");

    /// <summary>
    /// A face or shell thickened across the apex of a cone it comes to came out wrong, reaching further from the face than its
    /// geometry allows, built whole and again with each such cone split in two halves along it: <c>offset.cone-apex</c>. It
    /// names the conical face whose axis the result ran along, says where its apex is, and always carries what was made. With
    /// mitered joins OCCT's offset can't close a whole turn of a cone at its own tip (it left the offset cone open past it,
    /// reaching the whole space), but builds each half, so the thickening is built in halves and their history carried back;
    /// this is the failure where that too comes out wrong (decision 2709). It is also the failure of a
    /// cone's side that comes to its apex thickened towards its axis, built only in halves, where they failed or came out
    /// wrong (decision 2818): that one names the face and carries nothing, as nothing right was made. And, from <c>Offset</c>,
    /// <c>ThickSolid</c> and <c>Hollow</c> too, a face that comes to a point other than a cone's apex (a surface of revolution's
    /// pole, a loft to a point) where the way its offset goes there can't be read soundly: the face turns over within the
    /// offset's reach of the point, leaves it along its axis, or has no single normal there (decision 2819). It names the face and
    /// where its point is, and carries nothing: refused before anything is made, rather than guessed. Likewise where the way is
    /// read but the point isn't round enough for an offset across it: its offset there isn't proved a circle about an axis
    /// through the point (the face isn't a cone, a surface of revolution about such an axis, or a B-spline or Bezier surface
    /// whose normals round the point all make one angle with it), or, the offset going away from that axis, the face bends
    /// somewhere across it more tightly than the offset (decision 2819).
    /// </summary>
    public static DiagnosticCode ConeApex { get; } = new("offset.cone-apex");

    /// <summary>
    /// The result left out a face's offset, or lost material an offset keeps: <c>offset.face-left-out</c>. Moved inwards it
    /// keeps material nearer a face of the input than the distance, which that face's offset takes away, or lacks material
    /// further than the distance from every face, which an offset keeps; moved outwards it lacks material within the distance
    /// of a face, which the offset covers; a wall or a thickened face or shell has a face of its own within its thickness of
    /// a face, or lacks one of the input's, or has material just behind a face. It names those faces of the input (and, for an
    /// offset, edges between two of them), carries what was made, and gives no size. Found at points of each face (and edge)
    /// carried along the normal (<see cref="OffsetVolumes.CheckFaces"/> says how), so a face that rightly goes (a rounded edge
    /// offset past its radius) isn't named: a failure is a proof, a pass proves nothing beyond those points.
    /// <c>offset.faces-meet</c> goes ahead of it where two flat faces have met.
    /// </summary>
    public static DiagnosticCode FaceLeftOut { get; } = new("offset.face-left-out");

    /// <summary>
    /// Faces moved inwards meet the faces facing them across the solid, or come within a hundredth of it, so nothing (or too
    /// little to make) is left between them: a wall as thick as half the gap between two opposite planar faces, or the whole
    /// gap from a face to an opening facing it, or a solid shrunk that far: <c>offset.faces-meet</c>. The failure of an offset,
    /// thick or hollow solid inwards that was wrong or made nothing, where two such faces are found; it names them. Where the
    /// whole solid lies between their planes, so nothing is left past where they meet, it carries that distance: as its
    /// <see cref="DiagnosticValue.Limit"/> where the geometry proves every smaller distance leaves a solid (an offset, not a wall,
    /// of a convex solid of flat faces that holds a ball of that radius halfway between the two), otherwise as its
    /// <see cref="DiagnosticValue.Bound"/>. Where the solid goes on past them, it carries no size. It is the first error ahead of
    /// a result found wrong or of <see cref="OffsetDiagnostics.Failed"/>; after any other failure the kernel reported, which stays first.
    /// From <c>OffsetFaces</c>, faces moved either way that then cross or touch a face or a solid they didn't before (decision 3737),
    /// with how far they can move as its <see cref="DiagnosticValue.Limit"/> where that is proved.
    /// </summary>
    public static DiagnosticCode FacesMeet { get; } = new("offset.faces-meet");

    /// <summary>
    /// A warning: the result's edges or vertices have a tolerance more than 100 times the tolerance asked and its input's, so
    /// its faces meet, and a Boolean or a measure of it is sure, only to within that (decision 3146): <c>offset.tolerance-grown</c>.
    /// Its values: <c>largest</c>, the result's largest tolerance, and <c>asked</c>, the larger of the tolerance asked and the
    /// input's. A face carried on past its edges by an approximation that moved its parameters made a shell's edges 0.83 loose
    /// where the gap they covered was 3.5e-5 (decision 3145).
    /// </summary>
    public static DiagnosticCode ToleranceGrown { get; } = new("offset.tolerance-grown");

    /// <summary>
    /// An info, or a warning: a small part's offset, thick or hollow solid that failed or came out not valid at its own size
    /// was made again on a copy scaled up by an exact power of two, 2^k, its distance and tolerance with it, and scaled back
    /// (decision 3631): <c>offset.scaled</c>. As an info first among a success's diagnostics, the result is that copy's,
    /// checked at the part's own size as any result is; as an info after a failure's, the scaled run failed too and the
    /// first failure stands; as a warning, unchecked (<c>CheckResult = false</c>), the result given isn't valid and the scaled
    /// run failed too. Its values: <c>exponent</c>, k, and <c>factor</c>, 2^k; never a length. Only parts whose box
    /// diagonal is under 10 are retried, scaled by the least power of two that brings the diagonal to 100 or more.
    /// </summary>
    public static DiagnosticCode Scaled { get; } = new("offset.scaled");

    /// <summary>The offset failed without saying why: <c>offset.failed</c>.</summary>
    public static DiagnosticCode Failed { get; } = new("offset.failed");

    /// <summary>A warning: with round joins an offset or a hollow solid came out wrong at an apex, so it was made with mitered
    /// joins instead, which passed its checks: <c>offset.join-changed</c>.</summary>
    public static DiagnosticCode JoinChanged { get; } = new("offset.join-changed");

    /// <summary>
    /// The join given isn't one an offset builds: <c>offset.join-refused</c>. Offsets join with <see cref="JoinKind.Arc"/> or
    /// <see cref="JoinKind.Intersection"/>; <see cref="JoinKind.Tangent"/>, which OCCT names but never built, is refused by
    /// every offset, thick or hollow solid, thickening and offset in the plane, and by <see cref="OffsetVolumes"/>' checks,
    /// before anything is made (decision 2789).
    /// </summary>
    public static DiagnosticCode JoinRefused { get; } = new("offset.join-refused");

    /// <summary>
    /// A mitered offset, wall or thickening whose straight miter can't be built exactly: <c>offset.miter-not-straight</c>. A
    /// mitered join carries each face on along its tangent past its edge until it meets its neighbor's offset, as flat faces
    /// are mitered (decision 2895), not along its own curve as OCCT does. The offset
    /// does that past the bounds of a face's parameters; where a face curved across an edge it must be carried on past
    /// doesn't run to such a bound there along a square iso (a sphere cut by an oblique plane, a freeform face cut by a
    /// Boolean), it is refused before anything is made, naming the face and the edge. Round joins build such shapes.
    /// </summary>
    public static DiagnosticCode MiterNotStraight { get; } = new("offset.miter-not-straight");

    /// <summary>
    /// A thick solid or hollow solid whose offset walls and kept faces were glued into a shell that isn't closed:
    /// <c>offset.shell-open</c>, naming how many free edges it has and where one is (its value <c>edges</c>). OCCT made a
    /// solid of it marked closed; upstream's 88cc61507b refuses it (decision 2969).
    /// </summary>
    public static DiagnosticCode ShellOpen { get; } = new("offset.shell-open");

    /// <summary>The distance passes a center a face curves about, where its offset turns inside out: a face thickened towards
    /// its axis or center by its radius or more (the message says the most that fits), or an offset or wall that still holds
    /// such a face, carrying it: <c>offset.too-large</c>. A face thickened carries the radius as its
    /// <see cref="DiagnosticValue.Limit"/> where the surface's own geometry gives it (thickening is refused past it, and builds
    /// under it), and as its <see cref="DiagnosticValue.Bound"/> where only a freeform face's samples do. An offset or wall
    /// carries no size: the face could rightly have gone, as a rounded box's edges do, so the radius is where that face turns
    /// inside out, not where the operation stops working. Also a freeform face moved past the radius of a hollow bend in it, whose
    /// fold couldn't be cut away (decision 87501): it names the face and the place, with the values <c>radius</c> (the
    /// bend's), <c>distance</c> (asked) and <c>nearest</c> (how near the result comes); and, as a warning, such a fold in the
    /// offset of a face or shell, where it couldn't be cut away.</summary>
    public static DiagnosticCode TooLarge { get; } = new("offset.too-large");

    /// <summary>
    /// A warning that the result of an offset, wall or thickening couldn't be checked for a face's offset left out
    /// (<see cref="OffsetDiagnostics.FaceLeftOut"/>), and why: the distance is too small beside the faces' tolerances, or no point of the input's
    /// faces could be tried: <c>offset.unverified</c>. The result passed every other check; this one says nothing of it.
    /// From <c>OffsetFaces</c>, whether two faces it names meet, or whether the moved faces passed over the whole of one that is gone, couldn't be decided, or
    /// two already met (decision 3737). Also that how tightly a face or an edge it names bends couldn't be bounded, so its offset
    /// may fold over itself (decision 87501). From <c>OffsetFaces</c> and <c>Draft</c>, that a narrow part of a face moved outwards lies beside a
    /// face that is neither flat nor round, so whether a piece of what it adds was cut off couldn't be told (decision 88309), or that there are
    /// too many hollows beside a face moved inwards to look in each for what it left there.
    /// Also that the result may have small gaps filled in that should be open, as the search for them couldn't
    /// decide, with the values <c>x</c>, <c>y</c>, <c>z</c> and <c>depth</c> where it was one point, or ran out of the work it is limited to (decision
    /// 89303); without it, a gap filled in can still have been missed.
    /// </summary>
    public static DiagnosticCode Unverified { get; } = new("offset.unverified");

    /// <summary>
    /// A warning from <c>OffsetFaces</c> and <c>Draft</c>: a face moved or drafted inwards went right through the wall it was a side of, so the
    /// wall's other side is gone there and the space behind it (a pocket, a bore) is open: <c>offset.through-wall</c> (decision 88309). The result
    /// is what was asked for; a smaller distance or angle keeps the wall closed. It names the faces that went through, and the message a place.
    /// </summary>
    public static DiagnosticCode ThroughWall { get; } = new("offset.through-wall");

    /// <summary>
    /// A warning from <c>OffsetFaces</c> and <c>Draft</c>: the faces went past the top of something that wasn't picked and is joined to the faces
    /// beside them (a rib from wall to wall of a tray whose rim is lowered past the rib's top, a bar across a bore, the upper step of a pocket's
    /// floor), and it was cut level with them: <c>offset.cut-level</c>
    /// (decision 88309). It could as well have been left standing; to keep it, move the faces less far. It names the faces lost, and the
    /// message a place. A post that stands free in a hollow isn't reached and stays.
    /// </summary>
    public static DiagnosticCode CutLevel { get; } = new("offset.cut-level");

    /// <summary>
    /// A warning: a drafted face went in past a step or pad beside it that wasn't picked, and left it hanging out past the face:
    /// <c>offset.left-hanging</c> (decision 88302). It could as well have been cut along the face. It names the faces left hanging (those in
    /// whose surface the overhang's own face lies), and the message a place. With the step's or pad's own faces picked too it leans with the face;
    /// with a smaller angle the face stays clear of it.
    /// </summary>
    public static DiagnosticCode LeftHanging { get; } = new("offset.left-hanging");

    /// <summary>
    /// A warning: a face to be drafted has no part left in the result, as the faces beside it now run over the whole of it: <c>offset.face-gone</c>
    /// (decision 88302). It names the face, and the message a place where it was. <c>OffsetFaces</c> never says
    /// this: it refuses most such moves, and one it makes may leave nothing of a face it was given with nothing said.
    /// </summary>
    public static DiagnosticCode FaceGone { get; } = new("offset.face-gone");

    /// <summary>
    /// The warnings <see cref="ThroughWall"/>, for picked faces that went through a wall, and <see cref="CutLevel"/>, for faces not picked that were
    /// cut level, each with a place where; with them <see cref="LeftHanging"/> and <see cref="FaceGone"/>; nothing where there are none.
    /// </summary>
    internal static IEnumerable<Diagnostic> Said(IReadOnlyList<(Face Face, Point3D At)> found, Func<Face, bool> picked, string what,
                                                 IReadOnlyList<(Face Face, Point3D At)>? hung = null, IReadOnlyList<(Face Face, Point3D At)>? gone = null,
                                                 IReadOnlyList<(Face Face, Point3D At)>? unread = null)
    {
        if (unread is { Count: > 0 })
        {
            // (a picked face: a narrow part of it; another: a hollow's)
            bool many = !picked(unread[0].Face);
            yield return Diagnostic.Warning(Unverified, many
                    ? $"{what} couldn't be checked for whether it leaves part of a hollow filled, by {LocalFrame.Said(unread[0].At, "G6")}: there are too many hollows beside it to look in each."
                    : $"{what} couldn't be checked for whether all it adds is there, by {LocalFrame.Said(unread[0].At, "G6")}: a narrow part of it there lies beside a face that is neither flat nor round, and might be cut off by it.")
                                   .WithShapes(unread.Select(static o => (Shape)o.Face));
        }
        // (not of a face that is said to have gone through its wall)
        foreach ((Face face, Point3D at) in gone?.Where(g => !found.Any(f => f.Face.IsSame(g.Face))) ?? [])
        {
            yield return Diagnostic.Warning(FaceGone, $"{what} has no part left in the result, by {LocalFrame.Said(at, "G6")}, where it was: the faces beside it now run over the whole of it. Drafted less far, the face stays.").WithShapes(face);
        }
        if (hung is { Count: > 0 })
        {
            yield return Diagnostic.Warning(LeftHanging, $"{what} went in past a step or pad beside it that wasn't picked, by {LocalFrame.Said(hung[0].At, "G6")}, and left it hanging out past the face. It could as well have been cut along the face: pick its faces too, or draft less far.")
                                   .WithShapes(hung.Select(static o => (Shape)o.Face));
        }
        (Face Face, Point3D At)[] through = [.. found.Where(f => picked(f.Face))], level = [.. found.Where(f => !picked(f.Face))];
        if (through.Length > 0)
        {
            yield return Diagnostic.Warning(ThroughWall, $"{what} went right through the wall behind {(through.Length == 1 ? "it" : "them")}, by {LocalFrame.Said(through[0].At, "G6")}: the wall's other side is gone there, and what lay behind it is open.")
                                   .WithShapes(through.Select(static o => (Shape)o.Face));
        }
        if (level.Length > 0)
        {
            yield return Diagnostic.Warning(CutLevel, $"{what} went past something beside {(what.StartsWith("A ", StringComparison.Ordinal) ? "it" : "them")} that wasn't picked, by {LocalFrame.Said(level[0].At, "G6")}: it was cut level with the new face, and could as well have been left standing.")
                                   .WithShapes(level.Select(static o => (Shape)o.Face));
        }
    }

    /// <summary>An error: a face's normal is undefined somewhere: <c>offset.bad-normals</c>.</summary>
    public static DiagnosticCode BadNormals { get; } = new("offset.bad-normals");

    /// <summary>An error: a face's surface is only C0 continuous, so it can't be offset: <c>offset.c0-geometry</c>.</summary>
    public static DiagnosticCode C0Geometry { get; } = new("offset.c0-geometry");

    /// <summary>An error: an offset edge couldn't be extended: <c>offset.cannot-extend-edge</c>.</summary>
    public static DiagnosticCode CannotExtendEdge { get; } = new("offset.cannot-extend-edge");

    /// <summary>An error: the offset's vertices couldn't be fused: <c>offset.cannot-fuse-vertices</c>.</summary>
    public static DiagnosticCode CannotFuseVertices { get; } = new("offset.cannot-fuse-vertices");

    /// <summary>An error: the offset's edges couldn't be trimmed: <c>offset.cannot-trim-edges</c>.</summary>
    public static DiagnosticCode CannotTrimEdges { get; } = new("offset.cannot-trim-edges");

    /// <summary>An error: the offset surfaces couldn't be computed: <c>offset.computation-failed</c>.</summary>
    public static DiagnosticCode ComputationFailed { get; } = new("offset.computation-failed");

    /// <summary>An error: the offset doesn't have one shell: <c>offset.invalid-shell-count</c>.</summary>
    public static DiagnosticCode InvalidShellCount { get; } = new("offset.invalid-shell-count");

    /// <summary>An error: faces meet along an edge partly tangent and partly not: <c>offset.mixed-connectivity</c>.</summary>
    public static DiagnosticCode MixedConnectivity { get; } = new("offset.mixed-connectivity");

    /// <summary>An error: the offset's shell isn't closed: <c>offset.non-closed-shell</c>.</summary>
    public static DiagnosticCode NonClosedShell { get; } = new("offset.non-closed-shell");

    /// <summary>
    /// The faces a hollow keeps fall into groups that share no edge with each other: <c>offset.not-connected-shell</c>. A warning, every time, where the wall is made as
    /// several solids (a block open round its pocket is its walls and, apart from them, the pocket's lining), with the number of them as its value <c>solids</c>
    /// (decision 89307). An error where it couldn't be made so: it is outwards, the walls touch, or a piece is left that is no wall. <c>Hollow</c> of a solid gives one solid, so
    /// there it is always an error; <c>ThickSolid</c> gives them all.
    /// </summary>
    public static DiagnosticCode NotConnectedShell { get; } = new("offset.not-connected-shell");

    /// <summary>An error: the offset in the plane couldn't be built: the shape may not be planar, or the distance too large: <c>offset.not-planar</c>.</summary>
    public static DiagnosticCode NotPlanar { get; } = new("offset.not-planar");

    /// <summary>An error: the shape to offset is null: <c>offset.null-input</c>.</summary>
    public static DiagnosticCode NullInput { get; } = new("offset.null-input");

    /// <summary>An error: the offset distance is zero: <c>offset.null-offset</c>.</summary>
    public static DiagnosticCode NullOffset { get; } = new("offset.null-offset");

    /// <summary>An error: the offset was stopped: <c>offset.user-break</c>.</summary>
    public static DiagnosticCode UserBreak { get; } = new("offset.user-break");

    /// <summary>An error: the solid's wall faces couldn't be built: <c>offset.wall-face-failed</c>.</summary>
    public static DiagnosticCode WallFaceFailed { get; } = new("offset.wall-face-failed");

    /// <summary>An error: the offset in the plane isn't at its distance from the wire: <c>offset.not-at-distance</c>.</summary>
    public static DiagnosticCode NotAtDistance { get; } = new("offset.not-at-distance");

    /// <summary>An error: the offset in the plane isn't whole: two of its sides have a gap between them, or a side of the wire has
    /// nothing along it, and the message says where: <c>offset.incomplete</c>.</summary>
    public static DiagnosticCode Incomplete { get; } = new("offset.incomplete");

    /// <summary>An error: the offset in the plane crosses itself: <c>offset.crosses-itself</c>.</summary>
    public static DiagnosticCode CrossesItself { get; } = new("offset.crosses-itself");

    /// <summary>An error: a closed offset in the plane is on the wrong side of its wire (decision 2443): <c>offset.wrong-side</c>.</summary>
    public static DiagnosticCode WrongSide { get; } = new("offset.wrong-side");
}
