namespace Kerf.Modeling;

/// <summary>
/// The way a body was swept, along a line or about an axis, and what of a piece of it can be reached from where it started without
/// passing through anything (decision 81205): the rule by which an extrusion or a revolution up to a target, and a rib, stop.
/// </summary>
/// <remarks>
/// <para>
/// What the target cuts from the body are whole pieces, and a piece that holds the start may also run round an obstacle and on behind it.
/// Of a piece all of which is reached, the way enters through the start alone. So a face of it elsewhere that the way enters through is the
/// back of an obstacle, and what it sweeps out, going on the same way, is what the obstacle hides: that is cut away
/// (<see cref="Reached"/>), and what is left is looked at again. A piece with no such face comes back as it was.
/// </para>
/// <para>
/// A face the way enters through at one side and leaves at the other (a rod across it) is divided where the way only grazes it, which is a
/// plane section of a plane, cylinder, cone or sphere along a line, and of a plane about an axis. Where that isn't known the answer is refused, never guessed.
/// </para>
/// </remarks>
internal abstract class Flow
{
    /// <summary>What an obstacle hides can't be told, for the reason in the message.</summary>
    internal sealed class Untold(string why) : Exception(why);

    /// <summary>The unit way at a point; zero where nothing moves.</summary>
    protected abstract Vector3D Way(Point3D p);

    /// <summary>The plane through which the way turns from entering a face to leaving it, or null where it isn't known.</summary>
    protected abstract (Point3D At, Vector3D Normal)? Grazing(Face face);

    /// <summary>What a face sweeps out going on the same way, past the end of the body where it can.</summary>
    protected abstract IEnumerable<Shape> Swept(Face face);

    /// <summary>
    /// The parts of a piece reached from its start: the piece itself, as it is, where the way enters it there alone; otherwise what the
    /// obstacles in it don't hide.
    /// </summary>
    /// <param name="piece">A piece the target cut from the body.</param>
    /// <param name="start">Where the way starts: a face, or faces, some of the piece's own lie on.</param>
    /// <param name="sheets">The target's loose faces, which stop the way without having an inside.</param>
    /// <param name="hidden">Whether anything was cut away.</param>
    /// <param name="from">The body the piece was cut from, and the solids it was cut by.</param>
    /// <exception cref="Untold">What is hidden can't be told.</exception>
    internal List<Solid> Reached(Solid piece, Shape start, IReadOnlyList<Shape> sheets, out bool hidden, (Solid Body, IReadOnlyList<Shape> Solids)? from = null)
    {
        hidden = false;
        var (pieces, cast) = (new List<Solid> { piece }, new List<Shape>());
        // Where the piece holds all of the start, the body less the target and the shadows together is another way to what is left of it
        var alone = from is not null && Cells.On(piece, start) >= start.Faces().Sum(f => f.Area) * (1 - 1e-9);
        for (var round = 0; ; round++)
        {
            var shadows = new List<Shape>();
            foreach (var p in pieces)
                shadows.AddRange(Told(() => Backs(p, start, sheets, from).SelectMany(Swept).ToList()));
            if (shadows.Count == 0)
                return pieces;
            if (round == 3)
                throw new Untold("what lies behind the obstacles in its way couldn't be told from what doesn't");
            hidden = true;
            cast.AddRange(shadows);
            var held = pieces.Sum(p => Cells.On(p, start));
            pieces = [.. pieces.SelectMany(p => Told(() => Cells.Beside(p, shadows, alone && pieces.Count == 1 ? (from!.Value.Body, [.. from.Value.Solids, .. cast]) : null, this is Along ? start : null, RaysFrom(start), sheets))).Where(p => Cells.On(p, start) > 0)];
            // Only going all the way round to where it started could what an obstacle hides take any of the start
            if (!(pieces.Sum(p => Cells.On(p, start)) >= held * (1 - 1e-6)))
                throw new Untold("what lies behind an obstacle in its way reaches round to where it starts");
        }
    }

    // What the kernel can't make of an obstacle's shadow leaves what it hides untold: its own reason, about shapes nobody drew, is said as that. A bug stays one
    private static T Told<T>(Func<T> make)
    {
        try
        {
            return make();
        }
        catch (Exception e) when (Failures.IsFailure(e) && !Failures.DiagnosticsOf(e).Any(d => d.Code == DiagnosticCode.EngineFault))
        {
            throw new Untold("something in its way stops some of it, and what lies behind that couldn't be cut away");
        }
    }

    /// <summary>
    /// Whether a free-form face that the way doesn't cross squarely all over was asked about: which way it crosses that is read at samples, every span of the face with
    /// every peak refined, and no bound on what falls between them is proved (decision 87207).
    /// </summary>
    internal bool Sampled { get; private set; }

    /// <summary>Warns that where the way stops was read from samples, if it was.</summary>
    internal void Warn(Shape target)
    {
        if (Sampled)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.ExtentSampled, "A free-form face of the target may have an undercut, a part the way would meet from behind. It was looked for at samples of "
                + "the face, so one narrower than their spacing could be missed: no bound on that is proved. Extrude or revolve up to that face alone, or by an amount, if it matters.").WithShapes([target]));
    }

    /// <summary>Lines along the way from its start, to ask a cut of what it sweeps by; null for a way that isn't straight.</summary>
    internal Rays? RaysFrom(Shape start) => Constant is { } line ? new Rays(start, line) : null;

    /// <summary>Whether the way enters a piece anywhere but through its start, so that some of it lies behind an obstacle.</summary>
    internal bool Obstructed(Solid piece, Shape start) => Backs(piece, start, []).Count > 0;

    // The faces of a piece, or parts of them, that the way enters through, but for the start; and the sheets across it
    private List<Face> Backs(Solid piece, Shape start, IReadOnlyList<Shape> sheets, (Solid Body, IReadOnlyList<Shape> Solids)? from = null)
    {
        var backs = new List<Face>();
        var least = 1e-12 * piece.Area;
        var skin = piece.Faces().Where(f => ((Shape)f).Orientation is Orientation.Forward or Orientation.Reversed).ToList();
        foreach (var face in skin)
            if (face.Area > least)
                backs.AddRange(Entered(face, either: false, from).Where(f => !Cells.Lies(f, start)));
        foreach (var sheet in sheets)
        {
            var across = TopoUtil.BoolOp([sheet], [piece], BooleanKind.Common).Faces();
            if (across.Count == 0)
                continue;
            // What of a sheet lies in the piece's own skin is where the piece stops, not something within it
            foreach (var face in TopoUtil.BoolOp([.. across.Select(f => (Shape)f)], [.. skin.Select(f => (Shape)f)], BooleanKind.Cut).Faces())
                if (face.Area > least)
                    backs.AddRange(Entered(face, either: true));
        }
        return backs;
    }

    // The parts of a face the way enters through, or for a sheet (either) passes through at all
    private List<Face> Entered(Face face, bool either, (Solid Body, IReadOnlyList<Shape> Solids)? from = null) => Parted(face, true, either, from);

    // The parts of a face the way enters through, leaves through, or both, a face it does both to divided where it is only grazed
    private List<Face> Parted(Face face, bool entered, bool left, (Solid Body, IReadOnlyList<Shape> Solids)? from = null)
    {
        var (enters, leaves) = Sides(face);
        if (!(entered && enters || left && leaves))
            return [];
        if (!(enters && leaves))
            return [face];
        if (Grazing(face) is not { } plane)
            throw new Untold("a round or curved part of what is in its way stops some of it and lets the rest run on past, and where the one turns into the other isn't known");
        var size = 4 * (face.BoxWithWarnings(optimal: false).Diagonal + plane.At.DistanceTo(face.PositionAt(0.5, 0.5)));
        var parts = Try(() => TopoUtil.BoolOp([face], [Across(size)], BooleanKind.Split).Faces());
        if (parts is null && from is { } whole)
            parts = Try(() => Again(whole));
        if (parts is null)
            throw new Untold("a face in its way couldn't be divided where it is only grazed");
        return [.. parts.Where(p => Sides(p) is var (into, outOf) && (entered && into || left && outOf))];

        Shape Across(double wide) => ShapeBuilders.RectangleFace(wide, wide, Frame3D.At(plane.At, zDirection: plane.Normal));

        // The parts, if they are the face divided: all of it, and each met from one side only
        ShapeList<Face>? Try(Func<ShapeList<Face>> divide)
        {
            using var measuring = WarningLog.Trying();
            try
            {
                var made = divide();
                return Math.Abs(made.Sum(p => p.Area) - face.Area) <= 1e-5 * face.Area && made.All(p => Sides(p) is not (true, true)) ? made : null;
            }
            catch (Exception e) when (Failures.IsFailure(e))
            {
                return null;
            }
        }

        // The kernel can't always divide a face that runs right round a rod askew (decision 81216). The body divided first, before the target is cut from
        // it, leaves the same face in two
        ShapeList<Face> Again((Solid Body, IReadOnlyList<Shape> Solids) of)
        {
            var skin = 1e-6 + 1e-9 * size;
            var halves = TopoUtil.BoolOp([of.Body], [Across(size + 4 * of.Body.BoxWithWarnings().Diagonal)], BooleanKind.Split).Solids();
            return new(halves.SelectMany(h => Cells.Outside(h, of.Solids)).SelectMany(h => h.Faces())
                             .Where(f => f.GeometryKind == face.GeometryKind && ExtrudeUntil.SameSurface(f, face) && Edges(f).All(p => face.DistanceTo(p) <= skin)));
        }
    }

    // Whether the way enters through any of a face, and whether it leaves through any (decision 81216). Never read from points spread over the face, which a
    // strip narrower than their spacing falls between
    private (bool Enters, bool Leaves) Sides(Face face)
    {
        var flat = face.TryGetPlane(out _);
        if (flat && Constant is { } way)
        {
            var along = face.NormalAt().Dot(way);
            return (along < -1e-9, along > 1e-9);
        }
        using var measuring = WarningLog.Trying();
        var box = face.BoxWithWarnings(optimal: false);
        // Nearer than this to where the way only grazes it, a face counts as neither side: what lies behind so little of it is thinner than the tolerance
        var skin = 1e-6 + 1e-9 * box.Diagonal + 2 * face.Edges().Select(e => e.Tolerance).DefaultIfEmpty(0).Max();
        var (low, high) = (double.PositiveInfinity, double.NegativeInfinity);
        if (Grazing(face) is { } plane)
        {
            // On a plane, cylinder, cone or sphere the way crosses to the one side of its grazing plane one way and to the other the other way, and how far
            // past that plane it goes is most at its edges, or at a sphere's own two farthest points
            var normal = plane.Normal.Normalized();
            double Past(Point3D p) => normal.Dot(p - plane.At);
            foreach (var edge in face.Edges().Where(e => !e.IsDegenerate))
            {
                if (!edge.TryGetCurve(out var curve, out var range))
                    throw new Untold("an edge of a face in its way has no curve");
                (low, high) = (Math.Min(low, Math.Min(Past(edge.PositionAt(0)), Past(edge.PositionAt(1)))), Math.Max(high, Math.Max(Past(edge.PositionAt(0)), Past(edge.PositionAt(1)))));
                if (edge.GeometryKind == GeometryKind.Line || low < -skin && high > skin)
                    continue;
                var (knots, each) = DenseMeasure.Stretches(curve, range);
                var sites = DenseMeasure.Sites(range.Minimum, range.Maximum, knots, each);
                high = Math.Max(high, DenseMeasure.Largest(t => Past(curve.Evaluate(t)), sites));
                low = Math.Min(low, -DenseMeasure.Largest(t => -Past(curve.Evaluate(t)), sites));
            }
            if (face.ToSurface().ValueOrFailure().TryGetSphere(out var sphere))
                foreach (var side in new[] { sphere.Radius, -sphere.Radius })
                {
                    // Asked only where the edges don't go past the plane that way already: a distance to a round face takes longer than all the rest
                    var p = sphere.CoordinateSystem.Origin + normal * side;
                    if (!(side > 0 ? high > skin : low < -skin) && Cells.Near(box, p, skin) && face.DistanceTo(p) <= skin)
                        (low, high) = (Math.Min(low, Past(p)), Math.Max(high, Past(p)));
                }
            // Which way it crosses past the plane, at a point well clear of it: the face's own normal, turned about if the point is this side of it
            var (at, facing) = Clear(face, Past);
            var turned = Math.Sign(facing.Dot(Way(at)) * Past(at));
            return turned > 0 ? (low < -skin, high > skin) : (high > skin, low < -skin);
        }
        if (NeverCrosses(face))
            return (false, false);
        // Any other surface: over all of the square the face lies in, on every span of it with every peak refined. If the way goes only one way through
        // that, so it does through the face; if both, its edges are asked, and the points of the square themselves, whether they are on it
        var spans = DenseMeasure.SurfaceSpans.Of(face);
        var (u0, u1, v0, v1) = face.ParameterRange();
        // How squarely the way crosses the face at a point of it, more than zero where it leaves; zero, which says nothing, where the face has no normal: at the
        // pole of a dome or bowl, or a cone's tip. The points round it speak for it (decision 87201)
        var surface = face.ToSurface().ValueOrFailure();
        double Along(Point3D p, double u, double v)
        {
            var at = surface.Derivatives(u, v, 1);
            var (normal, size) = (at.DerivativeU.Cross(at.DerivativeV), Math.Max(at.DerivativeU.Magnitude, at.DerivativeV.Magnitude));
            return normal.Magnitude > 1e-12 * size * size ? normal.Normalized().Dot(Way(p)) * (face.Orientation == Orientation.Reversed ? -1 : 1) : 0;
        }
        var (lowest, highest) = (double.PositiveInfinity, double.NegativeInfinity);
        double Crossing(double u, double v)
        {
            var along = Along(TopoUtil.FacePosition(face, (u - u0) / (u1 - u0), (v - v0) / (v1 - v0)), u, v);
            if (along != 0)
                (lowest, highest) = (Math.Min(lowest, along), Math.Max(highest, along));
            return along;
        }
        var count = Math.Max(16, spans?.Each ?? 0);
        var (us, vs) = (DenseMeasure.Sites(u0, u1, spans?.Between(true, u0, u1) ?? [], count), DenseMeasure.Sites(v0, v1, spans?.Between(false, v0, v1) ?? [], count));
        var (most, mu, mv) = DenseMeasure.LargestAt(Crossing, us, vs);
        var (least, lu, lv) = DenseMeasure.LargestAt((u, v) => -Crossing(u, v), us, vs);
        const double some = 1e-7, squarely = 0.05;
        // Crossed squarely all over one way, or run along, it has no undercut to miss
        Sampled |= !(lowest > squarely || highest < -squarely || lowest >= -1e-9 && highest <= 1e-9);
        if (!(most > some) || !(least > some))
            return (least > some, most > some);
        var (enters, leaves) = (false, false);
        foreach (var edge in face.Edges().Where(e => !e.IsDegenerate))
            for (int i = 0; i <= 64 && !(enters && leaves); i++)
            {
                var p = edge.PositionAt(i / 64.0);
                if (!face.AsSurface().TryProjectNearest(p, out var nearest))
                    throw new Untold("a point on the edge of a curved part of what is in its way couldn't be found on its surface");
                Say(Along(p, nearest.U, nearest.V));
            }
        if (!enters && OnFace(lu, lv))
            enters = true;
        if (!leaves && OnFace(mu, mv))
            leaves = true;
        foreach (var u in us)
            foreach (var v in vs)
                if (!(enters && leaves) && Crossing(u, v) is var along && (along < -some && !enters || along > some && !leaves) && OnFace(u, v))
                    Say(along);
        return (enters, leaves);

        void Say(double along)
        {
            enters |= along < -some;
            leaves |= along > some;
        }

        bool OnFace(double u, double v) => face.DistanceTo(TopoUtil.FacePosition(face, (u - u0) / (u1 - u0), (v - v0) / (v1 - v0))) <= skin;
    }

    // A point of a face's surface, on the face or not, far from its grazing plane, and the face's normal there
    private static (Point3D At, Vector3D Normal) Clear(Face face, Func<Point3D, double> past)
    {
        var (u, v) = (from i in new[] { 0.07, 0.29, 0.5, 0.71, 0.93 } from j in new[] { 0.11, 0.5, 0.89 } select (U: i, V: j)).MaxBy(at => Math.Abs(past(face.PositionAt(at.U, at.V))));
        return (face.PositionAt(u, v), face.NormalAt(u, v));
    }

    /// <summary>The parts of a face on the side of it the way leaves (<paramref name="leaving"/>) a body bounded by all of its surface through, or enters it.</summary>
    /// <exception cref="Untold">Where the way only grazes it isn't known.</exception>
    internal List<Face> Half(Face face, bool leaving) => leaving ? Parted(face, false, true) : Parted(face, true, false);

    /// <summary>Whether the way enters a body through any of a face, and leaves it through any.</summary>
    internal (bool Enters, bool Leaves) Through(Face face) => Sides(face);

    // The way where it is the same everywhere
    protected virtual Vector3D? Constant => null;

    // Whether a face runs along the way all over, so that it is neither entered nor left
    protected virtual bool NeverCrosses(Face face) => false;

    /// <summary>Where the way takes a point of its start, to past everything.</summary>
    internal abstract Edge Path(Point3D from);

    protected static IEnumerable<Point3D> Edges(Face face) =>
        face.Edges().Where(e => !e.IsDegenerate).SelectMany(e => Enumerable.Range(0, 17).Select(i => e.PositionAt(i / 16.0)));

    /// <summary>Along a line, which every body it cuts ends within <paramref name="length"/> of.</summary>
    internal sealed class Along(Vector3D direction, double length) : Flow
    {
        private readonly Vector3D _d = direction.Normalized();

        protected override Vector3D Way(Point3D p) => _d;

        protected override Vector3D? Constant => _d;

        internal override Edge Path(Point3D from) => ShapeBuilders.LineEdge(from, from + _d * length);

        protected override IEnumerable<Shape> Swept(Face face) => [Failures.Doing(() => "extrude", () => TopoUtil.Extrude(face, _d * length))];

        // The polar plane of the direction: where a quadric's normal is square to it
        protected override (Point3D, Vector3D)? Grazing(Face face)
        {
            var surface = face.ToSurface().ValueOrFailure();
            if (surface.TryGetSphere(out var sphere))
                return (sphere.CoordinateSystem.Origin, _d);
            var (at, axis, tan) = surface.TryGetCylinder(out var cylinder) ? (cylinder.Axis.Origin, cylinder.Axis.Direction.ToVector(), 0.0)
                : surface.TryGetCone(out var cone) ? (cone.Apex, cone.Axis.Direction.ToVector(), Math.Tan(cone.SemiAngle.Radians)) : (default, default, double.NaN);
            if (double.IsNaN(tan))
                return null;
            var normal = _d - axis * (_d.Dot(axis) * (1 + tan * tan));
            return normal.Magnitude > 1e-9 ? (at, normal) : null;
        }

        // A cylinder along the way
        protected override bool NeverCrosses(Face face) =>
            face.ToSurface().ValueOrFailure().TryGetCylinder(out var cylinder) && cylinder.Axis.Direction.ToVector().Cross(_d).Magnitude <= 1e-9;
    }

    /// <summary>About an axis, as a positive angle turns or (<c>way</c> -1) the other way, from <c>start</c>.</summary>
    internal sealed class About : Flow
    {
        private readonly Axis3D _axis;
        private readonly int _turn;
        private readonly Point3D _start;
        private readonly Vector3D _w;

        internal About(Axis3D axis, int way, Point3D start) => (_axis, _turn, _start, _w) = (axis, way, start, axis.Direction.ToVector() * way);

        protected override Vector3D Way(Point3D p)
        {
            var v = _w.Cross(p - _axis.Origin);
            return v.Magnitude > 1e-12 ? v.Normalized() : Vector3D.Zero;
        }

        // As far round as the body turns, just short of a full turn
        internal override Edge Path(Point3D from)
        {
            Point3D At(double degrees) => ((Shape)Kerf.Construction.ShapeFactory.VertexAt(from)).Moved(Placement.Rotation(_axis, Angle.FromDegrees(_turn * degrees))).Vertices()[0].Point;
            return ShapeBuilders.ThreePointArcEdge(from, At(179.8), At(359.6));
        }

        // Round to just short of where it started: any further would hide what comes before the obstacle
        protected override IEnumerable<Shape> Swept(Face face)
        {
            // An arc square to the axis turns into a flat ring that the kernel holds as a surface of revolution, and cutting with one that lies in
            // another face's plane takes minutes or fails: so curved faces aren't turned
            if (!face.TryGetPlane(out _))
                throw new Untold("a round or curved part of the target stops some of the profile and lets the rest run on past it");
            var turned = Edges(face).Where(p => Way(p) != Vector3D.Zero).Select(Turned).ToList();
            var (near, far) = (turned.Min(), turned.Max());
            var whole = Turn(face, 360 - far - 1e-3);
            if (far - near < 1e-6)
                return [whole];
            // A face in no plane through the axis: turned till its farthest point is all the way round, its nearest isn't. The rest of the way is
            // turned from there, and what of it runs on past the start, over what comes before the obstacle, cut off
            if (far - near > 170)
                throw new Untold("one of its faces is met over nearly half a turn");
            var rest = Turn((Face)((Shape)face).Moved(Placement.Rotation(_axis, Angle.FromDegrees(_turn * (360 - far - 1e-3)))), far - near);
            var from = _start - _axis.Origin;
            var out_ = (from - _w * from.Dot(_w)).Normalized();
            var size = 4 * (rest.BoxWithWarnings().Diagonal + _axis.Origin.DistanceTo(_start));
            // The half before the start, going round
            var before = ShapeBuilders.BoxSolid(size, size, size, Frame3D.At(_axis.Origin + out_ * (-size / 2) - _w * (size / 2) - _w.Cross(out_) * size, xDirection: out_, zDirection: _w));
            return [whole, .. TopoUtil.BoolOp([rest], [before], BooleanKind.Common).Solids().Select(s => (Shape)s)];

            Shape Turn(Face turning, double degrees) => Failures.Doing(() => "revolve", () => (Shape)Failures.Get(
                Kerf.Construction.Sweeps.Revolve(turning, _axis, Angle.FromDegrees(_turn * degrees), copyProfile: true), () => "revolve").Shape);
        }

        // How far round from the start a point is, 0 to 360
        private double Turned(Point3D p)
        {
            Vector3D Out(Point3D q) => (q - _axis.Origin) - _w * (q - _axis.Origin).Dot(_w);
            var (a, b) = (Out(_start), Out(p));
            var turned = Math.Atan2(a.Cross(b).Dot(_w), a.Dot(b)) * Constants.RadToDeg;
            return turned < -1e-6 ? turned + 360 : Math.Max(turned, 0);
        }

        protected override (Point3D, Vector3D)? Grazing(Face face)
        {
            if (face.TryGetPlane(out _))
                return face.NormalAt().Cross(_w) is { Magnitude: > 1e-9 } normal ? (_axis.Origin, normal) : null;
            return null;
        }

        // A plane square to the axis
        protected override bool NeverCrosses(Face face) => face.TryGetPlane(out _);
    }
}
