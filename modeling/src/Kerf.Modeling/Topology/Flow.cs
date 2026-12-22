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
    /// <exception cref="Untold">What is hidden can't be told.</exception>
    internal List<Solid> Reached(Solid piece, Shape start, IReadOnlyList<Shape> sheets, out bool hidden)
    {
        hidden = false;
        var pieces = new List<Solid> { piece };
        for (var round = 0; ; round++)
        {
            var shadows = new List<Shape>();
            foreach (var p in pieces)
                shadows.AddRange(Backs(p, start, sheets).SelectMany(Swept));
            if (shadows.Count == 0)
                return pieces;
            if (round == 3)
                throw new Untold("what lies behind the obstacles in its way couldn't be told from what doesn't");
            hidden = true;
            var held = pieces.Sum(p => Cells.On(p, start));
            pieces = [.. pieces.SelectMany(p => TopoUtil.BoolOp([p], shadows, BooleanKind.Cut).Solids()).Where(p => Cells.On(p, start) > 0)];
            // Only going all the way round to where it started could what an obstacle hides take any of the start
            if (!(pieces.Sum(p => Cells.On(p, start)) >= held * (1 - 1e-6)))
                throw new Untold("what lies behind an obstacle in its way reaches round to where it starts");
        }
    }

    /// <summary>Whether the way enters a piece anywhere but through its start, so that some of it lies behind an obstacle.</summary>
    internal bool Obstructed(Solid piece, Shape start) => Backs(piece, start, []).Count > 0;

    // The faces of a piece, or parts of them, that the way enters through, but for the start; and the sheets across it
    private List<Face> Backs(Solid piece, Shape start, IReadOnlyList<Shape> sheets)
    {
        var backs = new List<Face>();
        var least = 1e-12 * piece.Area;
        var skin = piece.Faces().Where(f => ((Shape)f).Orientation is Orientation.Forward or Orientation.Reversed).ToList();
        foreach (var face in skin)
            if (face.Area > least)
                backs.AddRange(Entered(face, either: false).Where(f => !Cells.Lies(f, start)));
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
    private List<Face> Entered(Face face, bool either)
    {
        var (enters, leaves) = Sides(face);
        if (either ? !enters && !leaves : !enters)
            return [];
        if (!(enters && leaves))
            return [face];
        if (Grazing(face) is not { } plane)
            throw new Untold("a curved face in its way is met on one side and passed on the other, and where it turns isn't known");
        var size = 4 * (face.BoxWithWarnings().Diagonal + plane.At.DistanceTo(face.PositionAt(0.5, 0.5)));
        var parts = TopoUtil.BoolOp([face], [ShapeBuilders.RectangleFace(size, size, Frame3D.At(plane.At, zDirection: plane.Normal))], BooleanKind.Split).Faces();
        var entered = new List<Face>();
        foreach (var part in parts)
        {
            var (into, outOf) = Sides(part);
            if (into && outOf)
                throw new Untold("a face in its way couldn't be divided where it is only grazed");
            if (into || either && outOf)
                entered.Add(part);
        }
        return entered;
    }

    // Whether the way enters through any of a face, and whether it leaves through any
    private (bool Enters, bool Leaves) Sides(Face face)
    {
        var (enters, leaves) = (false, false);
        if (face.TryGetPlane(out _))
        {
            var normal = face.NormalAt();
            foreach (var p in Edges(face))
                Say(normal.Dot(Way(p)), 1e-9);
            return (enters, leaves);
        }
        using var measuring = WarningLog.Trying();
        // Its surface over the square it lies in, and only those points that would say something new asked whether they are on it
        var within = 1e-6 + 1e-9 * face.BoxWithWarnings().Diagonal;
        const int n = 16;
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
            {
                var (u, v) = ((i + 0.013) / (n + 0.026), (j + 0.013) / (n + 0.026));
                var p = face.PositionAt(u, v);
                var along = face.NormalAt(u, v).Dot(Way(p));
                if ((along < -1e-7 && !enters || along > 1e-7 && !leaves) && face.DistanceTo(p) <= within)
                    Say(along, 1e-7);
            }
        return (enters, leaves);

        void Say(double along, double least)
        {
            enters |= along < -least;
            leaves |= along > least;
        }
    }

    protected static IEnumerable<Point3D> Edges(Face face) =>
        face.Edges().Where(e => !e.IsDegenerate).SelectMany(e => Enumerable.Range(0, 17).Select(i => e.PositionAt(i / 16.0)));

    /// <summary>Along a line, which every body it cuts ends within <paramref name="length"/> of.</summary>
    internal sealed class Along(Vector3D direction, double length) : Flow
    {
        private readonly Vector3D _d = direction.Normalized();

        protected override Vector3D Way(Point3D p) => _d;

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
                return (_axis.Origin, face.NormalAt().Cross(_w));
            throw new Untold("a round or curved part of the target stops some of the profile and lets the rest run on past it");
        }
    }
}
