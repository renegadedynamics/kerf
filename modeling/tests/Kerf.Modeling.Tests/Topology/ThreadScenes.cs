// Threads made as Swarf makes them (its request 43), from Kerf's API: an ISO 68-1 form swept a turn at a time as faces ruled
// between one-turn helices, sewn into one solid, then cut from a plate (a tapped hole, directly or by Swarf's sleeve) or
// from a rod (a bolt), each 0.1 mm off the standard radially, so a bolt passes through its tapped hole with a gap.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

internal static class ThreadScenes
{
    // ISO 68-1: the minor diameter is the major less 1.0825 pitches (5H/4, H = √3/2 P)
    private const double MinorDepth = 1.0825317547305482;

    public const double Major = 5, Pitch = 0.8, Allowance = 0.2;

    /// <summary>The tapped hole's radii (the form's, plus half the allowance).</summary>
    public static readonly double HoleMajor = (Major + Allowance) / 2, HoleMinor = (Major - MinorDepth * Pitch + Allowance) / 2;

    /// <summary>The bolt's radii (less half the allowance).</summary>
    public static readonly double BoltMajor = (Major - Allowance) / 2, BoltMinor = (Major - MinorDepth * Pitch - Allowance) / 2;

    /// <summary>
    /// The form's side in the axial plane, a pitch tall, centred on an external thread's crest: flats of P/8 at the major
    /// radius and P/4 at the minor, flanks at 30° to the radial; (radius, height) from the bottom up.
    /// </summary>
    public static (double R, double Z)[] Side(double major, double minor) =>
    [
        (minor, -Pitch / 2), (minor, -3 * Pitch / 8), (major, -Pitch / 16), (major, Pitch / 16), (minor, 3 * Pitch / 8), (minor, Pitch / 2),
    ];

    /// <summary>
    /// The radius of the form's side at <paramref name="z"/> on the half-plane at <paramref name="angle"/> (radians), for a
    /// right-hand screw whose crest is at height 0 at angle 0.
    /// </summary>
    public static double SideAt(double major, double minor, double angle, double z)
    {
        double h = z - angle / (2 * Math.PI) * Pitch;
        h -= Math.Floor(h / Pitch + 0.5) * Pitch;
        var side = Side(major, minor);
        for (int k = 0; k + 1 < side.Length; k++)
        {
            var (r1, z1) = side[k];
            var (r2, z2) = side[k + 1];
            if (h >= z1 && h <= z2)
            {
                return r1 + (r2 - r1) * (h - z1) / (z2 - z1);
            }
        }

        return minor;
    }

    /// <summary>
    /// A screw: <paramref name="turns"/> turns of the form's side closed by a plain wall at <paramref name="wall"/> (inside
    /// the side or outside it), about Z, right-hand, its first turn's crest at <paramref name="first"/> at angle 0. Each face
    /// is ruled between two one-turn helices; the faces are sewn into one solid.
    /// </summary>
    public static Solid Screw(double major, double minor, double wall, int turns, double first)
    {
        var side = Side(major, minor);
        var profile = new List<(double R, double Z)> { (wall, -Pitch / 2) };
        profile.AddRange(side);
        profile.Add((wall, Pitch / 2));
        Edge Turn(double r, double z) => new Helix(Pitch, Pitch, r, new Point3D(0, 0, z)).Edge;
        var faces = new List<Face>();
        for (int t = 0; t < turns; t++)
        {
            double z = first + t * Pitch;
            var helices = side.Select(p => Turn(p.R, z + p.Z)).ToList();
            for (int k = 0; k + 1 < helices.Count; k++)
            {
                faces.Add((Face)global::Kerf.Construction.Sweeps.Ruled(helices[k], helices[k + 1]).Value.Shape);
            }

            Edge low = Turn(wall, z - Pitch / 2), high = Turn(wall, z + Pitch / 2);
            faces.Add((Face)global::Kerf.Construction.Sweeps.Ruled(low, high).Value.Shape);
            if (t == 0)
            {
                faces.Add((Face)global::Kerf.Construction.Sweeps.Ruled(low, helices[0]).Value.Shape);
            }

            if (t == turns - 1)
            {
                faces.Add((Face)global::Kerf.Construction.Sweeps.Ruled(helices[^1], high).Value.Shape);
            }
        }

        Face end = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([.. profile.Select(p => new Point3D(p.R, 0, first + p.Z))], closed: true).Value).Value;
        faces.Add(end);
        faces.Add(end.Moved(Placement.Translation(new Vector3D(0, 0, turns * Pitch))));
        return global::Kerf.Healing.HealingOperations.MakeSolid((Shell)global::Kerf.Healing.HealingOperations.Sew(faces.Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape).Value.Shape;
    }

    /// <summary>
    /// A 20 × 20 plate <paramref name="thickness"/> thick, its top at z = 0, tapped M5 through at the origin with the
    /// allowance by a direct cut: the screw of the internal form runs a pitch and a half past both faces, its first turn's
    /// crest on a whole pitch so that its helix is the bolt's, and a core fills its middle.
    /// </summary>
    public static Part TappedPlate(double thickness)
    {
        double inner = HoleMinor / 2, core = (inner + HoleMinor) / 2;
        double first = Math.Floor((-thickness - 1.5 * Pitch) / Pitch) * Pitch;
        int turns = (int)Math.Ceiling((1.5 * Pitch - first) / Pitch);
        Solid screw = Screw(HoleMajor, HoleMinor, inner, turns, first);
        double coreBottom = first + 0.75 * Pitch, coreTop = first + turns * Pitch - 0.75 * Pitch;
        Part coreCylinder = new Cylinder(core, coreTop - coreBottom, align: new Alignment(Align.Center, Align.Center, Align.Minimum))
            .Moved(Placement.Translation(new Vector3D(0, 0, coreBottom)));
        Part box = new Box(20, 20, thickness, align: new Alignment(Align.Center, Align.Center, Align.Maximum));
        return box.Subtract([(Shape)screw, coreCylinder.Shape]).Value;
    }

    // A tool turned about Z by an angle in radians
    private static Shape Turned(Shape tool, double angle) => new Part(tool).Rotated(Axis3D.ZAxis, Angle.FromDegrees(angle * 180 / Math.PI)).Shape;

    // The turn Swarf gives a right-hand tool on Z whose frame is at height `origin` and whose screw starts at `bottom` in it,
    // so that the form's crest is at height 0 at angle 0 whichever way it was made: a hole and its bolt are one helix
    private static double Phase(double origin, double bottom)
    {
        double angle = 2 * Math.PI / Pitch * (origin + bottom + Pitch / 2) % (2 * Math.PI);
        return angle < 0 ? angle + 2 * Math.PI : angle;
    }

    // How many whole turns a screw starting at `bottom` needs to reach `top`: its first and last turns are part-turns
    private static int TurnsReaching(double bottom, double top) => Math.Max(1, (int)Math.Ceiling((top - bottom) / Pitch - 1 - 1e-9));

    /// <summary>
    /// A 20 × 20 plate <paramref name="thickness"/> thick, top at 0, tapped M5 through at the origin as Swarf makes a hole
    /// where its sleeve fits: a cylinder a half pitch wider than the major diameter, the screw and its core cut from it, then
    /// the lead-in cone (or a mouth a hair wider than the major diameter) and the exit's mouth; the plate bored to the
    /// sleeve's size, and the sleeve, turned to its phase, sewn in face to face, the bore's wall and the sleeve's outside
    /// left out, and cleaned.
    /// </summary>
    public static Part SleevedPlate(double thickness, bool leadIn)
    {
        const double hair = 0.005;
        double radius = HoleMajor + Pitch / 2, bottom = -thickness - 1.5 * Pitch;
        double inner = HoleMinor / 2, core = (inner + HoleMinor) / 2, coreBottom = bottom + 1.25 * Pitch;
        Solid screw = Screw(HoleMajor, HoleMinor, inner, TurnsReaching(bottom, 1.5 * Pitch), bottom + Pitch / 2);
        Part coreCylinder = new Cylinder(core, Pitch / 2 - coreBottom, align: new Alignment(Align.Center, Align.Center, Align.Minimum))
            .Moved(Placement.Translation(new Vector3D(0, 0, coreBottom)));
        Part blank = new Cylinder(radius, thickness, align: new Alignment(Align.Center, Align.Center, Align.Maximum));
        Part sleeve = blank.Subtract([(Shape)screw, coreCylinder.Shape]).Value;
        double tip = HoleMinor * 0.625, mouth = HoleMajor + Pitch / 4, low = tip - mouth;
        Part start = leadIn
            ? new Cone(tip, mouth + Pitch, Pitch - low, align: new Alignment(Align.Center, Align.Center, Align.Minimum)).Moved(Placement.Translation(new Vector3D(0, 0, low)))
            : new Cylinder(HoleMajor + hair, Pitch + Pitch / 16, align: new Alignment(Align.Center, Align.Center, Align.Minimum)).Moved(Placement.Translation(new Vector3D(0, 0, -Pitch / 16)));
        Part exit = new Cylinder(HoleMajor + hair, Pitch + Pitch / 16, align: new Alignment(Align.Center, Align.Center, Align.Maximum))
            .Moved(Placement.Translation(new Vector3D(0, 0, -thickness + Pitch / 16)));
        sleeve = sleeve.Subtract([start.Shape, exit.Shape]).Value;

        Part box = new Box(20, 20, thickness, align: new Alignment(Align.Center, Align.Center, Align.Maximum));
        Part bore = new Cylinder(radius, thickness + 1, align: new Alignment(Align.Center, Align.Center, Align.Maximum)).Moved(Placement.Translation(new Vector3D(0, 0, 1)));
        Part bored = box.Subtract([bore.Shape]).Value;
        var placed = new Part(Turned(sleeve.Shape, Phase(0, bottom)));
        bool Spent(Face f) => f.GeometryKind == GeometryKind.Cylinder && f.Radius is { } r && Math.Abs(r - radius) < 1e-7;
        var faces = bored.Faces().Where(f => !Spent(f)).Concat(placed.Faces().Where(f => !Spent(f))).ToList();
        return new Part(global::Kerf.Healing.HealingOperations.MakeSolid((Shell)global::Kerf.Healing.HealingOperations.Sew(faces.Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape).Value.Shape).Clean();
    }

    /// <summary>
    /// A bolt as Swarf threads a cylinder's face: a rod Ø5 from <paramref name="low"/> to <paramref name="high"/> on Z,
    /// threaded from its top over its whole length, less the allowance, by cutting away a screw of the external form closed
    /// outside it, turned to its phase; with <paramref name="chamfer"/>, a 45° chamfer from the root at the top, out past the
    /// crests, cut after.
    /// </summary>
    public static Part Bolt(double low, double high, bool chamfer = false)
    {
        double bottom = -(high - low) - 1.5 * Pitch, wall = Major / 2 + Pitch / 2;
        Solid screw = Screw(BoltMajor, BoltMinor, wall, TurnsReaching(bottom, 1.5 * Pitch), bottom + Pitch / 2);
        var top = Placement.Translation(new Vector3D(0, 0, high));
        Part rod = new Cylinder(Major / 2, high - low, align: new Alignment(Align.Center, Align.Center, Align.Minimum))
            .Moved(Placement.Translation(new Vector3D(0, 0, low)));
        Part bolt = rod.Subtract([new Part(Turned((Shape)screw, Phase(high, bottom))).Moved(top).Shape]).Value;
        if (!chamfer)
        {
            return bolt;
        }

        double e = Pitch / 4;
        Face triangle = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([
            new Point3D(BoltMinor - e, 0, e), new Point3D(wall + e, 0, e), new Point3D(wall + e, 0, e - (wall + 2 * e - BoltMinor))], closed: true).Value).Value;
        Part ring = Kerf.Modeling.Operations.Revolve((Shape)triangle, Axis3D.ZAxis, Angle.FromDegrees(360)).Value;
        return bolt.Subtract([ring.Moved(top).Shape]).Value;
    }
}
