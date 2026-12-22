// A bolt in its tapped hole, each threaded as Swarf threads them (Swarf's Threads.Screw, HoleTool, LeadIn, Mouth, Exit and
// Threaded): a screw of the thread's form, its faces ruled between one-turn helices and sewn, cut from a blank in one go and
// turned so that every thread of one pitch and hand on the axis is one helix (Swarf's Threads.Phase: the external thread's
// crest at height 0 at angle 0). The hole goes through a block whose top is at z = 0; the bolt's tip is inside it. The
// least distance between them is worked out independently of the kernel (Reference), from the thread form alone.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// A bolt in a tapped hole: the thread's size and pitch, each side's allowance on the diameter (the hole's added, the
/// bolt's taken off), the hand, how far the bolt is moved along the axis out of step with the hole, and whether the hole
/// has its lead-in and the bolt its chamfered tip.
/// </summary>
internal sealed record ThreadFit(double Major, double Pitch, double HoleAllowance = 0.2, double BoltAllowance = 0.2, bool LeftHanded = false,
                                 double OutOfStep = 0, bool LeadIn = false, bool Chamfer = false)
{
    /// <summary>How far the bolt is moved across the axis (along X): off the hole's axis, no one screw carries both.</summary>
    public double Aside { get; init; }

    /// <summary>How many starts the threads have: as many screws a pitch apart, each rising a lead (the starts times the
    /// pitch) a turn, their sides the form and then the root up to the next start (as ThreadSleeves' are). With more than
    /// one, the bolt is its screws of the external form and a core joined, cut to its length, rather than a cylinder cut by
    /// its groove's screw; neither has a lead-in or a chamfer.</summary>
    public int Starts { get; init; } = 1;

    private double Lead => P * Starts;

    // ISO 68-1: the minor diameter is the major less 1.0825 pitches (5H/4, H = √3/2 P)
    private const double MinorDepth = 1.0825317547305482;

    // Swarf's Threads.Hair: how far a plain bore or a mouth stands off a thread's surface
    private const double Hair = 0.005;

    private double P => Pitch;

    /// <summary>The hole's major and minor radii, with its allowance.</summary>
    public double HoleMajor => (Major + HoleAllowance) / 2;

    public double HoleMinor => (Major - MinorDepth * P + HoleAllowance) / 2;

    /// <summary>The bolt's major and minor radii, less its allowance.</summary>
    public double BoltMajor => (Major - BoltAllowance) / 2;

    public double BoltMinor => (Major - MinorDepth * P - BoltAllowance) / 2;

    /// <summary>How deep the block is, the hole through it.</summary>
    public double Depth => 1.5 * Major;

    /// <summary>The bolt's tip, inside the hole, and its top, above the block.</summary>
    public double Tip => -Depth / 2;

    public double Top => 3 * P;

    private double Width => 2 * (HoleMajor + P) + 4;

    private double Turned(double bottom) => (LeftHanded ? -1 : 1) * 2 * Math.PI / Lead * (bottom + P / 2);

    /// <summary>
    /// The thread form's side in the axial plane, a pitch tall and centred on an external thread's crest (Swarf's
    /// Threads.Side): (radius, height), bottom up.
    /// </summary>
    public static (double R, double Z)[] Side(double major, double minor, double pitch) =>
    [
        (minor, -pitch / 2), (minor, -3 * pitch / 8), (major, -pitch / 16), (major, pitch / 16), (minor, 3 * pitch / 8), (minor, pitch / 2),
    ];

    // A screw's side: the form, and with several starts the root on up to a lead above the form's foot
    private (double R, double Z)[] ScrewSide(double major, double minor) =>
        Starts == 1 ? Side(major, minor, P) : [.. Side(major, minor, P), (minor, Lead - P / 2)];

    /// <summary>The tapped block: the block less the hole's screw, its core and its lead-in in one cut, then its mouth (without
    /// a lead-in) and its exit (Swarf's Tapped, cut as it is where no sleeve fits).</summary>
    public Part Hole()
    {
        double bottom = -Depth - 1.5 * Lead;
        int turns = TurnsReaching(bottom, 1.5 * Lead);
        double inner = HoleMinor / 2, core = (inner + HoleMinor) / 2, coreBottom = bottom + 1.25 * P;
        var tools = new List<Shape>();
        for (int start = 0; start < Starts; start++)
        {
            tools.Add(Screw(HoleMajor, HoleMinor, inner, turns, bottom + start * P));
        }

        tools.Add(new Cylinder(core, P / 2 - coreBottom, align: new Alignment(Align.Center, Align.Center, Align.Minimum)).Moved(Placement.Translation(new Vector3D(0, 0, coreBottom))).Shape);
        if (LeadIn)
        {
            double tip = HoleMinor * 0.625, mouth = HoleMajor + P / 4, low = -(mouth - tip);
            tools.Add(new Cone(tip, mouth + P, P - low, align: new Alignment(Align.Center, Align.Center, Align.Minimum)).Moved(Placement.Translation(new Vector3D(0, 0, low))).Shape);
        }

        Part block = new Box(Width, Width, Depth, align: new Alignment(Align.Center, Align.Center, Align.Maximum));
        Part cut = Made(block.Subtract(TurnedAll(tools, Turned(bottom))));
        var ends = new List<Shape>();
        if (!LeadIn)
        {
            ends.Add(new Cylinder(HoleMajor + Hair, P + P / 16, align: new Alignment(Align.Center, Align.Center, Align.Minimum))
                .Moved(Placement.Translation(new Vector3D(0, 0, -P / 16))).Shape);
        }

        ends.Add(new Cylinder(HoleMajor + Hair, P + P / 16, align: new Alignment(Align.Center, Align.Center, Align.Maximum))
            .Moved(Placement.Translation(new Vector3D(0, 0, -Depth + P / 16))).Shape);
        return Made(cut.Subtract(TurnedAll(ends, Turned(bottom))));
    }

    /// <summary>The bolt: a cylinder at its major radius less the screw of its groove (its wall outside it) in one cut, then,
    /// with a chamfer, a 45° ring from the root at its tip out past the crests (Swarf's Threaded); moved out of step.</summary>
    public Part Bolt()
    {
        if (Starts > 1)
        {
            return Joined();
        }

        double bottom = Tip - 1.5 * P;
        int turns = TurnsReaching(bottom, Top + 1.5 * P);
        double wall = BoltMajor + P / 2;
        Part blank = new Cylinder(BoltMajor, Top - Tip, align: new Alignment(Align.Center, Align.Center, Align.Minimum)).Moved(Placement.Translation(new Vector3D(0, 0, Tip)));
        Part cut = Made(blank.Subtract(TurnedAll([Screw(BoltMajor, BoltMinor, wall, turns, bottom)], Turned(bottom))));
        if (Chamfer)
        {
            // Swarf's ring in the bolt's frame (Z out of the tip), here with Z into the bolt from its tip
            double e = P / 4;
            Face section = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(BoltMinor - e, 0, Tip - e), new Point3D(wall + e, 0, Tip - e),
                                                         new Point3D(wall + e, 0, Tip - e + (wall + 2 * e - BoltMinor))], closed: true).Value).Value;
            Shape ring = (Solid)global::Kerf.Construction.Sweeps.Revolve(section, Axis3D.ZAxis, Angle.FromDegrees(360), copyProfile: true).Value.Shape;
            cut = Made(cut.Subtract([ring]));
        }

        return OutOfStep == 0 && Aside == 0 ? cut : cut.Moved(Placement.Translation(new Vector3D(Aside, 0, OutOfStep)));
    }

    // A bolt of several starts: its screws of the external form (each a tooth and the root on to the next start, an inner wall
    // at half its minor radius) and a core filling their middle, joined and cut to the bolt's length
    private Part Joined()
    {
        double bottom = Tip - 1.5 * Lead;
        int turns = TurnsReaching(bottom, Top + 1.5 * Lead);
        double inner = BoltMinor / 2, core = (inner + BoltMinor) / 2;
        var screws = Enumerable.Range(0, Starts).Select(start => Screw(BoltMajor, BoltMinor, inner, turns, bottom + start * P)).ToList();
        Part made = new Cylinder(core, Top - Tip + 2 * Lead, align: new Alignment(Align.Center, Align.Center, Align.Minimum)).Moved(Placement.Translation(new Vector3D(0, 0, Tip - Lead)));
        made = Made(made.Add(TurnedAll(screws, Turned(bottom))));
        Part length = new Cylinder(BoltMajor + P, Top - Tip, align: new Alignment(Align.Center, Align.Center, Align.Minimum)).Moved(Placement.Translation(new Vector3D(0, 0, Tip)));
        made = Made(made.Intersect([length.Shape]));
        return OutOfStep == 0 && Aside == 0 ? made : made.Moved(Placement.Translation(new Vector3D(Aside, 0, OutOfStep)));
    }

    private static Part Made(Result<Part> made) =>
        made.IsSuccess ? made.Value : throw new InvalidOperationException(string.Join(" ", made.Diagnostics.Select(d => d.Message)));

    private static List<Shape> TurnedAll(IEnumerable<Shape> tools, double angle) =>
        [.. tools.Select(t => new Part(t).Rotated(Axis3D.ZAxis, Angle.FromDegrees(angle * 180 / Math.PI)).Shape)];

    private int TurnsReaching(double bottom, double top) => Math.Max(1, (int)Math.Ceiling((top - bottom) / Lead - 1 - 1e-9));

    // The screw (Swarf's Threads.Screw): the side closed by a wall, carried round the helix turn by turn, each face ruled
    // between two one-turn helices, sewn into one solid
    private Shape Screw(double major, double minor, double wall, int turns, double bottom)
    {
        var side = ScrewSide(major, minor);
        double top = side[^1].Z;
        var profile = new List<(double R, double Z)> { (wall, -P / 2) };
        profile.AddRange(side);
        profile.Add((wall, top));
        double centre = bottom + P / 2;
        Edge Turn(double r, double z) => new Helix(Lead, Lead, r, new Point3D(0, 0, z), coneAngle: Angle.FromDegrees(0), leftHanded: LeftHanded).Edge;
        var faces = new List<Face>();
        for (int t = 0; t < turns; t++)
        {
            double z = centre + t * Lead;
            var helices = side.Select(p => Turn(p.R, z + p.Z)).ToList();
            for (int k = 0; k + 1 < helices.Count; k++)
            {
                faces.Add((Face)global::Kerf.Construction.Sweeps.Ruled(helices[k], helices[k + 1]).Value.Shape);
            }

            Edge low = Turn(wall, z - P / 2), high = Turn(wall, z + top);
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

        Face end = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([.. profile.Select(p => new Point3D(p.R, 0, centre + p.Z))], closed: true).Value).Value;
        faces.Add(end);
        faces.Add(end.Moved(Placement.Translation(new Vector3D(0, 0, turns * Lead))));
        return global::Kerf.Healing.HealingOperations.MakeSolid((Shell)global::Kerf.Healing.HealingOperations.Sew(faces.Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape).Value.Shape;
    }

    /// <summary>
    /// The least distance between the bolt and the hole worked out from the thread form alone, without the kernel: where the
    /// threads are engaged every helical turn is the same, so the least is the least over the two sides' profiles (each a
    /// pitch of the form, repeated) of the distance between a point of the bolt's at angle 0 and one of the hole's turned by
    /// Δ, which rises c Δ (c = the lead / 2π, negative left-hand; the form repeats every pitch, whatever the starts): r_a² + r_b² − 2 r_a r_b cos Δ + (z_a − z_b − c Δ)². Searched
    /// densely over each pair of the profiles' segments and Δ, then refined by a pattern search to 1e-15. Chamfers, the
    /// lead-in and the mouths only take material away, so they can only make the solids further apart; the bolt is long
    /// enough that the engaged turns reach this least.
    /// </summary>
    public (double Distance, double R) Reference()
    {
        double c = (LeftHanded ? -1 : 1) * Lead / (2 * Math.PI);
        var bolt = Side(BoltMajor, BoltMinor, P).Select(p => (p.R, p.Z + OutOfStep)).ToArray();
        var hole = Side(HoleMajor, HoleMinor, P);
        double best = double.PositiveInfinity, at = 0;
        for (int i = 0; i + 1 < bolt.Length; i++)
        {
            for (int j = 0; j + 1 < hole.Length; j++)
            {
                for (int k = -2; k <= 2; k++)
                {
                    var (a0, a1) = (bolt[i], bolt[i + 1]);
                    var (b0, b1) = ((hole[j].R, hole[j].Z + k * P), (hole[j + 1].R, hole[j + 1].Z + k * P));
                    double F(double s, double t, double d)
                    {
                        double ra = a0.Item1 + s * (a1.Item1 - a0.Item1), za = a0.Item2 + s * (a1.Item2 - a0.Item2);
                        double rb = b0.Item1 + t * (b1.Item1 - b0.Item1), zb = b0.Item2 + t * (b1.Item2 - b0.Item2);
                        double dz = za - zb - c * d;
                        return ra * ra + rb * rb - 2 * ra * rb * Math.Cos(d) + dz * dz;
                    }

                    // Densely: 40 × 40 in the segments, 720 in Δ over a turn
                    (double S, double T, double D, double F) seed = (0, 0, 0, double.PositiveInfinity);
                    for (int si = 0; si <= 40; si++)
                    {
                        for (int ti = 0; ti <= 40; ti++)
                        {
                            for (int di = -360; di <= 360; di++)
                            {
                                double s = si / 40.0, t = ti / 40.0, d = di * Math.PI / 360;
                                double f = F(s, t, d);
                                if (f < seed.F)
                                {
                                    seed = (s, t, d, f);
                                }
                            }
                        }
                    }

                    if (Math.Sqrt(seed.F) > best + 0.05)
                    {
                        continue;
                    }

                    // Refined by a pattern search, the segments' parameters kept within [0, 1]
                    var (bs, bt, bd, bf) = seed;
                    for (double step = 1.0 / 40; step > 1e-15; )
                    {
                        bool moved = false;
                        foreach (var (ds, dt, dd) in Steps)
                        {
                            double s = Math.Clamp(bs + ds * step, 0, 1), t = Math.Clamp(bt + dt * step, 0, 1), d = bd + dd * step;
                            double f = F(s, t, d);
                            if (f < bf)
                            {
                                (bs, bt, bd, bf, moved) = (s, t, d, f, true);
                            }
                        }

                        if (!moved)
                        {
                            step /= 2;
                        }
                    }

                    if (Math.Sqrt(bf) < best)
                    {
                        best = Math.Sqrt(bf);
                        at = a0.Item1 + bs * (a1.Item1 - a0.Item1);
                    }
                }
            }
        }

        return (best, at);
    }

    private static readonly (int, int, int)[] Steps =
        [.. from a in new[] { -1, 0, 1 } from b in new[] { -1, 0, 1 } from d in new[] { -1, 0, 1 } where a != 0 || b != 0 || d != 0 select (a, b, d)];

    /// <summary>
    /// The hand formula of Swarf's review: the flanks, at 30° to the radial, are the two allowances' radial offset times
    /// tan 30° apart along the axis, less (or more) the bolt's step; between helicoids that is δz / √(1 + tan² 30° + (L / 2πr)²), L the lead
    /// at the radius r. First order: it takes the flanks for planes at r.
    /// </summary>
    public double Hand(double r)
    {
        double tan = Math.Tan(Math.PI / 6), dz = (HoleAllowance + BoltAllowance) / 2 * tan - Math.Abs(OutOfStep), lead = Lead / (2 * Math.PI * r);
        return dz / Math.Sqrt(1 + tan * tan + lead * lead);
    }

    public override string ToString() =>
        $"M{Major} × {Pitch}, allowances {HoleAllowance} and {BoltAllowance}, {(LeftHanded ? "left" : "right")}-hand{(OutOfStep != 0 ? $", {OutOfStep:G3} out of step" : "")}{(LeadIn ? ", lead-in" : "")}{(Chamfer ? ", chamfered" : "")}{(Aside != 0 ? $", {Aside:G3} off the axis" : "")}{(Starts > 1 ? $", {Starts} starts" : "")}";
}
