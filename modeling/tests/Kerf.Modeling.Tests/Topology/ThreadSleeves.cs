// Threaded holes cut as Swarf cuts them where a hole's "sleeve" fits (Swarf's Threads.Sleeve and HoleTool): a cylinder a half
// pitch wider than the thread, less a screw of the internal form (ruled between one-turn helices and sewn, as ThreadScenes'),
// a core in the screw's middle and, blind, a plain bore below it, all in one cut, and with a lead-in cone in the same cut
// (Swarf's request 44). Any ISO 261 size, either hand, blind or through. The volume the cut takes is worked out
// independently of the kernel, by integrating over the tools' outline in cylindrical coordinates.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>One sleeve's cut: the thread's size, its allowance, the hole's length and whether it goes through, and the hand.</summary>
internal sealed record ThreadSleeve(double Major, double Pitch, double Allowance, double Length, bool Through, bool LeftHanded, bool LeadIn = false)
{
    /// <summary>A cone of its own in place of the lead-in: its radius at its foot, at its top, its height and its foot's z.</summary>
    public (double Foot, double Top, double Height, double Z)? Cone { get; init; }

    /// <summary>A 20 × 20 box, top at z = 0, the hole's length deep, in place of the sleeve's cylinder (through only).</summary>
    public bool InBox { get; init; }

    /// <summary>How far the screw, its core and its bore are moved along the axis: a few tolerances puts the wall's corners
    /// near the blank's top instead of on it.</summary>
    public double Shift { get; init; }

    /// <summary>How many starts the thread has: as many screws, a pitch apart, each rising a lead (the starts times the pitch)
    /// a turn, its side the form and then the root up to the next start.</summary>
    public int Starts { get; init; } = 1;

    // ISO 68-1: the minor diameter is the major less 1.0825 pitches (5H/4, H = √3/2 P)
    private const double MinorDepth = 1.0825317547305482;

    // How near the thread's root the plain bore below a blind thread comes, on the radius, as Swarf's Threads.Hair
    private const double Hair = 0.005;

    // The screw's inner wall as a share of its minor radius: Swarf's first try (Threads.Walls)
    private const double Wall = 0.5;

    private double P => Pitch;

    private double Lead => Pitch * Starts;

    private double RMajor => (Major + Allowance) / 2;

    private double RMinor => (Major - MinorDepth * Pitch + Allowance) / 2;

    private double Radius => RMajor + P / 2;

    // A blind sleeve is a half pitch longer than its hole, so the part goes on below the hole's floor
    private double Tall => Through ? Length : Length + P / 2;

    private double Inner => RMinor * Wall;

    private double CoreRadius => (Inner + RMinor) / 2;

    // The screw's lowest point: a pitch and a half past a through hole's far end, at a blind hole's floor (Threads.ScrewBottom)
    private double Bottom => (Through ? -Length - 1.5 * Lead : -Length) + Shift;

    // Whole turns from the bottom to a pitch and a half above the top (Threads.TurnsReaching)
    private int Turns => Math.Max(1, (int)Math.Ceiling((1.5 * Lead - Bottom) / Lead - 1 - 1e-9));

    private double CoreBottom => Bottom + 1.25 * P;

    private double BoreTop => Bottom + 1.5 * P;

    // The lead-in: a 90° cone a quarter pitch wider than the major diameter at the mouth, its tip cut off inside the hole
    private double Tip => Cone?.Foot ?? RMinor * 0.625;

    private double Mouth => RMajor + P / 4;

    private double Low => Cone?.Z ?? Tip - Mouth;

    private double ConeTop => Cone?.Top ?? Mouth + P;

    private double ConeHeight => Cone?.Height ?? P - Low;

    private bool Coned => LeadIn || Cone is not null;

    /// <summary>The blank cylinder, its top at z = 0.</summary>
    public Part Blank() => InBox
        ? new Box(20, 20, Tall, align: new Alignment(Align.Center, Align.Center, Align.Maximum))
        : new Cylinder(Radius, Tall, align: new Alignment(Align.Center, Align.Center, Align.Maximum));

    /// <summary>The blank's volume.</summary>
    public double BlankVolume => InBox ? 400 * Tall : Math.PI * Radius * Radius * Tall;

    /// <summary>The tools cut in one go: the screw, the core, the bore (blind) and the cone (with a lead-in).</summary>
    public List<Shape> Tools()
    {
        var tools = new List<Shape>();
        for (int start = 0; start < Starts; start++)
        {
            tools.Add(Screw(start));
        }

        tools.Add(new Cylinder(CoreRadius, P / 2 - CoreBottom, align: new Alignment(Align.Center, Align.Center, Align.Minimum))
            .Moved(Placement.Translation(new Vector3D(0, 0, CoreBottom))).Shape);
        if (!Through)
        {
            tools.Add(new Cylinder(RMinor - Hair, BoreTop + Length, align: new Alignment(Align.Center, Align.Center, Align.Minimum))
                .Moved(Placement.Translation(new Vector3D(0, 0, -Length))).Shape);
        }

        if (Coned)
        {
            tools.Add(new Cone(Tip, ConeTop, ConeHeight, align: new Alignment(Align.Center, Align.Center, Align.Minimum))
                .Moved(Placement.Translation(new Vector3D(0, 0, Low))).Shape);
        }

        return tools;
    }

    // The form's side in the axial plane, a pitch tall, centred on an external thread's crest; (radius, height), bottom up;
    // with several starts, the root on up to a lead above the form's foot
    private (double R, double Z)[] Side()
    {
        (double R, double Z)[] form =
        [
            (RMinor, -P / 2), (RMinor, -3 * P / 8), (RMajor, -P / 16), (RMajor, P / 16), (RMinor, 3 * P / 8), (RMinor, P / 2),
        ];
        return Starts == 1 ? form : [.. form, (RMinor, Lead - P / 2)];
    }

    // The screw: the side closed by the inner wall, carried round the helix turn by turn, each face ruled between two one-turn
    // helices, sewn into one solid (Swarf's Threads.Screw)
    private Solid Screw(int start)
    {
        var side = Side();
        double top = side[^1].Z;
        var profile = new List<(double R, double Z)> { (Inner, -P / 2) };
        profile.AddRange(side);
        profile.Add((Inner, top));
        double centre = Bottom + P / 2 + start * P;
        Edge Turn(double r, double z) => new Helix(Lead, Lead, r, new Point3D(0, 0, z), leftHanded: LeftHanded).Edge;
        var faces = new List<Face>();
        for (int t = 0; t < Turns; t++)
        {
            double z = centre + t * Lead;
            var helices = side.Select(p => Turn(p.R, z + p.Z)).ToList();
            for (int k = 0; k + 1 < helices.Count; k++)
            {
                faces.Add((Face)global::Kerf.Construction.Sweeps.Ruled(helices[k], helices[k + 1]).Value.Shape);
            }

            Edge low = Turn(Inner, z - P / 2), high = Turn(Inner, z + top);
            faces.Add((Face)global::Kerf.Construction.Sweeps.Ruled(low, high).Value.Shape);
            if (t == 0)
            {
                faces.Add((Face)global::Kerf.Construction.Sweeps.Ruled(low, helices[0]).Value.Shape);
            }

            if (t == Turns - 1)
            {
                faces.Add((Face)global::Kerf.Construction.Sweeps.Ruled(helices[^1], high).Value.Shape);
            }
        }

        Face end = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([.. profile.Select(p => new Point3D(p.R, 0, centre + p.Z))], closed: true).Value).Value;
        faces.Add(end);
        faces.Add(end.Moved(Placement.Translation(new Vector3D(0, 0, Turns * Lead))));
        return global::Kerf.Healing.HealingOperations.MakeSolid((Shell)global::Kerf.Healing.HealingOperations.Sew(faces.Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape).Value.Shape;
    }

    // The side's radius at the height h of the profile, from its foot at -P/2 to its top
    private double SideAt(double h)
    {
        var s = Side();
        double r = 0;
        for (int k = 0; k + 1 < s.Length; k++)
        {
            var (r1, z1) = s[k];
            var (r2, z2) = s[k + 1];
            if (h >= z1 && h <= z2)
            {
                r = Math.Max(r, z2 == z1 ? Math.Max(r1, r2) : r1 + (r2 - r1) * (h - z1) / (z2 - z1));
            }
        }

        return r;
    }

    // The sweep angle at which the screw's profile is at the angle θ round the axis, less whole turns: θ right-hand, −θ left
    private double FirstSweep(double theta) => LeftHanded ? (2 * Math.PI - theta) % (2 * Math.PI) : theta;

    // The radius out to which the tools take material at (θ, z): each tool reaches the axis or overlaps one that does (the
    // core and the bore are wider than the screw's inner wall), so what they take there is [0, R]. With only the screw, what it
    // takes is [Inner, R], given as the root of R² − Inner², or 0, so the integral below is the same
    private double Reach(double theta, double z, bool screwOnly)
    {
        double r = 0;
        if (screwOnly)
        {
            double side = ScrewAt(theta, z);
            return side > 0 ? Math.Sqrt(side * side - Inner * Inner) : 0;
        }

        if (z >= CoreBottom && z <= P / 2)
        {
            r = CoreRadius;
        }

        if (!Through && z >= -Length && z <= BoreTop)
        {
            r = Math.Max(r, RMinor - Hair);
        }

        if (Coned && z >= Low && z <= Low + ConeHeight)
        {
            r = Math.Max(r, Tip + (ConeTop - Tip) * (z - Low) / ConeHeight);
        }

        return Math.Max(r, ScrewAt(theta, z));
    }

    // The screw's outer radius at (θ, z), the side's at the profile's height there, or 0 where the screw isn't
    private double ScrewAt(double theta, double z)
    {
        double r = 0, first = FirstSweep(theta), top = Side()[^1].Z;
        for (int start = 0; start < Starts; start++)
        {
            double centre = Bottom + P / 2 + start * P;
            for (int k = 0; k <= Turns; k++)
            {
                double phi = first + 2 * Math.PI * k;
                if (phi > 2 * Math.PI * Turns)
                {
                    break;
                }

                double h = z - (centre + phi / (2 * Math.PI) * Lead);
                if (h >= -P / 2 && h <= top)
                {
                    r = Math.Max(r, SideAt(h));
                }
            }
        }

        return r;
    }

    /// <summary>
    /// The volume the tools take from the blank, ∫∫ R²/2 dz dθ over the blank's height and a turn: in z by Simpson's rule
    /// between the outline's breaks (where R² is a quadratic, so the rule is exact; with a lead-in each piece is halved
    /// sixteen times, as the cone crosses the form between breaks), in θ by the midpoint rule at 2048 angles.
    /// </summary>
    public double Removed() => Removed(screwOnly: false);

    /// <summary>The volume the screw alone takes from the blank, integrated as <see cref="Removed()"/> is.</summary>
    public double ScrewRemoved() => Removed(screwOnly: true);

    private double Removed(bool screwOnly)
    {
        const int angles = 2048;
        double[] form = [.. Side().Select(p => p.Z)];
        double total = 0;
        for (int i = 0; i < angles; i++)
        {
            double theta = (i + 0.5) * 2 * Math.PI / angles, first = FirstSweep(theta);
            var breaks = new List<double> { -Tall, 0, CoreBottom, P / 2, -Length, BoreTop, Low, Low + ConeHeight };
            for (int start = 0; start < Starts; start++)
            {
                double centre = Bottom + P / 2 + start * P;
                for (int k = 0; k <= Turns; k++)
                {
                    double at = centre + (first + 2 * Math.PI * k) / (2 * Math.PI) * Lead;
                    breaks.AddRange(form.Select(dz => at + dz));
                }
            }

            var zs = breaks.Where(z => z >= -Tall && z <= 0).Distinct().Order().ToList();
            double sum = 0;
            for (int j = 0; j + 1 < zs.Count; j++)
            {
                int pieces = Coned ? 16 : 1;
                for (int s = 0; s < pieces; s++)
                {
                    double a = zs[j] + (zs[j + 1] - zs[j]) * s / pieces, b = zs[j] + (zs[j + 1] - zs[j]) * (s + 1) / pieces;
                    if (b - a < 1e-14)
                    {
                        continue;
                    }

                    // Just inside the piece's ends, so a step in R at a break (a tool's end) is read on the piece's own side
                    double e = (b - a) * 1e-9;
                    double fa = Square(Reach(theta, a + e, screwOnly)), fm = Square(Reach(theta, (a + b) / 2, screwOnly)), fb = Square(Reach(theta, b - e, screwOnly));
                    sum += (b - a) / 6 * (fa + 4 * fm + fb) / 2;
                }
            }

            total += sum * 2 * Math.PI / angles;
        }

        return total;
    }

    private static double Square(double x) => x * x;

    public override string ToString() =>
        $"M{Major} × {Pitch}, allowance {Allowance}, {(Through ? "through" : "blind")} {Length}, {(LeftHanded ? "left" : "right")}-hand{(LeadIn ? ", lead-in" : "")}{(Cone is { } c ? $", cone {c}" : "")}{(InBox ? ", in a box" : "")}{(Shift != 0 ? $", the screw moved {Shift:G2}" : "")}{(Starts > 1 ? $", {Starts} starts" : "")}";
}
