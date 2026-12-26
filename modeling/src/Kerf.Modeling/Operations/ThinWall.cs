namespace Kerf.Modeling;

/// <summary>
/// The wall a thin extrusion makes along its profile's curves instead of filling them (<see cref="ModelExtrudeOptions.Thin"/>):
/// how thick it is on each side of the curve.
/// </summary>
/// <remarks>
/// <para>
/// <b>Inside and outside.</b> Along a closed curve, inside is the side it encloses. Along an open curve, inside is the left of
/// someone walking it from its start with the normal it is extruded along pointing up, so an arc walked anticlockwise has its
/// center inside. Along a face's or sketch's outlines, inside is the face's own side of them, for its holes too: a face with
/// a hole, walled inside, gives two walls, both within the face.
/// </para>
/// <para>
/// <b>Corners</b> are sharp by default (<see cref="Join"/>), the wall as thick on both sides of the corner as along its straights. An open
/// curve's wall ends square to it.
/// </para>
/// <para>Immutable, and safe to share between threads.</para>
/// </remarks>
public sealed record ThinWall
{
    private ThinWall(double inside, double outside) => (InsideThickness, OutsideThickness) = (inside, outside);

    /// <summary>A wall of <paramref name="thickness"/>, all of it inside the curve.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The thickness isn't finite and more than zero.</exception>
    public static ThinWall Inside(double thickness) => new(Checked(thickness), 0);

    /// <summary>A wall of <paramref name="thickness"/>, all of it outside the curve.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The thickness isn't finite and more than zero.</exception>
    public static ThinWall Outside(double thickness) => new(0, Checked(thickness));

    /// <summary>A wall of <paramref name="thickness"/> in all, half on each side of the curve.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The thickness isn't finite and more than zero.</exception>
    public static ThinWall Centered(double thickness) => new(Checked(thickness) / 2, thickness / 2);

    /// <summary>A wall of <paramref name="inside"/> on the inside of the curve and <paramref name="outside"/> on the outside.</summary>
    /// <exception cref="ArgumentOutOfRangeException">A thickness isn't finite and more than zero.</exception>
    public static ThinWall TwoSided(double inside, double outside) => new(Checked(inside), Checked(outside));

    /// <summary>How thick the wall is on the inside of the curve.</summary>
    public double InsideThickness { get; }

    /// <summary>How thick the wall is on the outside of the curve.</summary>
    public double OutsideThickness { get; }

    /// <summary>The wall's whole thickness: the inside's and the outside's together.</summary>
    public double Thickness => InsideThickness + OutsideThickness;

    /// <summary>
    /// The wall's corners on the side a corner of the curve opens to: <see cref="JoinKind.Intersection"/> (the default) sharp, or
    /// <see cref="JoinKind.Arc"/> rounded about the curve's corner. On the side it closes to, the corner is always sharp.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Another kind of join.</exception>
    public JoinKind Join
    {
        get;
        init => field = value is JoinKind.Arc or JoinKind.Intersection ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A thin wall's corners are JoinKind.Intersection or JoinKind.Arc.");
    } = JoinKind.Intersection;

    // The same wall, its thicknesses times a factor
    internal ThinWall Times(double factor) => new(InsideThickness * factor, OutsideThickness * factor) { Join = Join };

    private static double Checked(double thickness) =>
        double.IsFinite(thickness) && thickness > 0 ? thickness
            : throw new LayerArgumentOutOfRangeException(nameof(thickness), thickness, "A wall's thickness must be finite and more than zero.");
}
