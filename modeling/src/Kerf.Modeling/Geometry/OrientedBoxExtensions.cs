namespace Kerf.Modeling;

/// <summary>
/// The modelling layer's members of the kernel's <see cref="OrientedBox"/> (which <c>OrientedBounds()</c> returns): its
/// coordinate system as a <see cref="Frame3D"/> and a <see cref="Placement"/>, and its distinct corners in polygon order.
/// </summary>
/// <remarks>The axes are arbitrary and may differ between platforms and OCCT versions.</remarks>
public static class OrientedBoxExtensions
{
    extension(OrientedBox box)
    {
        /// <summary>
        /// The distinct corners. A degenerate box (of a line or a planar face) has only two or four, and a flat box's
        /// corners are in order around it, ready to make a polygon. The kernel's <see cref="OrientedBox.Corners"/> gives all
        /// eight.
        /// </summary>
        public IReadOnlyList<Point3D> DistinctCorners
        {
            get
            {
                var hs = box.HalfSize;
                (int, int, int)[] order = (hs.X < Constants.Tolerance, hs.Y < Constants.Tolerance, hs.Z < Constants.Tolerance) switch
                {
                    // Straight lines
                    (true, true, false) => [(1, 1, 1), (1, 1, -1)],
                    (true, false, true) => [(1, 1, 1), (1, -1, 1)],
                    (false, true, true) => [(1, 1, 1), (-1, 1, 1)],
                    // Planar faces
                    (true, false, false) => [(1, 1, 1), (1, 1, -1), (1, -1, -1), (1, -1, 1)],
                    (false, true, false) => [(1, 1, 1), (1, 1, -1), (-1, 1, -1), (-1, 1, 1)],
                    (false, false, true) => [(1, 1, 1), (1, -1, 1), (-1, -1, 1), (-1, 1, 1)],
                    // A solid, in itertools.product((-1, 1), repeat=3) order
                    (false, false, false) =>
                    [
                        (-1, -1, -1), (-1, -1, 1), (-1, 1, -1), (-1, 1, 1),
                        (1, -1, -1), (1, -1, 1), (1, 1, -1), (1, 1, 1),
                    ],
                    _ => [(1, 1, 1)],
                };
                Frame3D plane = box.Frame;
                return order.Select(o => plane.FromLocalCoordinates(new Point3D(o.Item1 * hs.X, o.Item2 * hs.Y, o.Item3 * hs.Z))).ToArray();
            }
        }

        /// <summary>The location of the box's centre, with its axes.</summary>
        public Placement Placement => global::Kerf.Topology.Placement.FromFrame(box.Frame);

        /// <summary>The box's coordinate system: its centre, with its primary (X) and tertiary (Z) directions; the XY plane
        /// for an empty box.</summary>
        public Frame3D Frame => box.IsEmpty ? Frame3D.XY : FrameExtensions.Create(box.Center, box.XDirection, box.ZDirection);
    }
}
