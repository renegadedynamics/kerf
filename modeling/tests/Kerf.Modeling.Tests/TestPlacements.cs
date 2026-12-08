// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Modeling.Tests;

/// <summary>
/// What the tests ported from build123d compare a placement's turn by: its intrinsic XYZ Euler angles in degrees, as a
/// vector (the modelling layer's <c>Location.Orientation</c> before unit R2; the API reads them as three Angles).
/// </summary>
internal static class TestPlacements
{
    extension(Placement placement)
    {
        public Vector3D Orientation
        {
            get
            {
                var (a, b, c) = placement.ToEulerAngles();
                return new Vector3D(a.Degrees, b.Degrees, c.Degrees);
            }
        }
    }
}
