// Port of: src/FoundationClasses/TKMath/GTests/gp_Ax3_Test.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;

using Kerf.Geometry;

namespace Kerf.Kernel.Foundation.Tests;

public class gp_Ax3_Test
{
    [Fact]
    public void OCC29406_SetDirectionPreservesOrientation()
    {
        // Test Main (Z) direction
        {
            // gp_Ax3::SetDirection() test
            CoordinateSystem anAx1 = new(), anAx2 = new(), anAx3 = new(), anAx4 = new();
            anAx3 = anAx3.ZReversed();
            anAx4 = anAx4.ZReversed();

            bool bDirect1 = anAx1.IsRightHanded;
            anAx1 = anAx1.WithDirection(Constants.DX());
            // Coordinate system orientation should be preserved
            Assert.Equal(bDirect1, anAx1.IsRightHanded);
            Assert.True(Constants.DX().IsEqual(anAx1.ZDirection, Angle.FromRadians(global::Kerf.Engine.Foundation.Precision.Angular())));

            bool bDirect2 = anAx2.IsRightHanded;
            anAx2 = anAx2.WithDirection(-Constants.DX());
            Assert.Equal(bDirect2, anAx2.IsRightHanded);
            Assert.True((-Constants.DX()).IsEqual(anAx2.ZDirection, Angle.FromRadians(global::Kerf.Engine.Foundation.Precision.Angular())));

            bool bDirect3 = anAx3.IsRightHanded;
            anAx3 = anAx3.WithDirection(Constants.DX());
            Assert.Equal(bDirect3, anAx3.IsRightHanded);
            Assert.True(Constants.DX().IsEqual(anAx3.ZDirection, Angle.FromRadians(global::Kerf.Engine.Foundation.Precision.Angular())));

            bool bDirect4 = anAx4.IsRightHanded;
            anAx4 = anAx4.WithDirection(-Constants.DX());
            Assert.Equal(bDirect4, anAx4.IsRightHanded);
            Assert.True((-Constants.DX()).IsEqual(anAx4.ZDirection, Angle.FromRadians(global::Kerf.Engine.Foundation.Precision.Angular())));

            // gp_Ax3::SetAxis() test
            CoordinateSystem anAx5 = new(), anAx6 = new();
            Axis3D anAx0_1 = new(Constants.Origin(), Constants.DX());
            Axis3D anAx0_2 = new(Constants.Origin(), -Constants.DX());

            bool bDirect5 = anAx5.IsRightHanded;
            anAx5 = anAx5.WithAxis(anAx0_1);
            Assert.Equal(bDirect5, anAx5.IsRightHanded);
            Assert.True(anAx0_1.Direction.IsEqual(anAx5.ZDirection, Angle.FromRadians(global::Kerf.Engine.Foundation.Precision.Angular())));

            bool bDirect6 = anAx6.IsRightHanded;
            anAx6 = anAx6.WithAxis(anAx0_2);
            Assert.Equal(bDirect6, anAx6.IsRightHanded);
            Assert.True(anAx0_2.Direction.IsEqual(anAx6.ZDirection, Angle.FromRadians(global::Kerf.Engine.Foundation.Precision.Angular())));
        }

        // Test X direction
        {
            CoordinateSystem anAx1 = new(), anAx2 = new(), anAx3 = new(), anAx4 = new();
            anAx3 = anAx3.XReversed();
            anAx4 = anAx4.XReversed();

            bool bDirect1 = anAx1.IsRightHanded;
            anAx1 = anAx1.WithXDirection(Constants.DZ());
            Assert.Equal(bDirect1, anAx1.IsRightHanded);
            Direction3D aGoodY1 = anAx1.ZDirection.Cross(Constants.DZ());
            if (anAx1.IsRightHanded)
            {
                Assert.True(aGoodY1.IsEqual(anAx1.YDirection, Angle.FromRadians(global::Kerf.Engine.Foundation.Precision.Angular())));
            }
            else
            {
                Assert.True(aGoodY1.IsOpposite(anAx1.YDirection, Angle.FromRadians(global::Kerf.Engine.Foundation.Precision.Angular())));
            }

            bool bDirect2 = anAx2.IsRightHanded;
            anAx2 = anAx2.WithXDirection(-Constants.DZ());
            Assert.Equal(bDirect2, anAx2.IsRightHanded);

            bool bDirect3 = anAx3.IsRightHanded;
            anAx3 = anAx3.WithXDirection(Constants.DZ());
            Assert.Equal(bDirect3, anAx3.IsRightHanded);

            bool bDirect4 = anAx4.IsRightHanded;
            anAx4 = anAx4.WithXDirection(-Constants.DZ());
            Assert.Equal(bDirect4, anAx4.IsRightHanded);
        }

        // Test Y direction
        {
            CoordinateSystem anAx1 = new(), anAx2 = new(), anAx3 = new(), anAx4 = new();
            anAx3 = anAx3.YReversed();
            anAx4 = anAx4.YReversed();

            bool bDirect1 = anAx1.IsRightHanded;
            anAx1 = anAx1.WithYDirection(Constants.DZ());
            Assert.Equal(bDirect1, anAx1.IsRightHanded);
            Direction3D aGoodX1 = anAx1.ZDirection.Cross(Constants.DZ());
            if (anAx1.IsRightHanded)
            {
                Assert.True(aGoodX1.IsOpposite(anAx1.XDirection, Angle.FromRadians(global::Kerf.Engine.Foundation.Precision.Angular())));
            }
            else
            {
                Assert.True(aGoodX1.IsEqual(anAx1.XDirection, Angle.FromRadians(global::Kerf.Engine.Foundation.Precision.Angular())));
            }

            bool bDirect2 = anAx2.IsRightHanded;
            anAx2 = anAx2.WithYDirection(-Constants.DZ());
            Assert.Equal(bDirect2, anAx2.IsRightHanded);

            bool bDirect3 = anAx3.IsRightHanded;
            anAx3 = anAx3.WithYDirection(Constants.DZ());
            Assert.Equal(bDirect3, anAx3.IsRightHanded);

            bool bDirect4 = anAx4.IsRightHanded;
            anAx4 = anAx4.WithYDirection(-Constants.DZ());
            Assert.Equal(bDirect4, anAx4.IsRightHanded);
        }
    }
}
