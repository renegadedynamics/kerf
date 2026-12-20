// Port of: src/ModelingData/TKGeomBase/IntAna/IntAna_Quadric.hxx
// Port of: src/ModelingData/TKGeomBase/IntAna/IntAna_Quadric.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Intersection;

//----------------------------------------------------------------------
//--
//-- General equation of quadrics:
//--
//--   f(x,y,z) =       CXX X**2  + CYY Y**2  + CZZ Z**2
//--
//--             + 2 (  CXY X Y   + CXZ X Z   + CYZ Y Z )
//--
//--             + 2 (  CX  X     + CY  Y     + CZ  Z)
//--
//--             + CCte
//--
//----------------------------------------------------------------------

/// <summary>A quadric (plane, sphere, cylinder or cone) described by the coefficients of its equation in the
/// global coordinate system.</summary>
/// <remarks>A working object (decision 152): <c>SetQuadric</c> is public, as in OCCT. <c>SetQuadric</c> with a cone
/// or a sphere appends to the special points without clearing them, as OCCT does.</remarks>
internal sealed class Quadric
{
    private double _cxx;
    private double _cyy;
    private double _czz;
    private double _cxy;
    private double _cxz;
    private double _cyz;
    private double _cx;
    private double _cy;
    private double _cz;
    private double _cCte;
    private readonly NCollection_List<Point3D> _specialPoints = new();

    // Kerf: the surface the coefficients were made from, so they can be made again in another system from the surface moved
    // into it (LocalCoefficients) rather than from the global coefficients, whose constant term far from the origin is the
    // difference of numbers of the size of the squared distance and loses its digits
    private Kind _kind;
    private Plane3D _plane;
    private Cylinder3D _cylinder;
    private Cone3D _cone;
    private Sphere3D _sphere;

    private enum Kind
    {
        None,
        Plane,
        Cylinder,
        Cone,
        Sphere,
    }

    //----------------------------------------------------------------------
    //-- Empty Quadric
    //----------------------------------------------------------------------
    public Quadric()
    {
        _cxx = _cyy = _czz = _cxy = _cxz = _cyz = _cx = _cy = _cz = 0.0;
        _cCte = 1.0;
    }

    //----------------------------------------------------------------------
    //-- Pln  -----> Quadric
    //--
    //-- Coefficients from gp_Pln return A,B,C,D
    //--              with f(x,y,z)  =    A x    + B y   +  C z   + D
    //--
    //--  which we identify as        2(  CX x   + CY y  +  CZ z ) + CCte
    //----------------------------------------------------------------------

    /// <summary>Initializes the quadric with a plane.</summary>
    public void SetQuadric(in Plane3D p)
    {
        PlaneCoefficients(p, out _cxx, out _cyy, out _czz, out _cxy, out _cxz, out _cyz, out _cx, out _cy, out _cz, out _cCte);
        (_kind, _plane) = (Kind.Plane, p);
    }

    /// <summary>Creates a quadric from a plane.</summary>
    public Quadric(in Plane3D p)
    {
        SetQuadric(p);
    }

    private static void PlaneCoefficients(in Plane3D p, out double cxx, out double cyy, out double czz, out double cxy, out double cxz,
                                          out double cyz, out double cx, out double cy, out double cz, out double cCte)
    {
        p.Coefficients(out cx, out cy, out cz, out cCte);
        cx *= 0.5;
        cy *= 0.5;
        cz *= 0.5;
        cxx = cyy = czz = cxy = cxz = cyz = 0.0;
    }

    //----------------------------------------------------------------------
    //-- Cylinder -----> Quadric
    //----------------------------------------------------------------------

    /// <summary>Initializes the quadric with a cylinder.</summary>
    public void SetQuadric(in Cylinder3D cyl)
    {
        cyl.Coefficients(out _cxx, out _cyy, out _czz, out _cxy, out _cxz, out _cyz, out _cx, out _cy, out _cz, out _cCte);
        (_kind, _cylinder) = (Kind.Cylinder, cyl);
    }

    /// <summary>Creates a quadric from a cylinder.</summary>
    public Quadric(in Cylinder3D cyl)
    {
        SetQuadric(cyl);
    }

    //----------------------------------------------------------------------
    //-- Cone -----> Quadric
    //----------------------------------------------------------------------

    /// <summary>Creates a quadric from a cone. Its apex is a special point.</summary>
    public Quadric(in Cone3D cone)
    {
        SetQuadric(cone);
    }

    /// <summary>Initializes the quadric with a cone, and appends its apex to the special points.</summary>
    public void SetQuadric(in Cone3D cone)
    {
        cone.Coefficients(out _cxx, out _cyy, out _czz, out _cxy, out _cxz, out _cyz, out _cx, out _cy, out _cz, out _cCte);
        (_kind, _cone) = (Kind.Cone, cone);
        double vParam = -cone.ReferenceRadius / Math.Sin(cone.SemiAngle.Radians);
        _specialPoints.Append(global::Kerf.Engine.Geometry.ElSLib.Value(0.0, vParam, cone));
    }

    //----------------------------------------------------------------------
    //-- Sphere -----> Quadric
    //----------------------------------------------------------------------

    /// <summary>Initializes the quadric with a sphere, and appends its poles to the special points.</summary>
    public void SetQuadric(in Sphere3D sph)
    {
        sph.Coefficients(out _cxx, out _cyy, out _czz, out _cxy, out _cxz, out _cyz, out _cx, out _cy, out _cz, out _cCte);
        (_kind, _sphere) = (Kind.Sphere, sph);
        _specialPoints.Append(global::Kerf.Engine.Geometry.ElSLib.Value(0.0, -M_PI_2, sph));
        _specialPoints.Append(global::Kerf.Engine.Geometry.ElSLib.Value(0.0, M_PI_2, sph));
    }

    /// <summary>Creates a quadric from a sphere. Its poles are special points.</summary>
    public Quadric(in Sphere3D sph)
    {
        SetQuadric(sph);
    }

    //----------------------------------------------------------------------
    //-- Returns the coefficients of the quadric
    //----------------------------------------------------------------------

    /// <summary>
    /// The coefficients of the equation of the quadric:
    /// xCXX x² + xCYY y² + xCZZ z² + 2 (xCXY x y + xCXZ x z + xCYZ y z) + 2 (xCX x + xCY y + xCZ z) + xCCte.
    /// </summary>
    public void Coefficients(out double _CXX,
                             out double _CYY,
                             out double _CZZ,
                             out double _CXY,
                             out double _CXZ,
                             out double _CYZ,
                             out double _CX,
                             out double _CY,
                             out double _CZ,
                             out double _CCte)
    {
        _CXX = _cxx;
        _CYY = _cyy;
        _CZZ = _czz;
        _CXY = _cxy;
        _CXZ = _cxz;
        _CYZ = _cyz;
        _CX = _cx;
        _CY = _cy;
        _CZ = _cz;
        _CCte = _cCte;
    }

    //----------------------------------------------------------------------
    //-- Computes the coefficients in a new coordinate system
    //----------------------------------------------------------------------

    /// <summary>
    /// Rewrites the coefficients given (of an equation in the global coordinate system) in the local coordinate
    /// system defined by Axis.
    /// </summary>
    /// <remarks>As in OCCT, the coefficients transformed are the arguments' values, not the quadric's own: callers
    /// pass what <see cref="Coefficients"/> returned.</remarks>
    public void NewCoefficients(ref double _CXX,
                                ref double _CYY,
                                ref double _CZZ,
                                ref double _CXY,
                                ref double _CXZ,
                                ref double _CYZ,
                                ref double _CX,
                                ref double _CY,
                                ref double _CZ,
                                ref double _CCte,
                                in CoordinateSystem axis)
    {
        double t11, t12, t13, t14; // x = t11 X + t12 Y + t13 Z + t14
        double t21, t22, t23, t24; // y = t21 X + t22 Y + t23 Z + t24
        double t31, t32, t33, t34; // z = t31 X + t32 Y + t33 Z + t34

        //   = X DirX + Y DirY + Z DirZ + Loc

        double cxx, cyy, czz, cxy, cxz, cyz, cx, cy, cz, ccte;

        Transform3D trans = new Transform3D().WithChangeOfCoordinates(axis);
        trans = trans.Inverted();
        t11 = trans.Value(1, 1);
        t12 = trans.Value(1, 2);
        t13 = trans.Value(1, 3);
        t14 = trans.Value(1, 4);
        t21 = trans.Value(2, 1);
        t22 = trans.Value(2, 2);
        t23 = trans.Value(2, 3);
        t24 = trans.Value(2, 4);
        t31 = trans.Value(3, 1);
        t32 = trans.Value(3, 2);
        t33 = trans.Value(3, 3);
        t34 = trans.Value(3, 4);

        //      P0(x,y,z)=_CXX x x + _CYY y y + ... + _CCte =0  (x,y,z "absolute" coordinates)
        // and  P1(X(x,y,z),Y(x,y,z),Z(x,y,z))=P0(x,y,z)
        //
        // with P1(X,Y,Z)= Cxx X X + Cyy Y Y + Czz Z Z + 2 Cxy X Y ... + Ccte
        //               = _CXX  x x + _CYY  y y  +  ...  +  _CCte

        double t11_P2 = t11 * t11;
        double t21_P2 = t21 * t21;
        double t31_P2 = t31 * t31;
        double t12_P2 = t12 * t12;
        double t22_P2 = t22 * t22;
        double t32_P2 = t32 * t32;
        double t13_P2 = t13 * t13;
        double t23_P2 = t23 * t23;
        double t33_P2 = t33 * t33;
        double t14_P2 = t14 * t14;
        double t24_P2 = t24 * t24;
        double t34_P2 = t34 * t34;

        ccte = ((_CCte) + t14_P2 * (_CXX) + t24_P2 * (_CYY) + t34_P2 * (_CZZ)
                + 2.0
                    * (t14 * ((_CX) + t24 * (_CXY) + t34 * (_CXZ)) + t24 * ((_CY) + t34 * (_CYZ))
                       + t34 * (_CZ)));

        cxx = (t11_P2 * (_CXX) + t21_P2 * (_CYY) + t31_P2 * (_CZZ)
               + 2.0 * (t11 * (t21 * (_CXY) + t31 * (_CXZ)) + t21 * t31 * (_CYZ)));

        cyy = (t12_P2 * (_CXX) + t22_P2 * (_CYY) + t32_P2 * (_CZZ)
               + 2.0 * (t12 * (t22 * (_CXY) + t32 * (_CXZ)) + t22 * t32 * (_CYZ)));

        czz = (t13_P2 * (_CXX) + t33_P2 * (_CZZ) + t23_P2 * (_CYY)
               + 2.0 * (t13 * (t23 * (_CXY) + t33 * (_CXZ)) + t23 * t33 * (_CYZ)));

        cz = (t13 * (_CX) + t13 * (t14 * (_CXX) + t24 * (_CXY) + t34 * (_CXZ))
              + t14 * (t23 * (_CXY) + t33 * (_CXZ)) + t23 * ((_CY) + t24 * (_CYY) + t34 * (_CYZ))
              + t33 * (t24 * (_CYZ) + (_CZ) + t34 * (_CZZ)));

        cx = (t11 * ((_CX) + t14 * (_CXX) + t24 * (_CXY) + t34 * (_CXZ))
              + t14 * (t21 * (_CXY) + t31 * (_CXZ)) + t21 * ((_CY) + t24 * (_CYY) + t34 * (_CYZ))
              + t31 * (t24 * (_CYZ) + (_CZ) + t34 * (_CZZ)));

        cxy = (t11 * (t12 * (_CXX) + t22 * (_CXY) + t32 * (_CXZ)) + t12 * (t21 * (_CXY) + t31 * (_CXZ))
               + t21 * (t22 * (_CYY) + t32 * (_CYZ)) + t31 * (t22 * (_CYZ) + t32 * (_CZZ)));

        cxz = (t11 * (t13 * (_CXX) + t23 * (_CXY) + t33 * (_CXZ)) + t13 * (t21 * (_CXY) + t31 * (_CXZ))
               + t21 * (t23 * (_CYY) + t33 * (_CYZ)) + t31 * (t23 * (_CYZ) + t33 * (_CZZ)));

        cy = (t12 * ((_CX) + t14 * (_CXX) + t24 * (_CXY) + t34 * (_CXZ))
              + t14 * (t22 * (_CXY) + t32 * (_CXZ)) + t22 * ((_CY) + t24 * (_CYY) + t34 * (_CYZ))
              + t32 * ((_CZ) + t24 * (_CYZ) + t34 * (_CZZ)));

        cyz = (t12 * (t13 * (_CXX) + t23 * (_CXY) + t33 * (_CXZ)) + t13 * (t22 * (_CXY) + t32 * (_CXZ))
               + t22 * (t23 * (_CYY) + t33 * (_CYZ)) + t32 * (t23 * (_CYZ) + t33 * (_CZZ)));

        _CXX = cxx;
        _CYY = cyy;
        _CZZ = czz;
        _CX = cx;
        _CY = cy;
        _CZ = cz;
        _CXY = cxy;
        _CXZ = cxz;
        _CYZ = cyz;
        _CCte = ccte;
    }

    /// <summary>
    /// Kerf: the coefficients of the quadric's equation in the system <paramref name="axis"/>, made from its surface moved
    /// into that system: translated by the system's origin first, which loses nothing where the surface lies near it, then
    /// turned. <see cref="NewCoefficients"/> rewrites the global coefficients instead, whose constant term (a sphere's
    /// |c|² − r²) and the terms it is rewritten with are of the size of the squared distance from the origin, so that 1e6 from
    /// it a sphere of radius 10 kept about 1e-4 of its radius's digits, and 1e8 from it none.
    /// </summary>
    internal void LocalCoefficients(in CoordinateSystem axis, out double cxx, out double cyy, out double czz, out double cxy,
                                    out double cxz, out double cyz, out double cx, out double cy, out double cz, out double cCte,
                                    bool always = false)
    {
        if (!always && NearOrigin(axis.Origin))
        {
            // Near the origin the global coefficients keep their digits: rewritten as OCCT does, so results there are
            // OCCT's to the last place (the classifier's and the fillet's parity tests read them)
            Coefficients(out cxx, out cyy, out czz, out cxy, out cxz, out cyz, out cx, out cy, out cz, out cCte);
            NewCoefficients(ref cxx, ref cyy, ref czz, ref cxy, ref cxz, ref cyz, ref cx, ref cy, ref cz, ref cCte, axis);
            return;
        }
        var shift = new Vector3D(-axis.Origin.X, -axis.Origin.Y, -axis.Origin.Z);
        Transform3D turn = Transform3D.ChangeOfCoordinates(axis.Translated(shift));
        switch (_kind)
        {
            case Kind.Plane:
                PlaneCoefficients(_plane.Translated(shift).Transformed(turn), out cxx, out cyy, out czz, out cxy, out cxz, out cyz, out cx, out cy, out cz, out cCte);
                return;
            case Kind.Cylinder:
                _cylinder.Translated(shift).Transformed(turn).Coefficients(out cxx, out cyy, out czz, out cxy, out cxz, out cyz, out cx, out cy, out cz, out cCte);
                return;
            case Kind.Cone:
                // Placed at its apex, radius 0 there: placed at its circle of reference, the constant term is the difference of
                // that radius squared and the terms that cancel it (16 − 32 + 16 for a cone of radius 4 and height 6), its
                // rounding moving the double root of a line through the apex by its square root (the review of 97901)
                ApexCone(_cone).Translated(shift).Transformed(turn).Coefficients(out cxx, out cyy, out czz, out cxy, out cxz, out cyz, out cx, out cy, out cz, out cCte);
                return;
            case Kind.Sphere:
                _sphere.Translated(shift).Transformed(turn).Coefficients(out cxx, out cyy, out czz, out cxy, out cxz, out cyz, out cx, out cy, out cz, out cCte);
                return;
            default:
                Coefficients(out cxx, out cyy, out czz, out cxy, out cxz, out cyz, out cx, out cy, out cz, out cCte);
                NewCoefficients(ref cxx, ref cyy, ref czz, ref cxy, ref cxz, ref cyz, ref cx, ref cy, ref cz, ref cCte, axis);
                return;
        }
    }

    // The same cone placed at its apex, its reference radius 0 there; the cone itself where that can't be made
    private static Cone3D ApexCone(in Cone3D cone)
    {
        try
        {
            return new Cone3D(cone.CoordinateSystem.WithOrigin(cone.Apex), cone.SemiAngle, 0.0);
        }
        catch (Exception e) when (global::Kerf.Engine.Foundation.Refusal.IsFailure(e))
        {
            return cone;
        }
    }

    /// <summary>Kerf: how far from the origin (its largest coordinate), in multiples of the quadric's size (its radius, at
    /// least 1), a point and the quadric's own placement may be for the global coefficients to be used as they are. Their
    /// constant term is rounded by about ε times the reach squared, against the radius squared it is read beside: within
    /// 1024 times the radius that loses at most 20 of a double's 52 bits, about 2e-10 of the radius, where OCCT's own
    /// rounding is the same order; past it the local form keeps them.</summary>
    internal const double NearReach = 1024;

    /// <summary>Kerf: whether <paramref name="p"/> and the quadric's placement are both within <see cref="NearReach"/> times
    /// its size of the origin in every coordinate, where the global coefficients serve. A plane's always do: its
    /// coefficients are linear, rounded by ε times the reach, the coordinates' own rounding there.</summary>
    /// <remarks>
    /// Review of 97901 (lane SCL2): the first round switched at 1024 whatever the size, and parts of radius 20 to 5000 a
    /// few thousand from the origin, where the global form loses nothing that matters, took the local form's other
    /// rounding: a cylinder and a sphere of radius 20 almost tangent along a circle (OCCT's bug27431, at 2536) gave 7 section curves for OCCT's
    /// 4, and Booleans of cylinders of radius 5000 (CrossingsApartTests, BooleanVolumeTests) other gaps.
    /// </remarks>
    internal bool NearOrigin(in Point3D p)
    {
        (Point3D own, double size) = _kind switch
        {
            Kind.Plane => (_plane.Origin, double.PositiveInfinity),
            Kind.Cylinder => (_cylinder.Axis.Origin, _cylinder.Radius),
            Kind.Cone => (_cone.Origin, _cone.ReferenceRadius),
            Kind.Sphere => (_sphere.Origin, _sphere.Radius),
            _ => (p, 1.0),
        };
        double limit = NearReach * Math.Max(1, size);
        static double Reach(in Point3D q) => Math.Max(Math.Abs(q.X), Math.Max(Math.Abs(q.Y), Math.Abs(q.Z)));
        return Reach(p) <= limit && Reach(own) <= limit;
    }

    /// <summary>Kerf: whether the quadric is a cone whose apex <paramref name="line"/> passes within <paramref name="share"/>
    /// of the coordinates' size there (the largest of the apex's and the line's origin's, at least 1).</summary>
    internal bool ApexNear(in Line3D line, double share)
    {
        if (_kind != Kind.Cone)
        {
            return false;
        }
        Point3D apex = _cone.Apex;
        Point3D origin = line.Origin;
        Vector3D d = new(line.Direction);
        Vector3D toApex = new(origin, apex);
        double off = (toApex - d * toApex.Dot(d)).Magnitude;
        static double Reach(in Point3D q) => Math.Max(Math.Abs(q.X), Math.Max(Math.Abs(q.Y), Math.Abs(q.Z)));
        return off <= share * Math.Max(1, Math.Max(Reach(apex), Reach(origin)));
    }

    /// <summary>Kerf: the point a frame for <see cref="LocalCoefficients"/> is best placed at for points near
    /// <paramref name="near"/>: a sphere's centre, the point of a cylinder's or cone's axis nearest it, or the point of the
    /// plane nearest it; <paramref name="near"/> itself for an empty quadric.</summary>
    internal Point3D Anchor(in Point3D near)
    {
        switch (_kind)
        {
            case Kind.Sphere:
                return _sphere.Origin;
            case Kind.Cylinder:
                return OnAxis(_cylinder.Axis, near);
            case Kind.Cone:
                return OnAxis(_cone.Axis, near);
            case Kind.Plane:
                Point3D o = _plane.Origin;
                Vector3D n = new(_plane.Axis.Direction);
                return near.Translated(n * -new Vector3D(o, near).Dot(n));
            default:
                return near;
        }

        static Point3D OnAxis(in Axis3D axis, in Point3D p)
        {
            Vector3D d = new(axis.Direction);
            return axis.Origin.Translated(d * new Vector3D(axis.Origin, p).Dot(d));
        }
    }

    /// <summary>The special points (singularities): a cone's apex, a sphere's poles. A copy.</summary>
    public IReadOnlyList<Point3D> SpecialPoints() => ImmutableArrays.Copy<Point3D>([.. _specialPoints]);

    /// <summary>The stored list of special points (OCCT's <c>SpecialPoints()</c>). Don't modify.</summary>
    internal NCollection_List<Point3D> InternalSpecialPoints() => _specialPoints;
}
