// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Geometry;

/// <summary>
/// A curve's point and derivatives at a parameter, up to the third: what <c>Curve3D.Derivatives</c> returns in place of
/// OCCT's <c>D1</c>, <c>D2</c> and <c>D3</c>. The derivatives above <see cref="Order"/> are zero.
/// </summary>
/// <param name="Order">How many derivatives were computed, 0 to 3.</param>
/// <param name="Point">The point.</param>
/// <param name="FirstDerivative">The first derivative.</param>
/// <param name="SecondDerivative">The second derivative.</param>
/// <param name="ThirdDerivative">The third derivative.</param>
public readonly record struct CurveDerivatives(int Order, Point3D Point, Vector3D FirstDerivative = default, Vector3D SecondDerivative = default, Vector3D ThirdDerivative = default);

/// <summary>A 2D curve's point and derivatives at a parameter, up to the third (<see cref="CurveDerivatives"/>'s twin).</summary>
/// <param name="Order">How many derivatives were computed, 0 to 3.</param>
/// <param name="Point">The point.</param>
/// <param name="FirstDerivative">The first derivative.</param>
/// <param name="SecondDerivative">The second derivative.</param>
/// <param name="ThirdDerivative">The third derivative.</param>
public readonly record struct CurveDerivatives2D(int Order, Point2D Point, Vector2D FirstDerivative = default, Vector2D SecondDerivative = default, Vector2D ThirdDerivative = default);

/// <summary>
/// A surface's point and partial derivatives at (u, v), up to the third order: what <c>Surface.Derivatives</c> returns in
/// place of OCCT's <c>D1</c>, <c>D2</c> and <c>D3</c>. The derivatives above <see cref="Order"/> are zero.
/// </summary>
/// <param name="Order">The highest order computed, 0 to 3.</param>
/// <param name="Point">The point.</param>
/// <param name="DerivativeU">The first derivative in u.</param>
/// <param name="DerivativeV">The first derivative in v.</param>
/// <param name="DerivativeUU">The second derivative in u.</param>
/// <param name="DerivativeVV">The second derivative in v.</param>
/// <param name="DerivativeUV">The mixed second derivative.</param>
/// <param name="DerivativeUUU">The third derivative in u.</param>
/// <param name="DerivativeVVV">The third derivative in v.</param>
/// <param name="DerivativeUUV">The third derivative, twice in u and once in v.</param>
/// <param name="DerivativeUVV">The third derivative, once in u and twice in v.</param>
public readonly record struct SurfaceDerivatives(int Order, Point3D Point, Vector3D DerivativeU = default, Vector3D DerivativeV = default,
                                                 Vector3D DerivativeUU = default, Vector3D DerivativeVV = default, Vector3D DerivativeUV = default,
                                                 Vector3D DerivativeUUU = default, Vector3D DerivativeVVV = default, Vector3D DerivativeUUV = default,
                                                 Vector3D DerivativeUVV = default);

/// <summary>A point on a curve: its parameter, the point, and its distance from what was projected.</summary>
/// <param name="Parameter">The curve's parameter.</param>
/// <param name="Point">The point on the curve.</param>
/// <param name="Distance">The distance from the point projected; zero where there was none.</param>
public readonly record struct CurvePoint(double Parameter, Point3D Point, double Distance = 0);

/// <summary>A point on a 2D curve: its parameter, the point, and its distance from what was projected.</summary>
/// <param name="Parameter">The curve's parameter.</param>
/// <param name="Point">The point on the curve.</param>
/// <param name="Distance">The distance from the point projected; zero where there was none.</param>
public readonly record struct CurvePoint2D(double Parameter, Point2D Point, double Distance = 0);

/// <summary>A point on a surface: its parameters, the point, and its distance from what was projected.</summary>
/// <param name="U">The surface's U parameter.</param>
/// <param name="V">The surface's V parameter.</param>
/// <param name="Point">The point on the surface.</param>
/// <param name="Distance">The distance from the point projected; zero where there was none.</param>
public readonly record struct SurfacePoint(double U, double V, Point3D Point, double Distance = 0);
