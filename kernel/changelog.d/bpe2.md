### Added: proved edge distances on surfaces of extrusion and revolution, periodic B-splines, parabolas and offsets (lane BPE2; internal until the assurance layer)

- **The proof of an edge's distance from its faces now models more curves and surfaces** (decisions 98901–98904, on
  98301): surfaces of extrusion and revolution (from their basis curve, any modelled kind), periodic B-spline curves and
  surfaces (in their unperiodized form, a seam inside a piece or at its end), parabolas, offset curves (3D and 2D) and
  offset surfaces (the unit normal by a rigorous inverse square root; a piece near a normal of no length is never
  proved, so such an edge stays measured, never wrongly bounded). An offset of an elementary surface is proved as the
  equivalent surface it evaluates as. Booleans' section edges on these surfaces, Unsupported before (so stated as
  measured), are now proved within their tolerances, or refuted where a tolerance understates. Left Unsupported: an
  offset of an offset curve (the constructors never store one), an offset surface over an extrusion or revolution of an
  offset curve (both need second derivatives), and a curve or surface evaluated through a Mapped or DerivBounded
  representation.
- **The proof is about twice as fast on the kinds measured** (decision 98905: a Taylor model's exact zeros stay exact): on
  OCCT's Boolean tests it now costs 0.42 of the Boolean (simple) and 0.73 (complex), from 0.86 and 1.45.
- **An understated tolerance is found even where part of the edge comes down to rounding** (decision 98906): the
  search no longer stops at the first such piece. OCCT's corpus has one: lowalgos/intss/bug32701, whose Boolean
  section edge near a surface of revolution's pole states 2.38296e-5 and reaches 2.38481e-5.
