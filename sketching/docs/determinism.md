# Determinism

A solve gives the same numbers bit for bit on every platform Kerf runs on, desktop (x64, arm64) and the browser,
interpreted and AOT (decision 2482; Swarf caches results by their inputs and exports C# that must give the same
geometry). This is how.

## The rules

In everything solved (the equations, their derivatives, the linear algebra, the steps and their acceptance):

1. **Only + − × ÷ and √.** IEEE 754 rounds each exactly, to nearest even, on every platform .NET runs on.
   Comparisons, negation, `Math.Abs`, `Math.Round` and `Math.Floor` are exact too, and are used. Nothing from `Math`'s
   transcendental functions.
2. **No trigonometry in a residual.** Angles are kept as cross and dot products of directions, with their sense: an
   angle constraint is |u|·sin(φ − θ) from the cross and dot products, and a check that cos(φ − θ) > 0.
3. **Kerf's own angle functions** where a value needs one (`Numerics/KerfAngles.cs`): cos θ and sin θ of a driving
   angle or sweep, and the atan2 of a driven angle, an arc's sweep and the checks. They are polynomials evaluated by
   Horner's rule, with reductions written in the same operations: atan(t) on [0, 1] by atan(t) = π/6 + atan((t√3 − 1)/(t +
   √3)) above tan 15°, then 15 terms of its series; cosine and sine of degrees reduced to ±45° *in degrees* (so multiples
   of 90° are exact: cos 90° is 0, sin 180° is 0), then their series. **Accuracy, measured** (`NumericsTests`, 200,000
   random arguments each): atan2 within 4 units in the last place of `Math.Atan2`; cosine and sine within 10⁻¹⁵ of
   `Math`'s on an argument reduced the same way.
   A spline's basis (unit 19D2) is the Cox–de Boor recursion on whole-number knots, + − × ÷ alone, its span found by
   `Math.Floor`; the parameters of points on splines start from samples and Newton steps of the same operations.
4. **A fixed order of every sum**, as the code writes it; no `Math.FusedMultiplyAdd`; no parallelism; no `HashSet` or
   `Dictionary` whose order decides a number (a dictionary is used only to look up an id's index); the variables and
   rows in the order of their ids, not of insertion; LINQ's stable sorts only where ties are broken by an index.
5. **The geometry made from a solution is not covered:** `Edges()` and `GlobalPoint` go through the kernel and
   the frame's transforms, which use `Math`, and may differ in their last bits between platforms. The solved numbers
   (`Entities`, `Position`, `Measure`, `DrivenValues`, `Residuals`) don't.

## Projected geometry: where the promise starts (19D3)

Points and edges projected from a solid (`Project`, `ProjectEdges`, `OnFace`) come from Kerf.Modeling's geometry, which
isn't arithmetic alone. The boundary is the projection's output (decision 2602):

- **The projection is before the solve,** and its result is the sketch's input, as drawn positions are: the solve given
  the same projected numbers gives the same bits everywhere, by the rules above.
- **The projection's own arithmetic keeps the rules:** local x = (p − origin)·x and y = (p − origin)·y in + − × in a fixed
  order; the tests for parallel and edge-on circles and ellipses are products and differences; an edge-on arc's extent
  uses Kerf's atan2; an inclined circle's ellipse is its radius and r·|cos θ| along z × n, and an ellipse's projection
  its radii and axis from a 2 × 2 eigenproblem in closed form, + − × ÷ and √ (19D1).
- **The numbers it starts from may differ in the last bits between platforms** ([kernel/docs/ci.md](../../kernel/docs/ci.md),
  decision 2588: `Math`'s sine, cosine and their kin call each platform's C runtime). An arc's ends are its curve
  evaluated at its parameters, by cosine and sine; `OnFace`'s origin is the face's centre of mass, a numerical
  integral; a plane or a solid moved by a rotation has directions from cosine and sine; a model read from STEP or built
  by a Boolean has whatever the kernel computed. Projected again on another platform, such a sketch's input, and so its
  solved bits, may differ there in the last places.
- **Where the input is exact, so is everything:** whole or binary-fraction coordinates of a box's vertices, line edges
  evaluated as origin + t·direction along an axis, a circle's centre and radius as made, on a plane whose origin and
  axes are exact (`Frame3D.XY.Offset(10)`). `DeterminismTests.A_sketch_on_projected_geometry_is_exact_input_and_gives_the_bits_recorded`
  checks such a sketch's input is those numbers, then its hash, on every platform the suite runs on.
- **To have the same bits everywhere whatever the model,** save the projected numbers and make them again with
  `Line(…)`, `Circle(…)` and the rest, then `Reference(id)`: that is the same sketch, entity for entity, and the same
  solved bits (`DeterminismTests.Projected_numbers_saved_make_the_same_sketch_again_to_the_bit`).

## Fused multiply-add: can the compilers fuse `a * b + c` on their own?

A fused multiply-add rounds once where `a * b + c` rounds twice, so a compiler that contracted one into the other would
change results by platform. The question, for each place Kerf runs:

- **RyuJIT (x64 and arm64): no.** It emits a multiplication and an addition, and contracts only when asked explicitly
  (`Math.FusedMultiplyAdd`, the `Fma` and `AdvSimd` intrinsics, `Vector128.FusedMultiplyAdd`). Source: dotnet/runtime
  issue [#64591](https://github.com/dotnet/runtime/issues/64591), a request that arm64's JIT emit `fmadd` for
  `x * y + z`, closed by the JIT team (Tanner Gooding): "this is not a safe/legal optimization to do by default", "it is
  not an IEEE 754 compliant optimization"; its disassembly shows `fmul` then `fadd`. ECMA-335 would allow an
  implementation more precision in intermediates, which is why this is a policy of the JIT's and not a rule of the
  standard; the guard below checks it.
- **Mono's WebAssembly AOT: no.** WebAssembly's core instruction set has no scalar fused multiply-add: its scalar float
  operations are add, sub, mul, div, min, max, copysign, abs, neg, sqrt, ceil, floor, trunc and nearest
  ([the specification, numeric instructions](https://webassembly.github.io/spec/core/syntax/instructions.html)); the only
  fused forms are the relaxed-SIMD proposal's vector `relaxed_madd` for f32x4 and f64x2. So scalar `a * b + c` compiles
  to `f64.mul` then `f64.add` whatever LLVM is told; LLVM's own WebAssembly backend emits the two separately for scalar
  operations marked contractible, even with relaxed SIMD on (its test `simd-relaxed-fma.ll`). *Inferred, not checked:*
  that Mono neither enables relaxed SIMD nor auto-vectorises this code into vector `relaxed_madd`; the measurement below
  would show it.
- **Mono's interpreter: no.** It executes a multiplication and an addition as two opcodes, each rounded. Its own native
  code is built with `-ffp-contract=off` since dotnet/runtime [#64604](https://github.com/dotnet/runtime/issues/64604)
  (closed by PR #64847), which found GCC contracting by default ("it is considered a value changing optimization in the
  IEEE 754 specification and is therefore considered unsafe"). *Inferred* from the issue, not read in the build files.

**The guards:**

- `DeterminismTests.The_JIT_rounds_a_multiplication_before_an_addition`: with a = 1 + 2⁻³⁰ and c = −(1 + 2⁻²⁹),
  a·a + c is 0 rounded twice and 2⁻⁶⁰ fused (`Math.FusedMultiplyAdd` gives 2⁻⁶⁰ in the same test). It is 0 from a method
  optimised from the start (`AggressiveOptimization`), from one called 200,000 times (tier 0, then tier 1), and inlined
  in a hot loop.
- The recorded hashes of the classic sketches' solved bits, two spline sketches' (unit 19D2: a profile with a spline
  side, and a point on a spline) and two ellipse sketches' (unit 19D1: a line from a point tangent to a turned ellipse,
  and an elliptical slot), in `DeterminismTests.The_solved_bits_are_those_recorded`, on
  every platform the suite runs on (CI runs it on Windows, Linux and macOS); and the browser check, which prints the
  classic sketches' hashes and the same probe.

## Ellipses' derivatives (19D1)

The ellipse's rows ([equations.md](equations.md), "Ellipses") are longer than the others, and their second derivatives,
which the Newton phases need, would be long to write out by hand. They are taken by forward differentiation instead
(decision 2617): each row is written once over a number type (`Numerics/Jet.cs`), `Real` for its residual, `Dual` for
its gradient, `Jet` for its Hessian, over the row's variables (at most 14), and each operation is + − × ÷ or √ on the
value and the same on its derivatives, in the order the code writes them, so the value is the same bits in all three
and the rules above hold for them as for the rest. They are checked against central differences with the other rows
(`NumericsTests`, `SparseNumericsTests`).

## Measured in the browser (17A, 15 November 2026)

The five classic sketches, solved in a browser-wasm app under Node 22.17.1 (.NET 10.0.15), with Kerf main's assemblies
and Kerf.Sketching from this branch: **interpreted and AOT, every hash equal to the desktop's** (Windows x64, RyuJIT),
and the multiply-add probe 0 in both. Rough solve times, medians of 15 on a loaded machine: rectangle 0.76 ms
interpreted, 0.11 ms AOT; slot 0.94 and 0.12 ms; rounded rectangle 2.8 and 0.71 ms (desktop, fully optimised: 0.04, 0.05
and 0.38 ms). 17C measures properly.

## Measured in the browser (17C, 16 November 2026)

After 17C's sparse solve and Newton nearest-point phase, which changed every recorded hash (the positions moved by at
most 4 × 10⁻¹⁵ mm on the classic sketches), the five classic sketches and the nine timing sketches, each solved from
scratch, re-solved after a dimension change and dragged one frame, give the same 32 hashes on the desktop and in the
browser, interpreted and AOT (Node 22.17.1, .NET 10.0.15), and the probe is 0 in both. The sparse LDLᵀ keeps to the
rules: its order of elimination and of every update is fixed by the sketch's structure, and nothing in it depends on a
dictionary's order or on threads. Timings are in [dragging.md](dragging.md).
