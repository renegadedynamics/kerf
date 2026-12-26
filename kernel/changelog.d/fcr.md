### Fixed: fillet corners filled with a patch that wasn't the round (lane FCR)

- **Fixed: where two fillets meet at a corner, the corner could be filled with a patch that stood off the round, valid
  and without a word** (decisions 86501 to 86508). The patch was out by 0.16 to 0.78 of the radius, and the result had
  one face more than it should. You met it in four ways:
  - rounding an edge longer than about 30 to 50 radii that ends under a curved top, together with the upright edge at
    its end. A block 10 wide and 50 deep under a curved top, rounded by 1, took off 3.827 where 3.949 is right;
  - rounding two edges by different radii at the corner of a box under a cylinder;
  - rounding two edges of nearly the same slope under a curved top, which touch the upright edge 10 to 30 fit
    tolerances apart. The smallest case found: a 10 mm block with a quadratic Bézier top, radius 1 and a gap of
    1.2e-5, took off 0.0057 mm³ too little. Most often this one was refused, with "Not closed" or "Bad orientation";
  - rounding the edges of a surface fitted in patches with creases between, where the fillet's end is known to less than
    the gap: a 7 x 7 bump on a 10 mm slab at radius 0.1.
- **Results change:** these corners now build as the two rounds meeting in a mitre. Of 24,000 corners of ordinary parts
  165 were wrong before; 162 of those now build right
  and 3 are refused, 109 that were refused now build, and no other corner changed. Chamfers find their corners the same
  way, and those that were refused for the third reason now build.
- **A patch that isn't the round is refused** (decision 86505): where a corner of two rounds is still
  filled, the patch is checked against the rolling ball. A cylinder cut by a plane with a big round was 0.73 of the
  radius out by another way, and is now refused. So are a top edge and the upright edge under it where the upright edge is nearly smooth
  (its faces at 172 degrees), whose patch was 0.5 to 0.63 of the radius out, and OCCT's own cases blend/simple/W4 and
  blend/tolblend_simple/F4, whose patches were folded and outside the body.
- **The same check covers fillets of a changing radius, and the end of a single fillet among flat, cylindrical, conical, spherical
  and toroidal faces,** at corners of three edges. Patches there
  were 0.07 to 3.9 of the radius out, on hulls, cut cones and crossing cylinders, and are now refused.
- **Fixed: two small chamfers of different distances could be wrong at their corner, by the order of the edges** (decision 86507).
  0.0014 and 0.0018 on a cube were out by a fifth of the smaller; they are now exact. Chamfers whose contacts on the third edge
  are up to 1e-3 apart can change slightly.
- **Native OCCT 8.0.1 has the first and third of these**, with the same figures.
- **Known faults, not new:** corners between a convex and a concave edge, knees (two fillets about an edge of the other
  kind) are not checked, nor are corners of more than three edges, where OCCT's blend is typically 0.2 of the radius off the ball. 79 of 1,920 corners of domed boxes and 671 of 5,169 corners in
  STEP files are refused for other reasons, as before.
