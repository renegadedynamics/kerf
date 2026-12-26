### Fixed: fillets at corners of four edges and more (lane MEC)

- **Fixed: where two or more of the edges at a corner of four or more were rounded, the corner was filled with a patch
  that wasn't the round, valid and without a word** (decisions 87301 to 87303; OCCT does the same). Of 4,302 pairs of rounds at made corners of four to eight
  edges 116 were right; now 4,300 of 4,411 are, and the rest carry a warning. Of 2,727 with every edge rounded 1,468 were right;
  now 2,741 of 2,745.
- **Two rounds** now meet in the mitre: what each leaves, cut alone, in common. That covers radii that differ, curved faces,
  chains and loops through several such corners, and concave corners.
- **All the edges of a corner of planes, by one radius,** now leave the pieces of ball and cylinder that the rolling ball does.
- **New warning `fillet.corner-patched`** (`FilletDiagnostics.CornerPatched`) for each corner of four edges or more that is still filled with a
  patch more than 0.01 of the radius off the ball, with the values `off` and `radius`, and the corner and its edges as shapes.
- **Results change** at such corners: other volumes and other faces. Fillets without such a corner are as they were.
- **A corner of three edges refused for its patch** (decision 86505) says which corner, how far off it is and what to try.
