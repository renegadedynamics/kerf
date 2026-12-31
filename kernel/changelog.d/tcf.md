### Added: fillets past tight corners (lane TCF)

- **`FilletOptions.TightCorners`** (`Refuse` by default, or `Collapse`, the chamfer's enum; decisions 195201 and 195202;
  `docs/fillet-corners.md`): a fillet round a flat face whose walls are square to it, by more than the radius of the upright
  rounds between them, as a box's top or a pocket's floor. The corner is used up and the rounds beside it are carried on until
  they meet, tangent all round. A box 40 × 20 × 20 with upright rounds of 2, its top rounded 5: 15341.1798.
- Drafted and curved walls, varying radii, other picked edges meeting the loop, walls without room and anything of the part in
  the way are refused, saying which. Default results are unchanged; the refusal at a tight corner now says that the option
  may build it, where the walls and corners are what it needs.
