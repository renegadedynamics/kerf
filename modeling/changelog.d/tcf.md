### Added: fillets past tight corners (lane TCF)

- **`ModelFilletOptions.TightCorners`**: with `TightCorners.Collapse` (of `Kerf.Fillets`), `Fillet` rounds the edges about a flat
  face by more than the radius of the upright rounds between its walls: a box's top, a pocket's floor. The corner's round is
  used up, and those of the walls beside it are carried on until they meet. By default it's refused as before, and the message
  says that the option may build it, where the walls and corners are what it needs.
- `FindMaximumFilletRadius` takes no options and answers for the default: the corner's radius.
