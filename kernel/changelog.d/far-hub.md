### Fixed: a round lost on a part placed far from the origin (lane FAR-HUB)

- **Fixed: rounding both rims of a hub or tube to meet could leave one of them sharp**, valid and without a word, on a turned part 50 to 155 m
  from the origin (new since 0.13.1, which refused these; decision 95851). They are now built, and a fillet's or a chamfer's result that still has an edge asked for,
  as sharp as it was and all along, is refused.
- **Fillets that were refused only because the part is far from the origin now build** (decision 95852): one that fails further than 64 times the
  part's size away is tried once more near the origin. Such a failure can take up to twice as long.
