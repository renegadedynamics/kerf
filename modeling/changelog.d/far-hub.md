### Fixed: a round lost on a part placed far from the origin (lane FAR-HUB)

- **Fixed: rounding both rims of a hub or tube to meet could leave one of them sharp**, valid and without a word, on a turned part 50 to 155 m
  from the origin (kernel decision 95851). They are built now. New since 0.13.1, which refused these.
- **Fillets that failed only because the part is far from the origin now build** (kernel decision 95852), as at the feet of square bosses and round the
  mouths of pockets. A fillet that can't be built there can take up to twice as long to fail.
