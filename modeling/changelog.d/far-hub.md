### Fixed: a round lost on a part placed far from the origin (lane FAR-HUB)

- **Fixed: rounding both rims of a hub or tube to meet could leave one of them sharp**, valid and without a word, on a turned part 50 to 155 m
  from the origin (kernel decision 95851). They are built now. New since 0.13.1, which refused these.
- **Fillets that failed only because the part is far from the origin now build** (kernel decision 95852), as at the feet of square bosses and round the
  mouths of pockets. A fillet that can't be built there takes two to four times as long to fail.
- **Fixed: a fillet or a Boolean could run for minutes or longer where two curved edges lie side by side just past the tolerance**, about 3e-7 apart, and
  couldn't be cancelled (kernel decision 95853), as where a round leaves 3e-7 of a tube's wall. 0.13.1 did too.
