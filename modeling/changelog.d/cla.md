### Fixed: a part of a sphere read from STEP as the rest of the sphere (lane CLA)

- **Fixed: `Step.Read` could give a face on a sphere as the rest of that sphere**, valid and with no diagnostic (kernel
  decision 78001), where the face's boundary passes both poles. A hollow half ball of volume 23,631 was read as 881,147.
### Fixed: points that classified on the wrong side of a solid (lane CLA)

- **Fixed: a point could classify on the wrong side of a solid, with no diagnostic**, by a surface of revolution (kernel
  decision 78002) or a loose edge (kernel decision 78003). Booleans on such parts could be refused or wrong.
