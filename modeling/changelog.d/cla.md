### Fixed: a part of a sphere read from STEP as the rest of the sphere (lane CLA)

- **Fixed: `Step.Read` could give a face on a sphere as the rest of that sphere**, valid and with no diagnostic (kernel
  decision 78001), where the face's boundary passes both poles. A hollow half ball of volume 23,631 was read as 881,147.
