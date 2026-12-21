### Fixed: self-crossing lofts and sweeps built depending on their size and place (lane SCX)

- **Fixed: `Loft` and `Sweep` of a shape crossing itself could build valid far from the origin or at large sizes**
  (`construction.loft-folds`, `construction.sweep-folds`; kernel decision 99401): a loft through circles along a helix
  reaching its next coil was refused at the origin and built 1e6 from it and at 1e3 times the size, and lofts through
  many sections or of strands crossing by a thousandth built. The kinds tried (along helices, through many sections,
  strands crossing, thin sections along a closed spline) are now refused at every size and place tried, and their clear
  neighbours build; a loft along a hairpin whose legs run side by side can still build at 1e3 times the size. The check
  takes about 1.6 times as long on thin sweeps along a closed spline.
