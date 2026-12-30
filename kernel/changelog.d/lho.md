### Fixed: hollows that were right and were refused

- **A wall outwards beside an opening that meets its floor at under 3 degrees is made again** (decision 96151): a tray whose floor falls 1 degree to a
  valley, one side of the floor open, was refused as too thick. 0.13.1 made it; no released version refused it.
- **An offset inwards no longer leaves slivers where there is no room** (decision 96152): a bar with slots, moved in nearly to its middle, came out as its
  core and a sliver for each round face between them, with nothing said and up to three times its volume; `ThickSolid` with nothing opened gave them as
  rooms of its wall. Both had them in 0.13.1 too.
