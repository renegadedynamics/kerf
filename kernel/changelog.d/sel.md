- **A cut by several tools that touch each other face to face is made again** (decisions 92051, 92052): a cut whose
  tools touch where they cross the object, as a groove and a joint running from its side, failed
  `boolean.section-edge-lost` in 0.12.0 though its result was right, as the check read a piece of the section the
  tools' touching faces share at the wrong place. The check now reads such a piece where it lies; it still finds a
  section edge lost where tools touch. With many tools, it classifies a crossing only against the solids near it: a slab
  cut by 400 touching boxes spent 8.3 s in the check, now 0.3 s.
