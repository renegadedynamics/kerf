- **Sections, slices and intersections with a face that isn't elementary can now fail with `boolean.section-contact-missed`**
  (kernel decisions 91201 to 91204), where the kernel's section is proved to miss a tangential contact (a tangent line
  returned as its two ends, a touch point as nothing) instead of returning it silently incomplete.
