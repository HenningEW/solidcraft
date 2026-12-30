# Roughing planner: design-around notes (own summary, not legal advice)

Status 2026-12-30. Own words only; no patent text is copied. **Before any release Henning must have this checked legally**
(no legal review has been done). The status of the EP families (EP1745400, EP2685332) in Germany was not looked up.

| Claim feature (summary) | Family | How our method differs |
|---|---|---|
| Spiral path built from families of concentric, indexed circular arcs, joined by blends into "isoloops" | Surfware/Truemill (US 8000834, 7451013), expired per Google | Our passes come from the material state (a cell grid) and an engagement computed from it; no arc families, no blends. |
| Successive circular passes whose radius and centre are chosen so engagement stays under a set value | US 8694149 (expired per Google) | We do not build the path from circles with engagement-dependent radii. Engagement is measured on the grid and used to limit the cut width and the feed. |
| Medial axis transformation of the cut boundary, path from its curves | Boeing US 9164503 (active to 2034) | No medial axis, no skeleton of the boundary in the roughing planner. |
| Pre-slot along a medial axis curve with a circular recess at each end | US 9164503 | No pre-slot on a medial axis. Entry is a helix or ramp at a place found from the material state. |
| Roughing path with constant radial depth starting in that slot | US 9164503 | Stepover follows the measured engagement, not a constant value, and does not start in a slot. |
| Rest cleared by outward spirals without reversing or slowing | US 9164503 | Connections are searched in cleared ground (grid search); no outward spiral. |

Avoid on purpose: paths of chained arcs with engagement-dependent radii; anything based on the medial axis.
If an approach touches a feature above, say so with the place and take a variant that does not.

## Legal status (Google Patents data only, not official; check the EP register before any release)

- EP1745400 (EP05742361, Surfware, engagement milling): shown as lapsed (computed 22.04.2025).
- EP2685332 (EP13173511, Boeing, medial axis / pre-slot): shown as active, Germany named, German annual fee 2026 apparently paid.
  This family is the current limit.

## Rules for the rebuild (binding)

- No medial axis transform as the basis of path generation or optimisation.
- No pre-slot on a medial axis with circular recesses at both ends.
- No roughing path "starting in the slot with constant radial depth" combined with an outward spiral without reversal.
- Also keep away from the lapsed Surfware features: indexed concentric circle families, isoloops, circular passes with engagement-dependent radii.
- From the Held/Pfeiffer paper (MATHSM = medial axis + clearance disks) only ideas are taken, not the path construction:
  the engagement angle as the controlled quantity, a model of the machined area, and a lower limit in bottlenecks.
- Where the path structure has a choice, the variant without medial axis and without a slot is taken.
  Reason: both active claim chains hang on the medial axis, which the grid material state does not use.
