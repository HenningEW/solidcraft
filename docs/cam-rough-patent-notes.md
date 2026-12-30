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
