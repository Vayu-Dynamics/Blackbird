# Cases

Each case directory should state: what it proves, the command to
run, the expected result with tolerance, runtime, and external
tools required. Cases without that README are fixtures, not
examples — treat their numbers as uninterpreted.

Canonical first case: `aircraft_trainer` (scene + prop variant),
then `complex_trainer_vlm` (has its own README), then
`structures_cantilever` for FEA. `a320` is a geometry/blueprint
case, not a first solve.

Binary artefacts (STL/GLB/SVG) are frozen fixtures unless the case
README names the regenerating command and version.
