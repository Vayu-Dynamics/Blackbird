# Format matrix

Import/export fidelity limits. A format listed here is not a
promise of round-trip identity; tolerances are named where gated.

| Format | Import | Export | Known limits |
|---|---|---|---|
| STEP | yes | yes | Native reader: plane faces honour `face_same_sense`, cylindrical faces do not yet (known gap) |
| STL / PLY / OBJ / 3MF | yes | STL/GLB | Mesh only, no B-rep identity; units must be stated |
| Gmsh `.msh` | yes | via gmsh | External tool; quality gate applies |
| VTU | no | yes | Field export for ParaView; units in field names |
| AVL | yes | partial | Numeric parity dataset deferred (C4) |
| UIUC `.dat` | yes | no | Lednicer/Selig guards refuse malformed geometry by name |
| Scene/document JSON | yes | yes | Schema-versioned; duplicate keys refused on CLI load |
| Results JSON | yes | yes | Provenance-bound; freshness from hash/run_id only |

Round-trip gates with named tolerances are the next step; until
then this matrix is descriptive, not a verification claim.
