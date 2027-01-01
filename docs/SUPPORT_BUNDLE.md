# Support bundle (spec)

One command, `blackbird doctor --bundle <path>`, producing a
redacted diagnostics archive for bug reports. Not yet implemented;
this spec is the contract to build against.

Contents: Blackbird version + commit, doctor output, external
tool versions (gmsh/ccx/OCP), OS/GPU summary, recent error codes,
gate status, relevant schema versions.

Never included: tokens, credentials, scene/document contents,
absolute home paths (redacted to `~/`), environment variables
except an allowlist (tool paths only).

Crash reporting is opt-in only. No silent telemetry.
