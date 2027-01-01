# Error codes

Stable `bb-cli-error/1` codes (see `docs/CLI_CONTRACT.md` for exit
codes). Codes are never renamed silently; agents may match on them.
Human messages should state what, where (file/field), expected,
and the fix or next command.

`internal`, `input_unreadable`, `input_invalid`,
`input_wrong_kind`, `preflight_blocked`, `proof_verdict_failed`,
`scenario_gates_failed`, `external_tool_failed`,
`remote_cancel_poll_failed`, `vram_budget_refused`,
`modes_budget`, `mesh_empty`, `mesh_quality_violations`,
`mesh_element_budget`, `cad_validation_failed`,
`results_not_fresh`, `no_analysis_record`,
`binding_provenance_mismatch`, `results_hash_mismatch`,
`results_file_missing`, `results_path_missing`,
`cad_import_step_invalid`.

MCP/daemon surfaces should reuse these codes for the same failure.
