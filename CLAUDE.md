# Servotrix tracker firmware - rules for AI agents and contributors

Read `../CLAUDE.md` (workspace rules, if present), `docs/MQTT_PROTOCOL.md`,
`docs/ARCHITECTURE.md`, and the portal specs (`servotrix_gps_tracker_webportal/docs/`:
`E2EE_PROTOCOL.md`, `ALERTS.md`, `DIAGNOSTICS.md`) before changing behaviour. A protocol
or payload change must be made in the spec, this firmware, the portal and
`tools/virtual_tracker.py` together.

Invariants (do not break):
- Once paired, E2EE-class data (location, cell ids, OBD, DTCs, VIN, trips, driving events,
  alert config/alerts, diagnosis, command responses) is only ever published sealed as
  `e2e/<type>`, and never logged (privacy log sanitizer).
- Command classes (`src/services/cmd_class.h`) decide signer and plaintext access;
  member/admin commands are refused as plaintext once paired.
- Immobilizer: never cut a moving vehicle; `immob_*` config is USB-console only and
  survives `config reset`; relay released at boot before restoring state.
- Bounded memory (no unbounded heap growth), no blocking on the command/MQTT path.
- Limits: MQTT RX buffer 8 KB, command ciphertext 6144 B, modem publish ≤ 10240 B.

Build and test before committing:
`~/.platformio/penv/bin/pio run -e fleet_tracker` and
`bash test/e2ee_host/run.sh`, `test/alerts_host/run.sh`, `test/diag_host/run.sh`, `test/immob_host/run.sh`.

Git: the owner keeps their own staged renames under `src/test_fw/` (and an unstaged
`src/test_fw/modem_test_main.cpp`); never stage, unstage or commit them - commit with
explicit paths (`git commit -- <paths>`).
