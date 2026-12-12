# AGENTS.md (OpenAI Codex)

Codex works in its own clone, `~/llm-robot-car-codex`, on branch `codex-s6`.

- Read and follow `CLAUDE.md`. Every rule there applies to you.
- You are a delegated developer. Claude Code owns the architecture, integration into `semantic` and robot safety.
  Commit only on your own branch. Never push. Never change `~/llm-robot-car`.
- Never command the ESP32, move the car, or start or stop robotd or `demo_up.sh`.
- Read-only: `~/robot_state` and the existing files in `~/maps` sessions. Write only in your clone and in new
  `labels/` subfolders of a session.
- Secrets live in `~/robot_secrets`. Never read them yourself, print them or log them. The person runs any command
  that needs a key.
- Do not run the fake-ESP32 or robotd test suites unless the task says so (they share ports with Claude's runs).
- Report: what changed, test results, artifacts with paths, uncertainties, commit hashes.
