# AGENT.md

Rules for AI agents (Claude, Copilot, others) working in this folder and its repos.

## Attribution: never add Claude as a contributor

- No `Co-Authored-By: Claude …` (or any Anthropic/AI) trailer in commit messages.
- No "Generated with Claude Code" or similar line in pull requests, issues, READMEs, release notes or code comments.
- Never commit as Claude, or add Claude to contributor lists, `AUTHORS`, `CODEOWNERS`, or package metadata.
- Commits use the repository owner's own git identity (Marco Casagrande, GitHub `marcosavi`).

## Other rules

- Never commit secrets: Wi-Fi passwords, GitHub tokens, campus logins.
- `data/` holds raw recordings: never modify or delete them.
- On the devices (Raspberry Pi 5, Jetson), ask before changing anything; the owner usually runs the commands.
