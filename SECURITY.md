# Security

Please do not report security problems in a public issue. Use **Security > Report a vulnerability** in this repository instead, and describe the steps and the possible impact.

Only the latest version receives fixes.

Things to know:

- The MCP server listens only on `127.0.0.1` and requires an access token. Anyone with the token can control the simulation from your computer.
- `ai_config.json` contains your API keys as plain text. If you share it by mistake, revoke the keys.
