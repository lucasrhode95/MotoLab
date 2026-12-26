# AGENTS.md

## No legacy code

Motor Lab is a personal project. Losing saved work when the model changes is
accepted. Carrying legacy code is not.

- Do not add compatibility shims, migrations, deprecated aliases or fallbacks
  for data saved by an older version. An example of what not to write:
  `value ?? oldDefault` "for runs saved before the field existed".
- When a field, endpoint or format changes, replace it everywhere and delete the
  old one. Never keep both.
- Old saved projects and runs may stop loading after a change.
- A default for a field that is genuinely optional in the model is fine. A
  default that exists only to read old files is legacy.
