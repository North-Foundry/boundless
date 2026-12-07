# Commits

Use Conventional Commits for every commit:

```text
<type>(<optional-scope>): <description>
```

Use a fitting type such as `feat`, `fix`, `docs`, `refactor`, `test`, `build`, `ci`, `style`, or `chore`. Add a short lowercase scope when useful. Write the description in imperative mood, starting with a lowercase letter or digit, without a trailing period. Keep the first line at or below 72 characters. For breaking changes, use `!` and explain the impact in a `BREAKING CHANGE:` footer.

Keep commits focused and development incremental. Complete and verify a milestone before moving to the next, and update the applicable documentation as behavior changes. For example:

```text
chore: initialize boundless workspace and agent documentation
feat(math): add multidimensional vector operations
feat(core): add configurable axis spaces
docs: describe deterministic simulation
```
