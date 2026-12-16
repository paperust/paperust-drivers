# Contributor rules

Short rules for everyone working in this repository, people and coding agents alike.

- **English only** in code, comments, docs and commit messages.
- **Keep the docs in sync.** When behaviour, features, commands, supported devices or the public
  API change, update this repository's `README.md` and the site pages listed for it in the
  table "Keeping docs in sync" of
  [paperust-site/README.md](https://github.com/paperust/paperust-site#keeping-docs-in-sync), in
  the same change set. The first line of `README.md` after the title is the repository's
  one-line description; it must match the Repositories table of the site's architecture page
  word for word.
- **Check before you commit.** Run `nix develop -c just check` (fmt, clippy `-D warnings`,
  tests). With all repositories checked out side by side, run
  `nix develop -c just build check-sync` in `paperust-site` to compare the READMEs with the site
  (`tools/check-sync.py`).
- **Commits**: author email `mikh@paperust.com`; no AI co-author trailers
  (`Co-Authored-By` or similar) in commit messages.
- Paperust is an independent project for Xteink readers. Do not describe it as a port of another
  firmware; code derived from PapyriX is attributed in `NOTICE`.
