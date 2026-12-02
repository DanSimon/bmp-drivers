<!-- How bmp-drivers is versioned, what counts as a breaking change, and the steps
     from the version bump to the GitHub release. -->

# Releasing

Releases are made by hand from `master`; CI holds no crates.io token. The
crate follows [Semantic Versioning](https://semver.org/). While it is on 0.x, a
breaking change is a minor release (`0.2.0`) and a patch release breaks
nothing. Breaking covers the public API (items, signatures, trait bounds,
behavior the docs promise), the Cargo feature names and defaults, and raising
the minimum supported Rust version.

1. **Bump** `version` in `Cargo.toml`.
2. **Changelog**: rename `## [Unreleased]` in `CHANGELOG.md` to
   `## [X.Y.Z] - YYYY-MM-DD`, add an empty `## [Unreleased]` above it, and
   update the link references at the bottom (`[Unreleased]` compares
   `vX.Y.Z...HEAD`; `[X.Y.Z]` points at the tag, or compares it with the
   previous one).
3. **Checks**: everything CI runs passes on the release commit, including
   `cargo publish --dry-run`.
4. **Hardware**: run the hardware tests ([hwtests/README.md](../hwtests/README.md))
   on the release commit, on every board available, and update the README's
   hardware status if what ran changed.
5. **Release PR**: open a pull request with the bump and the changelog, and
   squash-merge it once CI is green.
6. **Publish** from a clean checkout of the merge commit: `cargo publish`.
7. **Tag** the merge commit once the publish succeeds, so a failed publish
   leaves no tag: `git tag -a vX.Y.Z -m "bmp-drivers X.Y.Z"`, then
   `git push origin vX.Y.Z` (by name, never `--tags`). A pushed tag is never
   moved or deleted; a bad release is superseded by a new version.
8. **GitHub release** for the tag, with that version's changelog section as
   its notes and no attached files.
9. **Check** the result: the crates.io page, the docs.rs build (the feature
   badges on `async` and `defmt` items included), and a fresh project that
   depends on the new version and builds.
