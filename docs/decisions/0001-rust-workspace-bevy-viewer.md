# 0001: One Rust workspace, a CLI and a Bevy viewer

Date: 2026-11-24. Status: accepted.

The user wants one language and a shared codebase. A Cargo workspace with a
`core` crate (types and the drive folder format) serves both the `tdash` CLI
and the viewer, so the format cannot drift between them.

Viewer: Bevy rather than Tauri with a web frontend. Bevy is Rust, renders
through wgpu on Metal, and has a Gaussian-splat renderer. Tauri would put a
three.js frontend (better splat tooling, faster UI work) in a second language.
Costs accepted: slow first builds, thin UI widgets, breaking releases; pin the
version.

Processing stages communicate only through the drive folder on disk, so they
can be rerun or resumed and a live source can later write into the same
format.
