# 0005: a stage is made again only when what it is made from changed

Date: 2026-12-11. Status: accepted.

`tdash make <drive>` (`apps/tdash/src/make.rs`) lists each stage with the
files it is made from. What those held is noted in `stages/made.json`, as a
hash: the solved motion counts per stretch, so solving one stretch anew makes
only that stretch's splats again. A step has a recipe number, to be raised
when its code makes something else of the same files; nothing does that by
itself, as most changes to the code change no result.

Stages that take minutes per minute of driving run only with `--long`, and
those that need choices or a rented GPU are only named.
