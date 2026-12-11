# 0006: we train our own picture model

Date: 2026-12-11. Status: accepted. Supersedes 0002 where it says "no
training".

The polished drive still looks like a 3D world, not like the street: Difix
was trained on other people's scenes, never saw our stand-in cars, and is far
too slow to run while watching. The footage itself says what everything
should look like. So: draw the scene from where each of the car's own cameras
stood (`tdash pairs`, `tdash-viewer --eyes`), and teach a model to turn that
drawing into the photograph that camera took.

Two steps, on a rented GPU: first Difix is taught by the pairs (slow, good);
then a small network, quick enough for the Mac, is taught to do what the
slow one does. Trained on the drive it will show: the street being the one
it has seen is the point, not a fault. One stretch of 30 s is kept back to
tell whether it learned or memorised.

What it costs: some hours of GPU once, and again (fewer) for other drives.
What made from Difix stays under its licence: research only.
