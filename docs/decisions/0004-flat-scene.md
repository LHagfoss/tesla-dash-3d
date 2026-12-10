# 0004: the scene is flat; what is measured is brought down to the road

Date: 2026-12-10. Status: accepted.

The road under the car is height zero everywhere: the drawn road, lanes and
cars lie there, and the photo road and the splats, which are measured on a
real road that climbs and leans, are brought down to it (`tdash_calib::road`,
the solved height and lean of the car, smoothed over some metres).

The other way, a scene with the hills in it, needs the height everywhere the
viewer draws something, joins between stretches solved apart (they differ by
up to 3 m) and knowledge of the road's height where the car has not been.
Seen from behind the car a hill is hardly visible; a road drawn at the wrong
height is.
