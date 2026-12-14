# Saved maps

Maps of the empty arena, made with `slam.launch.py` and saved with `map_saver_cli`
(see the main README). Each map is two files:

- `arena.pgm`  the occupancy grid as an image (black = wall/obstacle, white = free, grey = unknown)
- `arena.yaml` resolution, origin and thresholds, read by the Nav2 map server
