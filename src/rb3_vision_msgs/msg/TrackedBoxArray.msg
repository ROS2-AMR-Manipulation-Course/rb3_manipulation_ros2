std_msgs/Header header                # stamp of the camera image
TrackedBox[] boxes                    # only boxes detected in this image
# Objects that are not in `boxes`; do not treat their space as empty:
BeltRegion[] cut_off                  # seen only partly (image border / end of the searched area); may reach farther out
BeltRegion[] unrecognised             # seen completely but not a single flat-topped box (touching, stacked, odd shape)
