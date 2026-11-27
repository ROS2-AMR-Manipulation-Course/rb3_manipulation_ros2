std_msgs/Header header                # stamp of the camera image
TrackedBox[] boxes                    # only boxes detected in this image
CutOffRegion[] cut_off                # incomplete objects: not in `boxes`; do not treat that space as empty
