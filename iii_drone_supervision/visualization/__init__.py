"""Live visualization over Wi-Fi and bag playback (docs/live-visualization.md).

``profiles`` is ROS-free: the ground computer's CLI loads it from the
checkout to open RViz and replay bags. ``bridge`` (the forwarding process)
and ``controller`` (the system daemon's supervision of it) run on the
runtime host.
"""
