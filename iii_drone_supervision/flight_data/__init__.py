"""Flight data: one record per flight on the runtime host (docs/flight-data.md).

Pure Python building blocks of the system daemon's flight data module; the
daemon wires them to ROS and MAVSDK:

- ``layout``: the tree (``<root>/<profile>/<UTC date>/<flight id>/``), flight
  ids, listing, crash-safe file writes.
- ``record``: ``flight.yaml`` and ``timeline.jsonl`` of one flight.
- ``cut_policy``: when a flight ends (a cut) and its timeline events.
- ``recorder``: the per-flight ``ros2 bag record`` process and the profile's
  recording manifest.
- ``node_logs``: the managed nodes' captured output into the open flight.
- ``journal``: the runtime units' journal into the open flight.
- ``retention``: whole flights, oldest first, beyond the storage limits.
- ``px4_*``: PX4 log staging (separate modules).
"""
