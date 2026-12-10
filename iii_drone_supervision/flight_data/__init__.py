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
- ``parameters``: the configuration server's active set and updates into
  ``parameters/``.
- ``software``: the deployment stamp (or the workspace's git) for flight.yaml.
- ``missions``: each mission's catalog content into ``missions/<id>/``.
- ``resources``: the runtime host's resources at 1 Hz into ``resources.jsonl``.
- ``runtime_events``: the Runtime API's events and operator commands.
- ``definitions``: every recorded type's message definition beside the bags.
- ``px4_*``: PX4 log staging (separate modules).
"""
