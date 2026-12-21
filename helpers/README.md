# helpers

Shared chassis types and numeric helpers used by `rover_chassis`.

Wheel order is front-left, front-right, rear-left, rear-right. Speeds and steering in this package are body-frame values. Joint-axis signs are applied later, at the ROS boundary.

The helpers cover finite checks, geometry validation, peak wheel speed, symmetric clamps, slew limits, rpm conversion, and the steering-alignment scale. Unknown steering produces a zero scale so the wheels stay stopped until a measurement arrives.
