# eurobot_arena

## Purpose

Owns reusable Eurobot 2027 arena assets, geometry configuration, and
field-object placement data.

## Directory structure

- `assets/`: original field artwork and other reusable assets.
- `config/`: arena dimensions and object configuration.
- `models/`: reusable arena-object models, to be added when validated.

## Conventions

- Use metres for physical dimensions.
- Use radians for angles.
- Keep object placement data separate from model geometry.
- Keep visual artwork separate from collision geometry.
- Document the arena coordinate frame before adding object positions.

## Current status

- Official SVG copied to `assets/table.svg`.
- Arena dimensions recorded from the SVG.
- Border geometry, coordinate convention, ArUco dictionary, and marker
  size still require verification against the official rules.

## Simulated gripper attachments

The installed Gazebo Sim 6.17 DetachableJoint plugin does not support the
`initial_attach` SDF option and starts each configured joint attached. The
dummy robot has 30 such joints, so the spawn launch must detach them through
their existing topics and verify each `detached` state before the robot is
driven. Do not remove the startup detachment step unless the runtime plugin
behavior is revalidated.
