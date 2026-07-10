# Position Ramp Design

## Goal

Smooth large position commands while preserving the existing position PID behavior.

## Design

`target_position` remains the final position set by the `pos` command. A new internal position target moves toward it along the shortest angular path at 180 degrees per second. Its step is calculated from elapsed `HAL_GetTick()` time because the main loop has no fixed 1 ms period. The existing `positionControl()` receives the internal target.

The internal target is initialized from the current AS5600 position when position mode is first selected, preventing a stale target from causing an unexpected move. `status` reports the final target, internal target, and measured position.

## Constraints

- Use the existing 1 ms main-loop timing.
- Preserve current PID gains and limits.
- Keep the public serial command `pos <0..360>` unchanged.
- Wrap all position angles to the 0 to 360 degree range and choose the shortest route across 0/360 degrees.
