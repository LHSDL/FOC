# Position Ramp Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a 180 degrees/second shortest-path position target ramp before the existing position PID.

**Architecture:** The `pos` command writes the final target. `main.c` advances a private ramped target according to elapsed `HAL_GetTick()` time, normalizes it to 0 to 360 degrees, and passes it to `positionControl()`. The PID code remains unchanged.

**Tech Stack:** STM32 HAL, C, existing AS5600 feedback loop.

## Global Constraints

- Keep the serial command `pos <angle>` unchanged.
- Preserve current PID gains, limits, and alignment behavior.
- Ramp at exactly 180.0 degrees per second using elapsed `HAL_GetTick()` time.

---

### Task 1: Add and verify the position ramp helper

**Files:**
- Modify: `Core/Inc/foc.h`
- Modify: `Core/Src/foc.c`
- Test: manual serial tests on the target board

**Interfaces:**
- Produces: `float positionRamp(float current_target_deg, float final_target_deg, float dt_s)`.
- Consumes: `POSITION_RAMP_SPEED`.

- [ ] **Step 1: Define the required behavior before implementation**

The helper must satisfy these manual cases:

```text
positionRamp(10.0, 20.0, 0.001)  -> 10.18
positionRamp(20.0, 10.0, 0.001)  -> 19.82
positionRamp(359.9, 0.1, 0.001)  -> wraps through 0 degrees
positionRamp(0.1, 359.9, 0.001)  -> wraps through 0 degrees in reverse
```

- [ ] **Step 2: Add configuration and helper declaration**

```c
#define POSITION_RAMP_SPEED       180.0f

float positionRamp(float current_target_deg, float final_target_deg, float dt_s);
```

- [ ] **Step 3: Implement the helper in `Core/Src/foc.c`**

Use `final_target_deg - current_target_deg`, wrap the error to `[-180, 180]`, limit the step to `POSITION_RAMP_SPEED * dt_s`, and normalize the returned target to `[0, 360)`.

- [ ] **Step 4: Build and confirm no warnings or errors**

Run the normal STM32CubeIDE or Keil build. Expected: the project builds without new errors or warnings.

### Task 2: Integrate the ramp with the position command and status output

**Files:**
- Modify: `Core/Src/main.c`
- Test: manual serial tests on the target board

**Interfaces:**
- Consumes: `positionRamp()` from Task 1.
- Produces: smooth `pos` motion and a status line with final and ramped target values.

- [ ] **Step 1: Define the board-level expected behavior**

```text
start
align
pos 180
```

The motor starts smoothly and reaches the requested angle in roughly one second for a 180-degree shortest-path move. It must not make the former instantaneous high-torque jump.

- [ ] **Step 2: Add a private ramped target in `main.c`**

Initialize it from `current_position` when a `pos` command switches into position mode. This avoids moving toward a target left over from a previous mode.

- [ ] **Step 3: Advance the ramp before calling the PID**

```c
ramped_position = positionRamp(ramped_position, target_position);
positionControl(ramped_position);
```

- [ ] **Step 4: Extend position-mode `status`**

Report the final target, the ramped target, the measured position, error against the ramped target, and the computed P-only Uq estimate.

- [ ] **Step 5: Build and run manual verification**

Run:

```text
start
align
pos 10
pos 350
pos 180
status
stop
```

Expected: short-path movement at 180 degrees/second, smooth startup for larger moves, and no motion after `stop`.
