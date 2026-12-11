# gripper-wrapper

> **Deprecated.** The Gripper API now has a normalized position of its own: [`SetPercentOpen`, `GetPercentOpen` and `GetProperties`](https://docs.viam.com/reference/apis/components/gripper/) (0 = closed, 1 = open). Call them on the gripper itself instead of wrapping it. `viam:ufactory:gripper` gains them in [viam-modules/viam-ufactory-xarm#150](https://github.com/viam-modules/viam-ufactory-xarm/pull/150).
>
> This module keeps working: it passes the three API methods through to the wrapped gripper, and its `get` and `set` DoCommands log a deprecation warning the first time each is used. Data recorded through `get` is on the reverse scale (0 = open); convert it with `1 - position`.

A Gripper proxy for a uFactory gripper (`viam:ufactory:gripper`) that puts its position on the 0–1 scale, with 0 = open, that [`viam-labs:vla:controller`](https://app.viam.com/module/viam-labs/vla) uses for a `do_command` gripper. Its DoCommand `set` also returns at once, which a 10 Hz control loop needs.

The uFactory driver reports `{"pos": 0–840}` (840 = fully open). Its `{"set": n}` waits until the jaws reach the goal, stop moving for 1 s, or 10 s pass. Use this module to record demonstrations and run VLA policies, so that the training data and the controller see the same gripper values.

## Model devrel:gripper-wrapper:gripper

### Configuration

```json
{
  "name": "gripper-wrapper",
  "api": "rdk:component:gripper",
  "model": "devrel:gripper-wrapper:gripper",
  "attributes": { "gripper": "gripper" }
}
```

| Attribute | Type | Required | Default | Description |
|---|---|---|---|---|
| `gripper` | string | yes | | Name of the `viam:ufactory:gripper` to wrap. |
| `full_open` | number | no | `840` | Raw position when fully open. Set it to what the raw gripper's `{"get": true}` reports when open, if yours differs. |
| `deadband_steps` | number | no | `10` | Skip a `set` closer than this (in raw steps) to the last one sent. |

### DoCommand

| Command | Response | Behavior |
|---|---|---|
| `{"get": true}` | `{"position": 0..1}` | `1 - pos/full_open`, clamped; 0 = open, 1 = closed. |
| `{"set": v}` with v in 0..1 | `{}` | Returns immediately. The gripper moves to `full_open·(1 − v)` in the background; while a move runs, newer commands replace older ones and only the newest is sent. A failed move is retried on the next `set`. |
| anything else | the raw gripper's response | Forwarded unchanged, e.g. `set_gripper_speed`, `grab_with_torque`. |

`get` and `set` are deprecated in favour of the Gripper API's `GetPercentOpen` and `SetPercentOpen` (below). They still work as described, and log a warning the first time each is used. Note that the API's scale is the reverse of theirs: 0 = closed, 1 = open.

### Gripper API

`Open`, `Grab`, `Stop`, `IsMoving`, `IsHoldingSomething`, `GetCurrentInputs`, `GoToInputs`, `GetKinematics`, `GetGeometries`, `SetPercentOpen`, `GetPercentOpen` and `GetProperties` are forwarded to the wrapped gripper. `Open`, `Grab`, `Stop`, `GoToInputs` and `SetPercentOpen` first drop any queued DoCommand `set`.

`SetPercentOpen`, `GetPercentOpen` and `GetProperties` need a wrapped gripper that implements them; `viam:ufactory:gripper` gains them in [viam-modules/viam-ufactory-xarm#150](https://github.com/viam-modules/viam-ufactory-xarm/pull/150), not yet released. Until then they return the wrapped gripper's error.

### With viam-labs:vla:controller

```json
"gripper": { "type": "do_command", "name": "gripper-wrapper", "open_value": 0, "closed_value": 1 }
```

To record demonstrations, capture `gripper-wrapper` with method `DoCommand` and input `{"get": true}`, and train with the gripper key `position`.

### Requirements

Linux with Python 3.10+. On first start the module creates a virtual environment. On Debian or Ubuntu it installs `python3-venv` with apt if it's missing; viam-server normally runs as root, which this needs.
