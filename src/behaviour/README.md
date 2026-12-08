# behaviour

Robot behaviour package. Decides how the robot reacts to data received from the perception package.

```mermaid
flowchart LR
    subgraph FaceTrackNode["FaceTrackNode"]
        direction TB
        SEL["Face Selector\n(largest face)"]
        CALC["Angle Calculator\n(pixel->radian error)"]
        DECIDE["Decision\n(error > threshold?)"]
        SEL --> CALC --> DECIDE
    end

    subgraph HeadMovementNode["HeadMovementNode"]
        direction TB
        ARB["Arbitrator\n(priority-based)"]
        KIN["Kinematics\n(angle -> servo target)"]
        LIM["Joint Limits\n(clamp to safe range)"]
        GEST["Gesture Engine\n(nod/shake)"]
        ARB --> KIN --> LIM
    end

    subgraph Input["Input"]
        FACES["/faces\nface_tracker_msgs/Faces"]
        GCMD["/head_gesture_command\nstd_msgs/String"]
        HSTATE["/head_controller/controller_state"]
        ESTATE["/eyes_controller/controller_state"]
    end

    subgraph Output["Output"]
        GOAL["/head_move_goal\ninterface/HeadMovementGoal"]
        HACT["/head_controller/follow_joint_trajectory"]
        EACT["/eyes_controller/follow_joint_trajectory"]
    end

    FACES --> FaceTrackNode
    FaceTrackNode --> GOAL
    GOAL --> HeadMovementNode
    GCMD --> HeadMovementNode
    HSTATE --> HeadMovementNode
    ESTATE --> HeadMovementNode
    HeadMovementNode --> HACT
    HeadMovementNode --> EACT
```

## FaceTrackNode

Converts detected face positions into movement commands.

**Subscribes to:**
- `/faces` (`face_tracker_msgs/Faces`) – detected faces

**Publishes on:**
- `/head_move_goal` (`interface/HeadMovementGoal`) – movement command for head/eyes

**Operation:**
1. Selects the largest face to track
2. Calculates the signed angular error `center - image_middle` between face and image center
3. Proportional control: each command is `error * centering_gain` (the fraction of the
   remaining error the next movement should consume), so the error shrinks by
   `(1 - centering_gain)` per step and the loop converges without overshoot
4. If horizontal error > `head_movement_threshold`: the head turns toward the face
5. Otherwise the horizontal error is centered by the eyes; vertical error is always
   centered by the eyes
6. If both horizontal and vertical errors are within `centering_tolerance`: the face
   counts as centered and no command is sent (the head and eyes rest)

The commanded angles are camera angles; HeadMovementNode converts them to joint
deltas with its camera-to-servo coefficients, and every effector rotates the camera
*toward* the face. All three (error sign, coefficients, physical camera movement)
must keep consistent signs for the loop to converge — `tests/test_face_track.py`
pins this down with a closed-loop hardware simulation.

### ROS2 Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `camera_diagonal_fov` | double | 1.19555 | Camera diagonal FOV (rad) |
| `camera_resolution_x` | int | 1280 | Camera width (px) |
| `camera_resolution_y` | int | 960 | Camera height (px) |
| `coeff_head_pan` | double | -1.04387 | Camera-to-head_pan servo coefficient |
| `priority_face_track` | int | 2 | Face tracking priority |
| `tracking_goal_min_interval` | double | 0.1 | Minimum interval between movement commands (s) |
| `head_movement_threshold` | double | 0.15 | Angular threshold for head movement (rad) |
| `centering_tolerance` | double | 0.03 | Within this angular error the face counts as centered (rad) |
| `centering_gain` | double | 0.5 | Proportional gain for face-centering movements |

## HeadMovementNode

Receives movement commands and controls the robot's head and eyes via `FollowJointTrajectory` actions.

**Subscribes to:**
- `/head_move_goal` (`interface/HeadMovementGoal`) – movement commands
- `/head_gesture_command` (`std_msgs/String`) – gesture commands (`nod`, `shake`)
- `/head_controller/controller_state` – head joint state
- `/eyes_controller/controller_state` – eye joint state
- `/faces` (`face_tracker_msgs/Faces`) – used only to know when faces were last detected (idle suppression)

**Action clients:**
- `/head_controller/follow_joint_trajectory`
- `/eyes_controller/follow_joint_trajectory`

**Publishes on (i2Head mode):**
- `/i2head/joint_commands` (`trajectory_msgs/JointTrajectory`) – servo targets in degrees for `i2head_bridge_node` when `i2head_enabled` is `true`

**Priority-based arbitration:**
- 3 = GESTURE (highest priority)
- 2 = FACE_TRACK (face tracking)
- 1 = IDLE (lowest priority)

**Operation:**
1. Converts angular error to absolute joint targets
2. Applies joint limits
3. Sends trajectory to the appropriate controller
4. Supports gestures: shake and nod
5. Idle movement: when no faces have been detected for `idle_face_timeout` seconds,
   a timer generates random low-priority head pan and eye movements (similar to the
   old `face_tracker_movement` idle behaviour). Movement time scales with the pan
   travel distance and the next movement happens after the move plus a random delay.
   Eyes are biased to look in the direction of the head movement.

### ROS2 Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `priority_idle` | int | 1 | Idle priority |
| `priority_face_track` | int | 2 | Track priority |
| `priority_gesture` | int | 3 | Gesture priority |
| `coeff_head_pan` | double | -1.04387 | Head pan coefficient |
| `coeff_head_pitch` | double | -2.67659 | Head pitch coefficient |
| `coeff_eye_horizontal` | double | -2.67659 | Eye horizontal coefficient |
| `coeff_eye_vertical` | double | 4.01489 | Eye vertical coefficient |
| `head_pan_min_rad` | double | -0.7 | Head pan minimum (rad) |
| `head_pan_max_rad` | double | 0.7 | Head pan maximum (rad) |
| `head_pitch_min_rad` | double | -0.3 | Head pitch minimum (rad) |
| `head_pitch_max_rad` | double | 0.3 | Head pitch maximum (rad) |
| `eye_h_min_rad` | double | -0.2 | Eye horizontal minimum (rad) |
| `eye_h_max_rad` | double | 0.2 | Eye horizontal maximum (rad) |
| `eye_v_min_rad` | double | -0.15 | Eye vertical minimum (rad) |
| `eye_v_max_rad` | double | 0.15 | Eye vertical maximum (rad) |
| `head_joint_names` | string[] | [head_pan_joint, head_pitch_joint] | Head joint names |
| `eye_joint_names` | string[] | [eye_horizontal_joint, eye_vertical_joint] | Eye joint names |
| `default_trajectory_duration` | double | 0.3 | Default trajectory duration (s) |
| `enable_idle_movement` | bool | true | Enable random idle movements |
| `idle_check_interval` | double | 5.0 | Initial idle timer period (s) |
| `idle_face_timeout` | double | 2.0 | Time without detected faces before idling starts (s) |
| `idle_full_pan_movement_time` | double | 4.0 | Time for a full-range pan movement (s) |
| `idle_min_movement_time` | double | 0.75 | Minimum duration of an idle movement (s) |
| `idle_delay_min` | double | 0.5 | Minimum random delay between idle movements (s) |
| `idle_delay_max` | double | 1.5 | Maximum random delay between idle movements (s) |

## idle

(Planned) Idle-time behaviour beyond the random head/eye movements already implemented
in HeadMovementNode.

## Notes

- Gestures are blocking (time.sleep) – not ideal but functional
- The idle subpackage is reserved for future random movement
