# QBi Behavior Package

High-level autonomous behaviors: search for humans, follow detected targets, and interactive responses.

## Behaviors

### `looking_for_person.py`
**Search/scan behavior**: Robot scans head side-to-side, waiting for vision to detect a human.

**Triggers**:
- On startup (default behavior)
- After losing target (> 30 frames without detection)

**Output**:
- Publishes to `/qbi/joint_commands` (12-DOF poses)
- Generates slow turning motion while partially standing for visibility

**Transition**:
- When vision detects person (confidence > 0.3), switches to following behavior

### `following_person.py`
**Follow behavior**: Robot moves toward detected human using vision bearing and closeness.

**Inputs**:
- `/qbi/vision/target` (Vector3Stamped):
  - `x`: bearing angle (radians, 0 = center, + = right)
  - `y`: closeness (0–1, 1 = very close)
  - `z`: confidence (0–1)

**Outputs**:
- `/qbi/joint_commands` (12-DOF poses)
- Stride proportional to distance
- Turn proportional to bearing offset

**Parameters**:
- `max_stride`: 50 degrees (IK input)
- `max_turn`: 40 degrees
- `target_distance`: 0.6 (closeness threshold for stopping)
- `lost_threshold`: 30 frames

## ROS2 Integration

### Run Both Behaviors Together

```bash
# Terminal 1: Vision pipeline
ros2 run qbi_vision vision_node

# Terminal 2: Hardware driver
ros2 run qbi_hardware hardware_node

# Terminal 3: Behavior orchestrator (looking_for_person starts)
ros2 run qbi_behavior looking_for_person
```

### Run Individual Behaviors

```bash
# Search for person
ros2 run qbi_behavior looking_for_person

# Follow detected person
ros2 run qbi_behavior following_person
```

## Control Flow

```
looking_for_person (scanning)
  ↓
  [Vision detects confidence > 0.3]
  ↓
following_person (moving toward target)
  ↓
  [Lost for 30 frames]
  ↓
looking_for_person (scanning resumes)
```

## Architecture

Both behaviors:
1. Subscribe to `/qbi/vision/target` (from vision_node)
2. Subscribe to `/qbi/estop` for emergency stop
3. Publish to `/qbi/joint_commands` at 50 Hz
4. Use IK solver-compatible joint angles (degrees)

## Emergency Stop

If `/qbi/estop` receives `True`, both behaviors immediately publish neutral (all zeros) pose and wait.

## Known Limitations

1. **Single-target only**: Always follows largest/closest person
2. **Behavior switching manual**: Use separate ROS2 node or monitor to switch behaviors
3. **No obstacle avoidance**: Will walk into walls
4. **No person memory**: Loses track immediately if out of frame for >30 frames

## Future Enhancements

- [ ] Autonomous behavior switching (monitor vision → orchestrator)
- [ ] Interaction states (sit, play, shake hand)
- [ ] Obstacle detection + local planning
- [ ] Multi-person tracking (follow vs. ignore)
- [ ] Barking/audio response on detection
