# Robot Telemetry & Differential-Drive Odometry Lab

An independent training extension inspired by mobile inspection robot applications. Encode synthetic wheel encoder increments, obstacle range and battery voltage into binary telemetry frames, check CRC32 and sequence continuity, and estimate planar pose by differential-drive kinematics. No original university robot code or field results are claimed here.

```mermaid
flowchart LR
  A[Synthetic encoder ticks L/R] --> P[Binary telemetry packet + CRC]
  B[Synthetic range / battery] --> P
  P --> Q[Decode + continuity checks]
  Q --> O[Differential-drive pose estimate]
  Q --> F[Status flags]
  O --> D[CSV log]
  F --> D
```

## Reproduce

```bash
python3 -m unittest -v
python3 robot.py
```

The original fictional robot has 32.5 mm wheel radius, 180 mm track and 360 ticks per revolution. Signed ticks represent wheel displacement, positive for forward. For each sample:
- Wheel displacement = ticks × wheel circumference / ticks per revolution.
- Center displacement = average of left and right displacements.
- Heading change = (right − left displacement) / track width.
- Integrate the circular arc (straight line in zero-turn limit).

Frame format: magic RT (2 bytes), big-endian uint32 sequence, signed int32 left/right tick increments, uint16 range in mm and battery in mV, CRC32 (4 bytes over the payload). This proprietary training format is not a ROS message or existing robot protocol. Sequence gaps are rejected rather than inventing missing odometry.

See `telemetry.csv`, `demo-result.json` and `evidence.txt`. The five synthetic samples include a straight trajectory, approximately 90° rotation and a near-obstacle/low-battery indication. The code reports status only; it does not drive any motors.

## Independent assignment

Compare the predicted path against a hand calculation; deliberately corrupt a frame, introduce a lost sequence and explain why incremental odometry cannot recover missing ticks without additional evidence. Estimate wheel-slip and encoder quantization effects. For a future authorized hardware extension, capture real timestamped encoders and compare estimated pose with measured pose, without assuming this model provides safe navigation.

## Limits

No Arduino, actual graduation robot, camera, acoustic inspection, ROS 2, physical encoders or obstacle sensor was tested. Motion, readings and geometry are synthetic. CRC detects accidental corruption, not malicious changes; the protocol lacks authenticated transport, serial stream resynchronization, wrapping sequences, timestamps and calibration. It assumes rigid differential-drive kinematics with no slip or sensor error. Threshold flags are not a safety controller. AI-assisted lab; independent testing is required before claiming practical robotics competence.
