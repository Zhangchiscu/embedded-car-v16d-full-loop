# V16D Search-Navigation-Grasp-Return-Place Baseline

## Export purpose

This export preserves the currently verified full-loop version before
optimizing reacquire exit latency.

## Verified task chain

1. Initial AprilTag target is absent.
2. Robot performs SEARCH_LEFT / SEARCH_RIGHT reacquisition.
3. AprilTag ID2 is detected.
4. Robot resumes navigation toward ID2.
5. Robot enters WAIT_CONFIRM.
6. OpenMV observes the blue object.
7. ROS chassis services adjust the OpenMV v coordinate.
8. The arm adjusts u and performs grasping.
9. The arm enters carry-stow pose.
10. The 20-second grasp bridge publishes /delivery_done.
11. Robot returns to AprilTag ID0.
12. Robot state returns to IDLE.
13. release_after_return_node_v1.py triggers.
14. arm_place_after_return_auto_v1.py places the object.
15. The arm returns to empty stow pose.

## Current known limitations

- Reacquisition exit is functionally correct but currently too slow.
- OpenMV action result OK does not fully prove that the object is held.
- FAR_2D at 4.0-4.5 metres still requires further repeatability tests.
- Do not optimize reacquisition timing in this tagged baseline.

## Important version rule

Preserve this baseline before modifying reacquire settling time,
confirmation-frame count, or target-visible exit logic.
