# Assignment 3 · Vision-Based Sokoban with Pocket Bots

## Implementation

A fixed camera observes the playing field. Four marked grid intersections establish a homography from image coordinates to the floor grid. ArUco or AprilTag markers identify each Pocket Bot and its heading. Colour segmentation or markers locate the cups. A board must be consistent across successive frames, with the expected number of cups and Pocket Bots, before the planner accepts it. The live interface displays detected positions and exports the initial scene and its solution.

The solver represents each cup and Pocket Bot on a grid intersection. Each action moves one robot across one edge. A push requires a free destination one grid edge beyond the cup. Both waiting robots and cups constrain movement. Weighted A* prioritizes promising paths using distances computed by a reverse push search from each goal and a minimum-cost cup-to-goal assignment. The software replays and validates the returned actions before export or upload.

The plan associates each move with its robot ID and encodes forward, left, right and U-turn actions relative to the robot's current heading. Each Pocket Bot receives the plan and its assigned ID before movement. Firmware follows the printed black segments, crosses short gaps, and uses the line sensors to find junctions. A run identifier and step index coordinate IR handoffs between groups of moves. The camera continues observing during execution and records a stable final configuration if it sees every cup on a goal.

## Results

| Input | Result |
| --- | --- |
| Initial positions transcribed from the demonstration video | All six cups reached the goals in a software replay, with 30 robot moves and 15 pushes. The video does not show initial robot headings, so the test starts with each robot facing north. |
| Perspective test image generated from that scene | The pipeline recovered all six cups and all three robot IDs, positions and headings, then produced the same solution. |
| Alternate one-robot scene | The solution took three moves, including one push to the requested goal. |
| Cup trapped in a non-goal corner | The solver reported that the cups could not reach the targets. |
| ATmega328P firmware build | The UART-loadable firmware and the embedded one- and three-robot plans compiled and linked to Intel HEX. |

## Team integration and physical demonstration

The shared JSON interface defines the grid origin, cup and goal coordinates, robot IDs and headings. Vision or planning code from team members can exchange a scene using that interface. The Pocket Bot implementation covers the black-line pushing task. Petoi movement and manipulation are handled by the collaborating team. A configured Petoi marker can be shown by the vision system.

The stated results are from software replay and a perspective test image. Physical results require the course robots, a pusher, programmer and camera. The demonstration should document initial calibration, one empty move, one cup push, a two-robot IR handoff, and final goal confirmation from two starting layouts.
