# Lab 9 — From your CBS plan to the real robots

**COMP0182 · Real-World Multi-Agent Systems · ROS 2 Humble · TurtleBot3 Burger**

Your CBS planner works on paper. Can your robots follow it in the arena?

In Lab 8 you built a CBS planner and produced a coordinated schedule. Today you make the robots follow that schedule, first in simulation and then on the physical robots in the arena. This is the core of Coursework Challenge 2.

Today is also the first time most groups will run anything on the physical robots. By the end of the lab, **every group should have moved a real robot in the arena at least once.** After today the arena is open for booking until the challenge show on **Thu 17 Dec**.

## How today works

The lab is a sequence of milestones. A demonstrator checks each one with you and asks one short question. Move on only after the check.

```mermaid
flowchart LR
    M0["M0: CBS plan ready"] --> M1["M1: SIM execution"]
    M1 --> M2["M2: Delayed robot"]
    M2 --> M3["M3: REAL arena slot"]
    M3 --> M4["M4: Book the arena"]
```

| Milestone | What you show | Example check question |
|---|---|---|
| M0 | Lab 8 Tasks 2A–E pass and `results/schedule.json` is generated | Where in your schedule do the robots conflict, and how did CBS resolve it? |
| M1 | Both robots follow your schedule in Gazebo, including the waits | Where is the wait in your plan, and how did your robot wait? |
| M2 | One robot is delayed and the other one waits safely | How does a robot know that the other one has cleared the passage? |
| M3 | Short one-robot check, then the challenge you are ready for, on the physical robots | What was different between SIM and REAL? |
| M4 | Your arena slots for the open week are booked | |

**The arena is shared.** Groups use it in turn, at most 15 minutes each. Your demonstrator keeps the rotation list. Work on M1 and M2 in simulation while you wait for your slot.

## Before you start

Continue in your **Lab 8 folder**. You do not need a new repository or workspace. Use the same `.env`, simulation domain and settings as in Lab 8.

```bash
pwd
ls Makefile .env config/endpoints.yaml results/schedule.json
```

## M0 — Your CBS plan

If you have not finished Lab 8 Tasks 2A–E, do that first. Run the tests and generate your schedule with `make plan`. Show your demonstrator the passing tests and the final replay.

## M1 — Execute your plan in simulation

Follow **Lab 8, Optional extension, Section A** (Steps 1 to 3): read your schedule, place both robots at their planned starts, start the simulation, localisation, navigation and RViz, and develop your own execution strategy.

Points to think about before you write code:

- A planning step is not a fixed number of seconds. How will you decide that a robot has finished step *k*?
- Repeated cells in the schedule are **waits**. The supplied path builder removes repeated waypoints, and sending a whole path to Nav2 does **not** keep the waits.
- A robot still occupies its goal cell after it arrives.

Start with the simplest version that keeps the plan, for example: no robot starts step *k + 1* until every robot has finished step *k*. Improve it later.

## M2 — What if one robot is delayed?

Follow **Lab 8, Optional extension, Section B**. Delay one robot in simulation and check that the other one waits instead of entering the shared passage.

Keep the robots stopped if feedback is missing or out of date, navigation fails or clearance cannot be kept.

Record your results:

| Scenario | Both goals reached? | Clearance kept? | Completion time (s) | How did the robots coordinate? |
|---|---|---|---|---|
| SIM, normal | | | | |
| SIM, one robot delayed | | | | |

## M3 — Your arena slot (physical robots)

Before you move a robot, your demonstrator confirms the **allocated robots, physical map, start and goal positions, ROS domain, permitted area and stop procedure**, as in Lab 7. Use the physical settings they give you, not the SIM map or SIM schedule. Move only with their permission. If anything behaves unexpectedly, use the stop procedure and tell them.

Use your slot in this order:

1. **One-robot check (every group, a few minutes).** Localise at **A1**, drive to **B1**, read the marker. This confirms that localisation, navigation and the camera work on your robot.
2. **Then the challenge you are ready for.** Use the rest of your slot for either:
   - **Challenge 1:** more single-robot runs from A1 or A2 to the marker positions, or
   - **Challenge 2:** the two-robot diagonal swap. Robot 1 goes from **S1** to **S2**, robot 2 from **S2** to **S1**. Plan with these physical positions, then run your execution strategy at low speed. Coordinated waiting is the core demonstration; continuous coordinated movement is an extension, as in Lab 8. Your demonstrator may stop the run at any time.

**Physical reference poses.** Recorded with AMCL on the reference arena map [`8/maps/physical_arena.yaml`](../8/maps/physical_arena.yaml) (with `physical_arena.pgm`, 0.05 m per pixel, made with robot 111), as [x, y, yaw] in metres and radians:

| Pose | Place in the arena | x | y | yaw |
|---|---|---|---|---|
| A1 (start) | bottom right | 0.236 | -0.035 | 2.907 |
| A2 (start) | bottom left | -1.598 | 0.296 | -0.231 |
| B1 (marker) | top left | -1.124 | 2.017 | 3.050 |
| B2 (marker) | top middle | -0.507 | 1.598 | 1.397 |
| B3 (marker) | top right | 0.137 | 1.591 | -0.066 |
| S1 (swap) | bottom right (same as A1) | 0.236 | -0.035 | 2.907 |
| S2 (swap) | top left | -1.351 | 1.972 | -0.105 |

To use this map, add `MAP=maps/physical_arena.yaml` when you launch localisation in Lab 8's folder; keep the `.yaml` and `.pgm` files together. These coordinates are valid only on this map. You can still build your own map with Lab 8's mapping, teleop and save-map commands, but then you must record your own poses. Small differences from these values are normal. Your demonstrator confirms the map and the poses before your run.

Physical robots need the physical map, starts and goals, not the SIM ones. Use Lab 8's [`scripts/ros_planning_inputs.py`](../8/scripts/ros_planning_inputs.py) and [`scripts/plan_native.py`](../8/scripts/plan_native.py) as references for planning in the physical map frame.

Record what happened, including failed runs:

| Run | Robots | Goals reached? | Clearance kept? | Completion time (s) | What went wrong, if anything |
|---|---|---|---|---|---|
| REAL, one robot A1 to B1 | 1 | | | | |
| REAL, Challenge 1 or swap S1/S2 | 1 or 2 | | | | |

Note at least one difference between SIM and REAL, for example localisation drift, timing or a robot that was slower than planned.

## M4 — Book the arena

Before you leave, agree your arena slots for the open week (10–17 Dec) with the lab technician. Plan at least two slots: one to fix problems and one to record your final runs and videos.

## For your report

Keep your result tables, videos and notes from today: they are evidence for Challenge 2. The [report guide](../REPORT_GUIDE.md) explains what to include. Compare your versions using **completion time, minimum separation and success rate**, and explain why your approach is better.

## Take your solution further

Ideas from Lab 8 that you can try during the open week: adaptive coordination with live feedback, replanning when a robot is stuck, more robots in simulation, or using the camera and LiDAR. Be creative, but show the improvement with measurements.
