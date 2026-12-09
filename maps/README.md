# Maps

![overview](maps_overview.png)

| file | room | resolution | made | notes |
|---|---|---|---|---|
| `l_field.yaml` | L-shaped corridor (77 cm wide) | 0.025 m | 1 Dec 2026, `tools/map_from_bag.py` from bag `20261201_130035_mapping` | **all Assignment 10/11 results**; default of `demo.launch.py` and `run_fusion.sh` |
| `big_room.yaml` | large room, walls ~8.7 × 5.5 m (tables / chairs; the white fans at the bottom are rays under furniture) | 0.05 m | 26 Aug 2026 (copy of `~/map.yaml`) | made before `scan_fix_node` (LiDAR 1.8° yaw not corrected); furniture may have moved |
| `square_room_icp.yaml` | small square room ~1.7 × 1.2 m | 0.025 m | Week 8, ICP (`Perception_Week8/tools/build_map.py`) | size matches the real room, x axis = tape line |
| `square_room_hw7.yaml` | same square room | 0.05 m | Week 7, slam_toolbox | ~10 cm shorter than the real room and 2–3° rotated: prefer `square_room_icp` |

Use any of them:

```bash
ros2 launch perception_final demo.launch.py map:=$HOME/Perception_Final/maps/<name>.yaml
MAP=$HOME/Perception_Final/maps/<name>.yaml tools/run_fusion.sh   # experiment.yaml start/goal are for l_field
```

Then RViz: **2D Pose Estimate** (where the robot really is) → check the red scan lies on the map walls → **2D Goal Pose**.
A new map: `ros2 launch perception_final mapping.launch.py` + teleop, then
`ros2 run nav2_map_server map_saver_cli -f ~/Perception_Final/maps/<new_name>` (never overwrite `l_field`).
