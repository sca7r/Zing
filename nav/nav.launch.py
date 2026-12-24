"""SLAM or localisation (RTAB-Map) + navigation (Nav2) + the simulated robot.

ros2 launch nav/nav.launch.py mode:=map                    build a new map in db:=/tmp/zing.db
ros2 launch nav/nav.launch.py mode:=localize               keep that map fixed and find yourself in it, from an unknown start
add arm:=overhead to carry a 1 kg box, ming:=true to put Ming in the same world (nav/mission.py), rviz:=true to watch, sim:=false on the real robot, sim:=elsewhere if the simulator is started separately (../mingle/demo)
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def nodes(ctx):
    arg = lambda n: LaunchConfiguration(n).perform(ctx)
    new = arg("mode") == "map"
    t = {"use_sim_time": arg("sim") != "false"}
    out = []
    if arg("sim") == "true":
        out.append(
            ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(HERE, "sim_node.py"),
                    "--ros-args",
                    "-p",
                    f"arm:={arg('arm')}",
                    "-p",
                    f"mode:={arg('mode')}",
                    "-p",
                    f"ming:={arg('ming')}",
                ],
                additional_env={"MUJOCO_GL": "egl", "OMP_NUM_THREADS": "1"},
                output="screen",
            )
        )
    out.append(
        Node(
            package="rtabmap_slam",
            executable="rtabmap",
            output="screen",
            arguments=(["-d"] if new else []) + ["--ros-args", "--log-level", "warn"],
            parameters=[
                t,
                {
                    "database_path": arg("db"),
                    "frame_id": "base_link",
                    "odom_frame_id": "",
                    "subscribe_depth": True,
                    "subscribe_scan_cloud": True,
                    "approx_sync": True,
                    "approx_sync_max_interval": 0.08,
                    "sync_queue_size": 30,
                    "topic_queue_size": 10,
                    "wait_for_transform": 0.3,
                    "Mem/IncrementalMemory": str(new).lower(),
                    "Mem/InitWMWithAllNodes": str(not new).lower(),
                    "RGBD/StartAtOrigin": "false",
                    "Reg/Force3DoF": "true",
                    "Reg/Strategy": "1",
                    "Vis/MinInliers": "15",
                    "RGBD/NeighborLinkRefining": "false",
                    "RGBD/ProximityBySpace": "true",
                    "RGBD/LinearUpdate": "0.2",
                    "RGBD/AngularUpdate": "0.2",  # camera recognises the place, lidar measures where in it. 15 matching points instead of 20: 26 refused matches had 15 to 19 and all were right; check_nav.py asks for 3 recognitions
                    **(
                        {"Rtabmap/LoopThr": "1.1", "RGBD/AggressiveLoopThr": "1.1"} if new else {}
                    ),  # off while mapping: the camera recognising a place ANYWHERE. One aisle end that looked like another, 5.7 m away, bent the whole map. Old places near the filter's position still count (next line), so an error can't be larger than 0.5 m. On a finished map the camera may search everywhere: wake.py checks it
                    "RGBD/ProximityMaxGraphDepth": "0",
                    "Icp/MaxTranslation": "0.5",  # the lidar may recognise any place on the map and pull the position 0.5 m. The defaults (last 50 places, 0.2 m) gave up once it was 20 cm off: map error 20 cm instead of 6. 0.4 to 0.8 do the same, 1.0 mixes up look-alike aisles
                    "Icp/VoxelSize": "0.1",
                    "Icp/PointToPlane": "true",
                    "Icp/PointToPlaneK": "15",
                    "Icp/MaxCorrespondenceDistance": "0.4",
                    "Icp/CorrespondenceRatio": "0.2",
                    "Grid/Sensor": "0",
                    "Grid/3D": "false",
                    "Grid/RayTracing": "true",
                    "Grid/NormalsSegmentation": "false",
                    "Grid/MaxGroundHeight": "0.12",
                    "Grid/MaxObstacleHeight": "1.2",
                    "Grid/RangeMax": "6",
                },
            ],
            remappings=[
                ("rgb/image", "/camera/rgb"),
                ("depth/image", "/camera/depth"),
                ("rgb/camera_info", "/camera/info"),
                ("scan_cloud", "/lidar"),
                ("odom", "/odom"),
            ],
        )
    )
    out.append(
        ExecuteProcess(
            cmd=["python3", os.path.join(HERE, "ego.py")] + [arg("db")] * new,
            additional_env={"OMP_NUM_THREADS": "1"},
            output="screen",
        )
    )  # already matches each scan with all earlier ones nearby; RTAB-Map refining it again with only the one before would add the drift back
    out.append(
        ExecuteProcess(
            cmd=[
                "python3",
                os.path.join(HERE, "steps.py"),
                arg("mode"),
                "--ros-args",
                "-p",
                f"use_sim_time:={str(t['use_sim_time']).lower()}",
            ],
            additional_env={"OMP_NUM_THREADS": "1"},
            output="screen",
        )
    )
    if not new:
        out.append(
            ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(HERE, "wake.py"),
                    arg("db"),
                    "--ros-args",
                    "-p",
                    f"use_sim_time:={str(t['use_sim_time']).lower()}",
                ],
                additional_env={"OMP_NUM_THREADS": "1"},
                output="screen",
            )
        )
    names = {
        "controller_server": "nav2_controller",
        "planner_server": "nav2_planner",
        "behavior_server": "nav2_behaviors",
        "bt_navigator": "nav2_bt_navigator",
    }
    out += [
        Node(
            package=p,
            executable=n,
            output="screen",
            parameters=[os.path.join(HERE, "nav2.yaml"), t],
            arguments=["--ros-args", "--log-level", "warn"],
        )
        for n, p in names.items()
    ]
    out.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[
                t,
                {"autostart": True, "node_names": list(names), "bond_timeout": 60.0 if t["use_sim_time"] else 10.0},
            ],
        )
    )
    if arg("rviz") == "true":
        out.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", "/opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz"],
                parameters=[t],
            )
        )
    return out


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(n, default_value=v)
            for n, v in (
                ("mode", "map"),
                ("arm", "stowed"),
                ("ming", "false"),
                ("db", "/tmp/zing.db"),
                ("rviz", "false"),
                ("sim", "true"),
            )
        ]
        + [
            SetEnvironmentVariable(
                "FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"
            ),  # not the default shared memory: in one drive all messages to RTAB-Map stopped at once, and with them the position
            OpaqueFunction(function=nodes),
        ]
    )
