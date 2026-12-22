# ROS 2 practice workspace

A colcon workspace with ROS 2 Humble exercises in C++: topics, a custom message, services and tf2 with
turtlesim.

## Packages

| Package | Nodes | What they practise |
|---|---|---|
| `test_package` | `talker`, `listener` | Publishing an `std_msgs/Int32` on `my_topic` once a second; the value comes from the first command-line argument |
| | `node_a`, `node_b` | Two nodes that each serve the custom `SquareNumber` service and call each other's every 3 and 4 seconds |
| | `turtle` | Drives turtlesim's `turtle1` around a square by alternating forward and turning commands every 2 seconds |
| `test_five_msgs` | — | The custom message `CustomData` (`int32 number`, `float64 value`, `string message`) |
| `test_five` | `custom_publisher`, `custom_subscriber` | Publishing and receiving `CustomData` on `custom_topic` once a second |
| `learning_tf2_cpp` | `turtle_tf2_broadcaster`, `fixed_frame_tf2_br`, `listener` | The tf2 tutorials: broadcasting each turtle's pose as a frame, a fixed frame, and a second turtle that follows the first |

## Build and run

```bash
source /opt/ros/humble/setup.bash
cd test_ws
colcon build
source install/setup.bash

ros2 launch test_package topic_test_launch.py      # talker publishes 34, listener prints it
ros2 launch test_package service_test_launch.py    # node_a and node_b square each other's numbers
ros2 launch learning_tf2_cpp turtle_tf2_demo.launch.py
```
