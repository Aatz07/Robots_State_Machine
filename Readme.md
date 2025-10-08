# Decision Core ( State Machine )

The State Machine Component is the core of the system, managing vehicle state transitions based on inputs from the Traffic Light Responder and User Input Analyser. It processes a traffic light signal ("red" or "green") and inputs from user input analyzer (such as enabling group start, disengaging the platoon and platoon selection)  to control vehicle behavior. Depending on these inputs, the component transitions through states — such as Manually Driven, Stop at Signal, Join Platoon, and Platoon Moving Autonomous — allowing the vehicle to stop, join, or move autonomously in a platoon. This code is written to satisfy the Criteria 1 (Implementation of State Machine (according to state diagram)) in module 4.

## Criteria (MODULE 6) 
### User Story M6.1 (System must react exactly according to the traffic signal state.)
As a developer, I want to ensure that the traffic light responder and state machine interact correctly in real-world scenarios, So that the car can consistently transition between states such as stopping, joining a platoon, and moving autonomously without errors.

Acceptance Criteria:

- Manually Driven
  - If the traffic light responder detects a green signal, the state machine continues the state in Manually Driven.
  - If the state is in Platoon Moving Autonomous, after crossing the signal the state is to change to "Manually Driven". 
- Stop at signal
  - If the traffic light responder detects a red signal while in "Manual Driving":
       - The state machine transitions to "Stop at Signal".
       - The system ensures the car stops at signal.
- Join Platoon
  - After stopping at the red signal and join to the required platoon:
       - The state machine transitions to "Join Platoon".
       - The system ensures the car joined with the platoon.
- Platoon Moving Autonomous:
  - Once the traffic light responder detects a green signal after joining the platoon:
       - The state machine transitions to "Platoon Moving Autonomous".
       - The car follows the platoon autonomously through the intersection.

## Author
Aatiq Ali Abdul Shajar

## Input

|       | Topic | Message   | Description                               |
|-------|-------|-----------|-------------------------------------------|
| Input |/system_state| [std_msgs/msgs/Int32.msg](https://github.com/ros2/common_interfaces/blob/rolling/std_msgs/msg/Int32.msg)  | Supplies a integer values (if it is 1, group start enabled or if it is 0, group start disabled) that controls the Group Start function from user interface.  |
| Input |/ego_pose5| [/geometry_msgs/PoseStamped.msg](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/PoseStamped.html) | Pose of the ego vehicle in the model city coordinates |
| Input |/selected_path| [std_msgs/msg/Int32.msg](https://github.com/ros2/common_interfaces/blob/rolling/std_msgs/msg/Int32.msg)  | Supplies a Integer value that controls the platoon selection ( 0 corresponds to left, 2 corresponds to right and 1 corresponds to straight) function from user interface.  |
| Input |/estimated_velocity_turnrate| [/geometry_msgs/Twist.msg](https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Twist.html)  | Value of velocity is taking as a input for the state transition from manually driven to stop at the signal  |
| Input |/signal_state5| [ks_msgs/msg/EgoSignalState.msg](https://git.hs-coburg.de/KickStart/ks_msgs/src/branch/main/msg/EgoSignalState.msg)  | Provides traffic light event state(3,4,5,6,7,8) from traffic light responder. |

## Processing

Based on the combination of traffic light and group start signals, this component adjusts the vehicle’s state, managing transitions through four key states:

- Manually Driven (Initial state): The vehicle operates manually with a velocity, awaiting input from the traffic light (red). <br>
- Stop at Signal: Triggered if the traffic light is red and it start stopping at the signal, ensuring the vehicle halts as required.<br>
- Join Platoon: Activated when the group start signal is enabled and selecting the platoon direction, signaling that the vehicle is ready to join the platoon. <br>
- Platoon Moving Autonomous: The vehicle follows the platoon autonomously once it has joined and the traffic light is green. <br>

## Output

|       | Topic | Message   | Description                               |
|-------|-------|-----------|-------------------------------------------|
| Output |/current_state| [std_msgs/msg/String.msg](https://github.com/ros2/common_interfaces/blob/rolling/std_msgs/msg/String.msg)  | Publishes the current state of the system |

## Block Diagram

<div align="center">
    <img src= "images/decision core block.png" width=1000 height=350>
</div>

## Installation

1. Initially for setting up the enivonment, Clone this repository
```
https://git.hs-coburg.de/KickStart/ks_decision_core

```
2. Build the package in workspace and source the file. Ensure to source each and every terminals in use. 
```
colcon build --packages-select ks_decision_core
source install/setup.bash
```
3. start new terminal, run the subscriber node
```
ros2 run ks_decision_core dec_node
```
4. For viewing the published topics, run the command below
```
ros2 topic list
```

5. For visualizing publisher and subscriber node, use the command below
```
rqt

```
## RQT Visualization

<div align="center">
    <img src="images/rqt visualization M6.png" width=1200 height=400>
</div>


## Test Cases
The following test cases are designed to validate the functionality of the decision core component. By running the test script, it can be ensured that the component behaves as expected under different scenarios, such as subscribing to user analyzer output topic and traffic light responder output topic, and publishing the current states. These tests verify the reliable and precise performance of the object detection system across different operating conditions.

For checking the test cases, run the code below
```
python -m pytest -v test/dec_test.py
```
For test and coverage report to be included
```
python3 -m pytest --cov=ks_decision_core --cov-report html:./test/reports/html_cov        --cov-report xml:./test/reports/coverage.xml        --html=./test/reports/test_report.html --self-contained-html -v test/dec_test.py
```

<div align="center">
    <img src="images/pytest.png" width=1200 height=400>
</div>


