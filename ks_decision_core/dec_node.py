import rclpy
from rclpy.node import Node
from transitions import Machine
from std_msgs.msg import String, Int32
from geometry_msgs.msg import Twist, PoseStamped
from ks_msgs.msg import EgoSignalState

# Define states
states = ['Manually_Driven', 'Stop_at_Signal', 'Join_Platoon', 'Platoon_Moving_Autonomous']

class StateMachineNode(Node):
    def __init__(self):
        super().__init__('state_machine_node')

        # Initialize the state machine
        self.state_machine = Machine(
            model=self,
            states=states,
            initial='Manually_Driven',
            ignore_invalid_triggers=True
        )

        # Add transitions
        self.state_machine.add_transition('light_turns_red', 'Manually_Driven', 'Stop_at_Signal')
        self.state_machine.add_transition('group_start_disabled', 'Stop_at_Signal', 'Manually_Driven')
        self.state_machine.add_transition('group_start_and_platoon_select', 'Stop_at_Signal', 'Join_Platoon')
        self.state_machine.add_transition('light_turns_green', 'Join_Platoon', 'Platoon_Moving_Autonomous')
        self.state_machine.add_transition('driver_disengages', 'Platoon_Moving_Autonomous', 'Manually_Driven')
        self.state_machine.add_transition('system_disabled', 'Join_Platoon', 'Manually_Driven')
        self.state_machine.add_transition('system_disabled', 'Platoon_Moving_Autonomous', 'Manually_Driven')

        # ROS 2 Subscribers
        self.system_state_subscriber = self.create_subscription(Int32, '/system_state', self.system_state_callback, 10)
        self.selected_path_subscriber = self.create_subscription(Int32, '/selected_path', self.selected_path_callback, 10)
        self.traffic_light_subscriber = self.create_subscription(EgoSignalState, '/signal_state5', self.traffic_light_callback, 10)
        self.velocity_subscriber = self.create_subscription(Twist, '/estimated_velocity_turnrate', self.velocity_callback, 10)
        self.pose_subscription = self.create_subscription(PoseStamped, 'ego_pose5', self.pose_callback, 10)

        # ROS 2 Publisher to indicate state change
        self.state_publisher = self.create_publisher(String, '/current_state', 10)

        self.get_logger().info("State Machine Node Initialized")
        self.get_logger().info("Published State: Manually_Driven")

        # Internal state variables
        self.system_state = 0  # 0 = Disabled, 1 = Enabled
        self.selected_path = None  # 0 = Left, 1 = Straight, 2 = Right
        self.current_velocity = 0.0
        self.current_event_state = 0
        self.ego_position = None
        self.current_signal_group = None

                # Define boundaries 
        self.signal_group_boundaries = {
            1: {  
                1: {'xmin': 1.0, 'xmax': 6.5, 'ymin': 1.0, 'ymax': 4.0},
            },
        }

    def pose_callback(self, msg):
        """Handle ego vehicle position and disengage if it leaves a boundary."""
        self.ego_position = (msg.pose.position.x, msg.pose.position.y)
        self.get_logger().info(f"Ego position updated: {self.ego_position}")

        new_signal_group = self.detect_signal_group(self.ego_position)

        # If vehicle was inside a boundary but now outside, disengage
        if self.current_signal_group is not None and new_signal_group is None:
            if self.state == 'Platoon_Moving_Autonomous':
                self.driver_disengages()
                self.get_logger().info("Vehicle exited boundary. Transitioned to 'Manually Driven'.")
                self.shutdown_node()
                self.publish_state()

        self.current_signal_group = new_signal_group  # Update current signal group

    def detect_signal_group(self, position):
        """Checks if the vehicle is inside a signal group boundary."""
        for intersection_id, signal_groups in self.signal_group_boundaries.items():
            for group_id, boundary in signal_groups.items():
                if (boundary['xmin'] <= position[0] <= boundary['xmax'] and
                        boundary['ymin'] <= position[1] <= boundary['ymax']):
                    return group_id
        return None  # Outside all boundaries

    def system_state_callback(self, msg):
        """Handle system state updates (Platoon enable/disable)."""
        self.system_state = msg.data
        self.get_logger().info(f"System State Received: {self.system_state}")

        if self.state in ['Join_Platoon', 'Platoon_Moving_Autonomous'] and self.system_state == 0: # for disabling the system in the states such as join platoon or in platoon moving autonomous
            self.system_disabled()
            self.shutdown_node()
        elif self.state == 'Stop_at_Signal': 
            if self.system_state == 0:  #condtion for changing the state to manually driven 
                self.group_start_disabled()
                self.shutdown_node()
            elif self.system_state == 1 and self.selected_path is not None:   #condtion for changing the state to join platoon
                self.group_start_and_platoon_select()

        self.publish_state()

    def selected_path_callback(self, msg):
        """Handle platoon selection input."""
        self.selected_path = msg.data
        self.get_logger().info(f"Selected Path Received: {self.selected_path}")

        if self.selected_path not in [0, 1, 2]:   # 0 = left; 1 = Straight; 2 = right.
            self.get_logger().warning(f"Invalid path selection: {self.selected_path}")
            return

        if self.state == 'Stop_at_Signal' and self.system_state == 1: #state change from stop at signal to join platoon
            self.group_start_and_platoon_select()

        self.publish_state()

    def traffic_light_callback(self, msg):
        """Handle traffic light input."""
        self.get_logger().info(
            f"Traffic Light Event: Intersection {msg.intersection_id}, "
            f"Signal Group {msg.signal_group}, Event State {msg.event_state}"
        )
        self.current_event_state = msg.event_state

        if self.state == 'Manually_Driven' and msg.event_state in [3, 7, 8] and abs(self.current_velocity) < 0.001: # transition to stop at signal from manual
            self.light_turns_red()
        elif self.state == 'Join_Platoon' and msg.event_state in [4, 5, 6]: #transition to platoon moving autonomous
            self.light_turns_green()

        self.publish_state()

    def velocity_callback(self, msg):
        """Handle velocity updates."""
        self.current_velocity = msg.linear.x  # Extract the x-velocity component
        self.get_logger().info(f"Velocity Data Received: {self.current_velocity}")
        self.publish_state()

    def publish_state(self):
        """Publish the current state."""
        current_state_msg = String()
        current_state_msg.data = f"{self.state}"
        self.state_publisher.publish(current_state_msg)
        self.get_logger().info(f"Published State: {self.state}")

    def shutdown_node(self): #for shutting down the system after use
        """Gracefully shut down the node."""
        current_state_msg = String()
        current_state_msg.data = "Manually_Driven"
        self.state_publisher.publish(current_state_msg)
        self.get_logger().info("Final state published: Manually_Driven")
        self.get_logger().info("Shutting down State Machine Node...")
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = StateMachineNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down node...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
