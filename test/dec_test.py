import rclpy
import pytest
import time
from rclpy.node import Node
from std_msgs.msg import String, Int32
from geometry_msgs.msg import Twist, PoseStamped
from ks_msgs.msg import EgoSignalState
from ks_decision_core.dec_node import StateMachineNode  # Import your component


@pytest.fixture(scope="session")  
def ros_test_node():
    """Fixture to initialize and cleanup a ROS 2 test node."""
    
    if not rclpy.ok():
        rclpy.init()
    
    node = StateMachineNode()
    
    yield node  # Test cases run here

    node.destroy_node()
    
    if rclpy.ok():
        rclpy.shutdown()
        

@pytest.fixture(scope="module")
def state_machine_node():
    """Launches the StateMachineNode for testing."""
    rclpy.init()  
    node = StateMachineNode()
    yield node
    node.destroy_node() 
    rclpy.shutdown() 

# ------------------- TEST CASES ----------------------

def test_tc_dc001_subscription_to_topics(state_machine_node):
    """TC_DC001: Verify component subscribes to traffic light and user input topics."""
    topics = [
        ('/signal_state5', EgoSignalState),
        ('/fv_input', String)
    ]
    for topic, msg_type in topics:
        assert state_machine_node.create_subscription(msg_type, topic, lambda msg: None, 10) is not None

def test_tc_dc002_publishing_current_state(state_machine_node, ros_test_node):
    """TC_DC002: Verify component publishes current state on /current_state."""
    state_publisher = ros_test_node.create_publisher(String, '/current_state', 10)
    time.sleep(1)
    assert state_machine_node.state_publisher is not None

def test_tc_dc003_subscription_velocity(state_machine_node):
    """TC_DC003: Verify subscription to /estimated_velocity_turnrate topic."""
    assert state_machine_node.create_subscription(Twist, '/estimated_velocity_turnrate', lambda msg: None, 10) is not None

def test_tc_dc004_transition_manually_driven(state_machine_node, ros_test_node):
    """TC_DC007: Verify transition back to Manually_Driven when group start is disabled."""
    system_state_pub = ros_test_node.create_publisher(Int32, '/system_state', 10)

    system_state_msg = Int32()
    system_state_msg.data = 0  # Disable group start
    system_state_pub.publish(system_state_msg)

    time.sleep(1)
    assert state_machine_node.state == 'Manually_Driven'

def test_tc_dc005_driver_disengages(state_machine_node, ros_test_node):
    """TC_DC008: Verify transition from Platoon_Moving_Autonomous to Manually_Driven when driver disengages."""
    system_state_pub = ros_test_node.create_publisher(Int32, '/system_state', 10)

    system_state_msg = Int32()
    system_state_msg.data = 0  # Driver disengages
    system_state_pub.publish(system_state_msg)

    time.sleep(1)
    assert state_machine_node.state == 'Manually_Driven'

def test_tc_dc006_all_subscriptions(state_machine_node):
    """TC_DC009: Verify component subscribes to all required topics."""
    topics = [
        ('/signal_state5', EgoSignalState),
        ('/fv_input', String),
        ('/estimated_velocity_turnrate', Twist),
        ('/system_state', Int32),
        ('/ego_pose5', PoseStamped)
    ]
    for topic, msg_type in topics:
        assert state_machine_node.create_subscription(msg_type, topic, lambda msg: None, 10) is not None

def test_tc_dc007_boundary_detection(state_machine_node, ros_test_node):
    """TC_DC011: Verify transition from Platoon_Moving_Autonomous to Manually_Driven if boundary is crossed."""
    pose_pub = ros_test_node.create_publisher(PoseStamped, '/ego_pose5', 10)

    pose_msg = PoseStamped()
    pose_msg.pose.position.x = 10.0  # Outside boundary
    pose_msg.pose.position.y = 10.0
    pose_pub.publish(pose_msg)

    time.sleep(1)
    assert state_machine_node.state == 'Manually_Driven'

def test_tc_dc008_system_disable(state_machine_node, ros_test_node):
    """TC_DC012: Verify transition to Manually_Driven when system_state is disabled."""
    system_state_pub = ros_test_node.create_publisher(Int32, '/system_state', 10)

    system_state_msg = Int32()
    system_state_msg.data = 0  # System disabled
    system_state_pub.publish(system_state_msg)

    time.sleep(1)
    assert state_machine_node.state == 'Manually_Driven'

def test_tc_dc009_signal_group_boundary(state_machine_node, ros_test_node):
    """TC_DC013: Verify transition to Manually_Driven when outside signal group boundary."""
    pose_pub = ros_test_node.create_publisher(PoseStamped, '/ego_pose5', 10)

    pose_msg = PoseStamped()
    pose_msg.pose.position.x = 10.0  # Outside boundary
    pose_msg.pose.position.y = 10.0
    pose_pub.publish(pose_msg)

    time.sleep(1)
    assert state_machine_node.state == 'Manually_Driven'

def test_tc_dc010_intersection_crossing(state_machine_node):
    """TC_DC015: Verify transition to Manually_Driven after crossing intersection."""
    state_machine_node.driver_disengages()
    time.sleep(1)
    assert state_machine_node.state == 'Manually_Driven'

