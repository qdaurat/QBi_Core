import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool

class MonitorNode(Node):
    def __init__(self):
        super().__init__('qbi_monitor')
        
        # --- SUBSCRIBERS ---
        # Watch battery voltage (Simulated for now)
        self.volt_sub = self.create_subscription(
            Float32,
            '/qbi/battery_voltage',
            self.voltage_callback,
            10)
            
        # --- PUBLISHERS ---
        # If something is wrong, publish an Emergency Stop signal
        self.estop_pub = self.create_publisher(Bool, '/qbi/estop', 10)
        
        self.get_logger().info("Monitor Node Online: Watching system vitals...")
        
        # Thresholds
        self.MIN_VOLTAGE = 6.8  # Critical low battery

    def voltage_callback(self, msg):
        voltage = msg.data
        
        if voltage < self.MIN_VOLTAGE:
            self.get_logger().error(f"CRITICAL BATTERY LOW: {voltage:.2f}V! Triggering E-STOP.")
            
            # Send STOP command
            stop_msg = Bool()
            stop_msg.data = True
            self.estop_pub.publish(stop_msg)
        else:
            # Everything is fine
            # self.get_logger().info(f"Battery OK: {voltage:.2f}V")
            pass

def main(args=None):
    rclpy.init(args=args)
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()