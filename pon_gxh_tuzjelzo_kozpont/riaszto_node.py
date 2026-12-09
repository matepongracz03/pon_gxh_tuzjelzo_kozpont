import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Temperature
from std_msgs.msg import String
from visualization_msgs.msg import Marker


class RiasztoNode(Node):
    def __init__(self):
        super().__init__('riaszto_node')

        self.kritikus_hatar = 60.0  # °C

        self.temp_sub = self.create_subscription(
            Temperature, '/ho_szenzor', self.temp_callback, 10
        )
        self.alarm_pub = self.create_publisher(String, '/riasztas', 10)
        self.marker_pub = self.create_publisher(Marker, '/riasztas_marker', 10)

        self.get_logger().info(f'RiasztoNode elindult! Határérték: {self.kritikus_hatar} °C')

    def temp_callback(self, msg: Temperature):
        temp = msg.temperature
        alarm_msg = String()
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = 'map'
        marker.ns = 'riasztas'
        marker.id = 1
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = 0.0
        marker.pose.position.y = 5.5
        marker.pose.position.z = 0.5
        marker.scale.z = 0.6  # Betűméret

        if temp >= self.kritikus_hatar:
            szoveg = f'VESZELY! KRITIKUS HOMERSEKLET: {temp:.1f} C'
            alarm_msg.data = szoveg
            self.get_logger().warn(szoveg)

            marker.text = szoveg
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 1.0
        else:
            szoveg = f'Normal allapot: {temp:.1f} C'
            alarm_msg.data = szoveg

            marker.text = szoveg
            marker.color.r = 0.0
            marker.color.g = 0.8
            marker.color.b = 0.0
            marker.color.a = 1.0

        self.alarm_pub.publish(alarm_msg)
        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = RiasztoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

