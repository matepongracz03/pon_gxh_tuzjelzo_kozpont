import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import Temperature


class HoterkepEpitoNode(Node):
    def __init__(self):
        super().__init__('hoterkep_epito_node')

        # 10m x 10m-es térkép, 0.2m felbontással (50x50 cella)
        self.resolution = 0.2
        self.width = 50
        self.height = 50
        self.origin_x = -5.0
        self.origin_y = -5.0

        # Kezdetben minden cella ismeretlen (-1)
        self.grid_data = [-1] * (self.width * self.height)

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.latest_temp = 20.0

        self.odom_sub = self.create_subscription(
            Odometry, '/robot_pozicio', self.odom_callback, 10
        )
        self.temp_sub = self.create_subscription(
            Temperature, '/ho_szenzor', self.temp_callback, 10
        )
        self.map_pub = self.create_publisher(OccupancyGrid, '/hoterkep', 10)

        # 5 Hz-es térkép publikálás
        self.timer = self.create_timer(0.2, self.publish_map)
        self.get_logger().info('HoterkepEpitoNode elindult!')

    def odom_callback(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        self.update_grid()

    def temp_callback(self, msg: Temperature):
        self.latest_temp = msg.temperature
        self.update_grid()

    def update_grid(self):
        # Robot koordináta átváltása rács-indexre
        gx = int((self.robot_x - self.origin_x) / self.resolution)
        gy = int((self.robot_y - self.origin_y) / self.resolution)

        # Hőmérséklet (20..100 °C) skálázása OccupancyGrid értékre (0..100)
        val = int(max(0, min(100, (self.latest_temp - 20.0) * (100.0 / 180.0))))

        # 3x3-as ecsettel festünk a robot körül, hogy jól látszódjon RViz2-ben
        for dx in range(-1, 2):
            for dy in range(-1, 2):
                nx = gx + dx
                ny = gy + dy
                if 0 <= nx < self.width and 0 <= ny < self.height:
                    idx = ny * self.width + nx
                    self.grid_data[idx] = val

    def publish_map(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0

        msg.data = self.grid_data
        self.map_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = HoterkepEpitoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
