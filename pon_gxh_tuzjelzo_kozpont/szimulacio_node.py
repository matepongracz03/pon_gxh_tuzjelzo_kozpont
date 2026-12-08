import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Temperature
from visualization_msgs.msg import Marker
from tf2_ros import TransformBroadcaster


class SzimulacioNode(Node):
    def __init__(self):
        super().__init__('szimulacio_node')

        # Robot kezdeti állapota (x, y, elfordulás radiánban)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Aktuális sebességparancsok
        self.v = 0.0
        self.omega = 0.0

        # Rejtett tűzfészkek pozíciói a 2D térben (x, y) méterben
        self.tuzfeszkek = [(3.0, 2.5), (-2.5, -2.0)]

        # Feliratkozás a kontroller / teleop sebességparancsára
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )

        # Publisherek: pozíció, hőmérséklet és robot vizuális jelölő (RViz2-höz)
        self.odom_pub = self.create_publisher(Odometry, '/robot_pozicio', 10)
        self.temp_pub = self.create_publisher(Temperature, '/ho_szenzor', 10)
        self.marker_pub = self.create_publisher(Marker, '/robot_marker', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # 20 Hz-es szimulációs ciklus (0.05 másodpercenként frissít)
        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.update_simulation)
        self.get_logger().info('SzimulacioNode elindult! Várakozás a /cmd_vel parancsokra...')

    def cmd_vel_callback(self, msg: Twist):
        self.v = msg.linear.x
        self.omega = msg.angular.z

    def szamol_homerseklet(self):
        # Alaphőmérséklet: 20 °C
        homerseklet = 20.0
        for fx, fy in self.tuzfeszkek:
            tavolsag_negyzet = (self.x - fx) ** 2 + (self.y - fy) ** 2
            # Minél közelebb van a robot, annál gyorsabban nő a hőmérséklet (max +80 °C)
            homerseklet += 80.0 * math.exp(-tavolsag_negyzet / 2.5)
        return homerseklet

    def update_simulation(self):
        # 1. Robot mozgatása (egyszerű differenciális kinematika)
        self.theta += self.omega * self.dt
        self.x += self.v * math.cos(self.theta) * self.dt
        self.y += self.v * math.sin(self.theta) * self.dt

        # Pálya határok (-5m .. +5m), hogy ne menjen ki a térképről
        self.x = max(-4.8, min(4.8, self.x))
        self.y = max(-4.8, min(4.8, self.y))

        now = self.get_clock().now().to_msg()
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        # 2. TF transzformáció küldése (map -> base_link) az RViz2-nek
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

        # 3. Odometry publikálása
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'map'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        self.odom_pub.publish(odom)

        # 4. Hőszenzor adat publikálása
        temp_msg = Temperature()
        temp_msg.header.stamp = now
        temp_msg.header.frame_id = 'base_link'
        temp_msg.temperature = self.szamol_homerseklet()
        self.temp_pub.publish(temp_msg)

        # 5. Robot megjelenítése nyílként az RViz2-ben
        marker = Marker()
        marker.header.stamp = now
        marker.header.frame_id = 'map'
        marker.ns = 'robot'
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose.position.x = self.x
        marker.pose.position.y = self.y
        marker.pose.position.z = 0.1
        marker.pose.orientation.z = qz
        marker.pose.orientation.w = qw
        marker.scale.x = 0.5
        marker.scale.y = 0.15
        marker.scale.z = 0.15
        marker.color.r = 0.0
        marker.color.g = 0.5
        marker.color.b = 1.0
        marker.color.a = 1.0
        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = SzimulacioNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

