import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Temperature
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster


class SzimulacioNode(Node):
    def __init__(self):
        super().__init__('szimulacio_node')

        # Robot kezdeti állapota a bal alsó szobában
        self.x = -2.5
        self.y = -2.5
        self.theta = 0.0
        self.robot_radius = 0.25

        # Aktuális sebességparancsok
        self.v = 0.0
        self.omega = 0.0

        # 1 darab rejtett tűzfészek a jobb felső szobában (x, y)
        self.tuzfeszek = (3.2, 3.0)

        # Ház alaprajz falai: (x_min, y_min, x_max, y_max) méterben
        self.falak = [
            # Külső falak (10m x 10m ház)
            (-5.0, -5.0, 5.0, -4.8),   # Alsó fal
            (-5.0, 4.8, 5.0, 5.0),     # Felső fal
            (-5.0, -5.0, -4.8, 5.0),   # Bal fal
            (4.8, -5.0, 5.0, 5.0),     # Jobb fal
            # Vízszintes válaszfal (y = 0) két ajtóval
            (-5.0, -0.1, -2.5, 0.1),
            (-1.0, -0.1, 1.5, 0.1),
            (3.0, -0.1, 5.0, 0.1),
            # Függőleges válaszfal (x = 0) két ajtóval
            (-0.1, -5.0, 0.1, -2.8),
            (-0.1, -1.2, 0.1, 1.2),
            (-0.1, 2.8, 0.1, 5.0),
        ]

        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )

        self.odom_pub = self.create_publisher(Odometry, '/robot_pozicio', 10)
        self.temp_pub = self.create_publisher(Temperature, '/ho_szenzor', 10)
        self.marker_pub = self.create_publisher(Marker, '/robot_marker', 10)
        self.walls_pub = self.create_publisher(MarkerArray, '/falak_marker', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.update_simulation)
        self.wall_timer = self.create_timer(1.0, self.publish_walls)
        self.get_logger().info('SzimulacioNode (Haz alaprajz + 1 tuzfeszek) elindult!')

    def cmd_vel_callback(self, msg: Twist):
        self.v = msg.linear.x
        self.omega = msg.angular.z

    def utkozik_fallal(self, x, y, r=0.0):
        for xmin, ymin, xmax, ymax in self.falak:
            if (xmin - r) <= x <= (xmax + r) and (ymin - r) <= y <= (ymax + r):
                return True
        return False

    def van_fal_kozottuk(self, x1, y1, x2, y2):
        # 15 ponton ellenőrzi a robot és a tűz közötti egyenest
        for i in range(1, 15):
            t = i / 15.0
            px = x1 + t * (x2 - x1)
            py = y1 + t * (y2 - y1)
            if self.utkozik_fallal(px, py, r=0.0):
                return True
        return False

    def szamol_homerseklet(self):
        fx, fy = self.tuzfeszek
        tav_negyzet = (self.x - fx) ** 2 + (self.y - fy) ** 2
        alap_ho = 21.0  # Szobahőmérséklet (°C)

        # Hősugárzás + forró füstgáz modell (max ~250 °C a tűznél)
        tuz_ho = 230.0 * math.exp(-tav_negyzet / 4.5)

        # Ha fal van a robot és a tűz között, a fal a hő 75%-át leárnyékolja
        if self.van_fal_kozottuk(self.x, self.y, fx, fy):
            tuz_ho *= 0.25

        # Valósághű szenzorzaj (±0.6 °C)
        zaj = random.gauss(0.0, 0.6)
        return max(18.0, alap_ho + tuz_ho + zaj)

    def publish_walls(self):
        marker_array = MarkerArray()
        now = self.get_clock().now().to_msg()
        for i, (xmin, ymin, xmax, ymax) in enumerate(self.falak):
            m = Marker()
            m.header.stamp = now
            m.header.frame_id = 'map'
            m.ns = 'falak'
            m.id = i
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = (xmin + xmax) / 2.0
            m.pose.position.y = (ymin + ymax) / 2.0
            m.pose.position.z = 0.4
            m.pose.orientation.w = 1.0
            m.scale.x = xmax - xmin
            m.scale.y = ymax - ymin
            m.scale.z = 0.8
            m.color.r = 0.75
            m.color.g = 0.75
            m.color.b = 0.75
            m.color.a = 0.9
            marker_array.markers.append(m)
        self.walls_pub.publish(marker_array)

    def update_simulation(self):
        # 1. Forgás + elmozdulás kiszámítása
        self.theta += self.omega * self.dt
        new_x = self.x + self.v * math.cos(self.theta) * self.dt
        new_y = self.y + self.v * math.sin(self.theta) * self.dt

        # Csúszó ütközésvédelem: X és Y külön ellenőrizve, hogy ne ragadjon a falba
        if not self.utkozik_fallal(new_x, self.y, self.robot_radius):
            self.x = new_x
        if not self.utkozik_fallal(self.x, new_y, self.robot_radius):
            self.y = new_y

        now = self.get_clock().now().to_msg()
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        # 2. TF transzformáció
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

        # 3. Odometry
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'map'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        self.odom_pub.publish(odom)

        # 4. Hőszenzor
        temp_msg = Temperature()
        temp_msg.header.stamp = now
        temp_msg.header.frame_id = 'base_link'
        temp_msg.temperature = self.szamol_homerseklet()
        self.temp_pub.publish(temp_msg)

        # 5. Robot jelölő
        marker = Marker()
        marker.header.stamp = now
        marker.header.frame_id = 'map'
        marker.ns = 'robot'
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose.position.x = self.x
        marker.pose.position.y = self.y
        marker.pose.position.z = 0.15
        marker.pose.orientation.z = qz
        marker.pose.orientation.w = qw
        marker.scale.x = 0.5
        marker.scale.y = 0.18
        marker.scale.z = 0.18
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
