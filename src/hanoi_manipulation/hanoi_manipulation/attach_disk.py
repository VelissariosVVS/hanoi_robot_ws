import rclpy
from rclpy.node import Node

from moveit_msgs.msg import AttachedCollisionObject
from moveit_msgs.msg import CollisionObject


class AttachDiskNode(Node):

    def __init__(self):
        super().__init__('attach_disk_node')

        self.publisher = self.create_publisher(
            AttachedCollisionObject,
            '/attached_collision_object',
            10
        )

        self.timer = self.create_timer(
            1.0,
            self.attach_disk
        )

        self.done = False

    def attach_disk(self):

        if self.done:
            return

        attached_object = AttachedCollisionObject()

        # Link πάνω στο οποίο θα "κολλήσει" ο δίσκος
        attached_object.link_name = 'joint7'

        # Το object υπάρχει ήδη στο planning scene
        attached_object.object.id = 'disk_3'

        # REMOVE από world + attach στο robot
        attached_object.object.operation = CollisionObject.ADD

        self.publisher.publish(attached_object)

        self.get_logger().info(
            'disk_3 attached to joint7'
        )

        self.done = True


def main(args=None):
    rclpy.init(args=args)

    node = AttachDiskNode()

    while rclpy.ok() and not node.done:
        rclpy.spin_once(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

