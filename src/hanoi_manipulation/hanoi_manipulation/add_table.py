import rclpy

from rclpy.node import Node

from moveit_msgs.msg import CollisionObject

from hanoi_manipulation.scene_geometry import (
    create_initial_environment,
)


class HanoiScenePublisher(Node):

    def __init__(self):

        super().__init__(
            "hanoi_scene_publisher"
        )

        self.publisher = (
            self.create_publisher(
                CollisionObject,
                "/collision_object",
                10,
            )
        )

        self.timer = self.create_timer(
            1.0,
            self.publish_environment,
        )

        self.published = False

    def publish_environment(self):

        if self.published:
            return

        objects = (
            create_initial_environment()
        )

        for collision_object in objects:

            self.publisher.publish(
                collision_object
            )

            self.get_logger().info(
                "Published collision object: "
                f"{collision_object.id}"
            )

        self.published = True

        self.get_logger().info(
            "Initial Hanoi environment published."
        )


def main(args=None):

    rclpy.init(args=args)

    node = HanoiScenePublisher()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
