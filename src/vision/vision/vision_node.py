import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
import tf2_ros

from .detector import ObjectDetector
from .geometry_solver import GeometrySolver


class VisionNode(Node):

    def __init__(self):
        super().__init__('vision_node')
        self.get_logger().info('Vision node starting up...')

        # Tools for camera images and math calculations
        self.bridge = CvBridge()
        self.detector = ObjectDetector(conf_threshold=0.60)
        self.solver = GeometrySolver()

        # Listen for coordinate updates from the robot
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Store the camera position once found
        self.cam_transform = None

        # Height settings for targets on the table
        self.declare_parameter('surface_height', 0.0)
        self.declare_parameter('object_z_center', 0.0)

        # Basic defaults if camera info is missing
        self.fx, self.fy = 600.0, 600.0
        self.cx, self.cy = 320.0, 240.0
        self.camera_frame = 'overhead_camera_link'

        # Listen to topics and publish target locations
        self.info_subscription = self.create_subscription(
            CameraInfo, '/camera_info', self.camera_info_callback, 10
        )
        self.subscription = self.create_subscription(
            Image, '/image_raw', self.image_callback, 10
        )
        self.coord_publisher = self.create_publisher(
            Point, '/vision/target_coordinate', 10
        )

    def camera_info_callback(self, msg):
        # Update camera settings if valid numbers come in
        if msg.k[0] != 0.0:
            self.fx = msg.k[0]
            self.fy = msg.k[4]
            self.cx = msg.k[2]
            self.cy = msg.k[5]

        if msg.header.frame_id:
            frame = msg.header.frame_id
            if frame.startswith('/'):
                frame = frame[1:]
            self.camera_frame = frame

    def image_callback(self, msg):
        try:
            # Convert raw ROS image to OpenCV format
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            detections = self.detector.detect(cv_image)

            # Calculate total target height off the ground
            surface_height = self.get_parameter('surface_height').value
            object_z_center = self.get_parameter('object_z_center').value
            target_height = surface_height + object_z_center

            # Grab camera location relative to base link on first run
            if self.cam_transform is None:
                try:
                    self.cam_transform = self.tf_buffer.lookup_transform(
                        'base_link',
                        self.camera_frame,
                        rclpy.time.Time(),
                        timeout=rclpy.duration.Duration(seconds=1.0),
                    )
                    self.get_logger().info('Locked camera position!')
                except Exception as e:
                    self.get_logger().warn(f'Waiting for camera frame: {e}')
                    return

            # Work through detected items
            for det in detections:
                x1, y1, x2, y2 = det['bbox']
                label = det['label']

                # Find the center pixel of the box
                u = int((x1 + x2) / 2)
                v = int((y1 + y2) / 2)

                # Figure out 3D coordinates
                coordinates = self.solver.project_pixel_to_3d_floor(
                    u,
                    v,
                    self.fx,
                    self.fy,
                    self.cx,
                    self.cy,
                    target_height,
                    self.cam_transform,
                )

                if coordinates is not None:
                    robot_x, robot_y = coordinates

                    # Send target point out over ROS
                    point_msg = Point()
                    point_msg.x = float(robot_x)
                    point_msg.y = float(robot_y)
                    point_msg.z = float(target_height)
                    self.coord_publisher.publish(point_msg)

                    self.get_logger().info(
                        f'Found {label} at X: {robot_x:.2f}m, Y: {robot_y:.2f}m'
                    )

                    # Draw a box around the object on the screen
                    cv2.rectangle(cv_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    text = f'{label}: X={robot_x:.2f} Y={robot_y:.2f}'
                    cv2.putText(
                        cv_image,
                        text,
                        (x1, y1 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0),
                        2,
                    )

            # Show video window
            cv2.imshow('Camera View', cv_image)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(f'Error reading image: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()