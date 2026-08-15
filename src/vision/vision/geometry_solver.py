from geometry_msgs.msg import PointStamped
from tf2_geometry_msgs import do_transform_point


class GeometrySolver:

    def __init__(self):
        pass

    def project_pixel_to_3d_floor(
        self, u, v, fx, fy, cx, cy, target_z_plane, transform_cam_to_world
    ):
        # Create a 3D ray extending 1 meter out from the camera lens
        ray_pt = PointStamped()
        ray_pt.header.frame_id = transform_cam_to_world.header.frame_id
        ray_pt.point.x = (u - cx) / fx
        ray_pt.point.y = (v - cy) / fy
        ray_pt.point.z = 1.0

        # Convert the ray point into the robot base frame coordinates
        world_pt = do_transform_point(ray_pt, transform_cam_to_world)

        # Grab the camera origin point in the robot base frame
        cam_x = transform_cam_to_world.transform.translation.x
        cam_y = transform_cam_to_world.transform.translation.y
        cam_z = transform_cam_to_world.transform.translation.z

        # Figure out the vertical direction of the ray
        dir_z = world_pt.point.z - cam_z
        if abs(dir_z) < 1e-6:
            return None  # Ray runs parallel to the ground

        # Calculate how far down the ray needs to go to hit the target plane
        t = (target_z_plane - cam_z) / dir_z
        if t < 0:
            return None  # Ray points away from the table

        # Project along the ray to find final X and Y positions
        robot_x = cam_x + t * (world_pt.point.x - cam_x)
        robot_y = cam_y + t * (world_pt.point.y - cam_y)

        return robot_x, robot_y