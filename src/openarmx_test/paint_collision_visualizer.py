
#!/usr/bin/env python3

import argparse
import csv
import math
import sys

from pathlib import Path

# import trimesh
import rclpy

from rclpy.node import Node

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from geometry_msgs.msg import Point, Pose
from visualization_msgs.msg import Marker, MarkerArray

from shape_msgs.msg import Mesh, MeshTriangle

from moveit_msgs.msg import (
    CollisionObject,
    PlanningScene
)

from moveit_msgs.srv import ApplyPlanningScene


# ==================================================
# 1. CONFIGURATION
# ==================================================

# Robot base frame
REFERENCE_FRAME = "openarmx_body_link0"

# Product position in robot base frame (meters)
PRODUCT_POSITION = (
    0.04, 0.63, 0.34
)
# 0.283423436, 0.227139253, 0.185159724
# Product orientation (degrees)
PRODUCT_RPY = (
    # 39.04,
    # -17.71,
    # 57.72
    -122.58,
    -13.93,
    81.52
)

# CSV coordinates: m -> m
CSV_POSITION_SCALE = 1

# Original STL scale
VISUAL_MESH_SCALE = 0.001

# Collision STL scale
COLLISION_MESH_SCALE = 0.001

# Collision object ID
COLLISION_OBJECT_ID = "pump_collision"

# MoveIt service
APPLY_SCENE_SERVICE = "/apply_planning_scene"

# Visualization topic
VISUALIZATION_TOPIC = "/paint_visualization"


# ==================================================
# 2. QUATERNION FUNCTIONS
# ==================================================

def quaternion_from_rpy(roll_deg, pitch_deg, yaw_deg):

    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    yaw = math.radians(yaw_deg)

    cr = math.cos(roll / 2.0)
    sr = math.sin(roll / 2.0)

    cp = math.cos(pitch / 2.0)
    sp = math.sin(pitch / 2.0)

    cy = math.cos(yaw / 2.0)
    sy = math.sin(yaw / 2.0)

    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy
    )


def quaternion_multiply(a, b):

    ax, ay, az, aw = a
    bx, by, bz, bw = b

    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz
    )


def normalize_quaternion(q):

    norm = math.sqrt(sum(v * v for v in q))

    if norm < 1e-12:
        raise ValueError("Invalid quaternion")

    return tuple(v / norm for v in q)


Q_BODY_PRODUCT = normalize_quaternion(
    quaternion_from_rpy(*PRODUCT_RPY)
)


# ==================================================
# 3. CSV READER
# ==================================================

def read_csv_points(csv_path):

    points = []

    with open(
        csv_path,
        "r",
        newline="",
        encoding="utf-8-sig"
    ) as f:

        sample = f.read(2048)
        f.seek(0)

        try:
            dialect = csv.Sniffer().sniff(
                sample,
                delimiters=",;\t"
            )
        except csv.Error:
            dialect = csv.excel

        reader = csv.DictReader(
            f,
            dialect=dialect
        )

        if not reader.fieldnames:
            raise ValueError("CSV header not found")

        reader.fieldnames = [
            name.strip().lower()
            for name in reader.fieldnames
        ]

        required = {
            "x", "y", "z",
            "qx", "qy", "qz", "qw",
            "group_id"
        }

        missing = required - set(reader.fieldnames)

        if missing:
            raise ValueError(
                "Missing CSV columns: "
                + ", ".join(sorted(missing))
            )

        for row in reader:

            if not row or not row.get("x"):
                continue

            points.append({

                # CSV mm -> m
                "x": float(row["x"]) * CSV_POSITION_SCALE,
                "y": float(row["y"]) * CSV_POSITION_SCALE,
                "z": float(row["z"]) * CSV_POSITION_SCALE,

                "qx": float(row["qx"]),
                "qy": float(row["qy"]),
                "qz": float(row["qz"]),
                "qw": float(row["qw"]),

                "group_id": str(
                    row["group_id"]
                ).strip()

            })

    if not points:
        raise ValueError("No CSV path points")

    return points


# ==================================================
# 4. MESH VALIDATION
# ==================================================

def load_mesh(mesh_path, process):

    mesh = trimesh.load(
        str(mesh_path),
        force="mesh",
        process=process
    )

    if not isinstance(mesh, trimesh.Trimesh):
        raise ValueError(
            f"Mesh loading failed: {mesh_path}"
        )

    if len(mesh.vertices) == 0:
        raise ValueError(
            f"Mesh has no vertices: {mesh_path}"
        )

    if len(mesh.faces) == 0:
        raise ValueError(
            f"Mesh has no triangles: {mesh_path}"
        )

    if not mesh.is_winding_consistent:
        raise ValueError(
            f"Inconsistent triangle winding: {mesh_path}"
        )

    return mesh


# ==================================================
# 5. MAIN NODE
# ==================================================

class PaintVisualizer(Node):

    def __init__(
        self,
        visual_mesh_path,
        collision_mesh_path,
        csv_path
    ):

        super().__init__(
            "paint_collision_visualizer"
        )

        # ------------------------------------------
        # File validation
        # ------------------------------------------

        self.mesh_path = Path(
            visual_mesh_path
        ).resolve()

        self.collision_mesh_path = Path(
            collision_mesh_path
        ).resolve()

        self.csv_path = Path(
            csv_path
        ).resolve()

        for path in (
            self.mesh_path,
            self.collision_mesh_path,
            self.csv_path
        ):

            if not path.is_file():
                raise FileNotFoundError(str(path))

        # ------------------------------------------
        # CSV
        # ------------------------------------------

        self.points = read_csv_points(
            str(self.csv_path)
        )

        self.get_logger().info(
            f"CSV points loaded: {len(self.points)}"
        )

        # ------------------------------------------
        # Original Visual STL
        # ------------------------------------------

        # self.stl_mesh = load_mesh(
        #     self.mesh_path,
        #     process=False
        # )

        # self.get_logger().info(
        #     f"Visual triangles: "
        #     f"{len(self.stl_mesh.faces)}"
        # )

        # ------------------------------------------
        # Separate Collision STL
        # ------------------------------------------

        # self.collision_stl = load_mesh(
        #     self.collision_mesh_path,
        #     process=True
        # )

        # self.collision_stl.remove_unreferenced_vertices()

        # self.get_logger().info(
        #     "========== COLLISION MESH =========="
        # )

        # self.get_logger().info(
        #     f"Vertices: {len(self.collision_stl.vertices)}"
        # )

        # self.get_logger().info(
        #     f"Triangles: {len(self.collision_stl.faces)}"
        # )

        # self.get_logger().info(
        #     f"Watertight: {self.collision_stl.is_watertight}"
        # )

        # self.get_logger().info(
        #     f"Volume: {self.collision_stl.is_volume}"
        # )

        # self.get_logger().info(
        #     f"Winding: "
        #     f"{self.collision_stl.is_winding_consistent}"
        # )

        # # A closed collision solid is required for
        # # reliable solid-volume collision checking.
        # if not self.collision_stl.is_watertight:
        #     raise ValueError(
        #         "Collision STL is not watertight. "
        #         "Repair the CAD collision model."
        #     )

        # if not self.collision_stl.is_volume:
        #     raise ValueError(
        #         "Collision STL is not a valid volume."
        #     )

        # ------------------------------------------
        # RViz publisher
        # ------------------------------------------

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            VISUALIZATION_TOPIC,
            qos
        )

        # ------------------------------------------
        # MoveIt service
        # ------------------------------------------

        self.scene_client = self.create_client(
            ApplyPlanningScene,
            APPLY_SCENE_SERVICE
        )

        self.collision_registered = False
        self.collision_pending = False
        self.service_wait_logged = False

        # ------------------------------------------
        # Initial visualization
        # ------------------------------------------

        self.publish_visualization()

        self.visualization_timer = self.create_timer(
            1.0,
            self.publish_visualization
        )

        # ------------------------------------------
        # Collision registration retry
        # ------------------------------------------

        # self.collision_timer = self.create_timer(
        #     1.0,
        #     self.register_collision_object
        # )

        # self.get_logger().info(
        #     "Paint collision visualizer initialized"
        # )


    # ==================================================
    # 6. CREATE COLLISION MESH
    # ==================================================

    def create_collision_object(self):

        collision_mesh = Mesh()

        # ------------------------------------------
        # Vertices
        # ------------------------------------------

        for vertex in self.collision_stl.vertices:

            p = Point()

            p.x = float(
                vertex[0] * COLLISION_MESH_SCALE
            )

            p.y = float(
                vertex[1] * COLLISION_MESH_SCALE
            )

            p.z = float(
                vertex[2] * COLLISION_MESH_SCALE
            )

            collision_mesh.vertices.append(p)

        # ------------------------------------------
        # Triangles
        # ------------------------------------------

        for face in self.collision_stl.faces:

            triangle = MeshTriangle()

            triangle.vertex_indices = [
                int(face[0]),
                int(face[1]),
                int(face[2])
            ]

            collision_mesh.triangles.append(
                triangle
            )

        # ------------------------------------------
        # Collision Object
        # ------------------------------------------

        obj = CollisionObject()

        obj.header.frame_id = REFERENCE_FRAME

        obj.header.stamp = (
            self.get_clock().now().to_msg()
        )

        obj.id = COLLISION_OBJECT_ID

        obj.meshes.append(collision_mesh)

        # ------------------------------------------
        # Product pose
        # ------------------------------------------

        pose = Pose()

        pose.position.x = PRODUCT_POSITION[0]
        pose.position.y = PRODUCT_POSITION[1]
        pose.position.z = PRODUCT_POSITION[2]

        pose.orientation.x = Q_BODY_PRODUCT[0]
        pose.orientation.y = Q_BODY_PRODUCT[1]
        pose.orientation.z = Q_BODY_PRODUCT[2]
        pose.orientation.w = Q_BODY_PRODUCT[3]

        obj.mesh_poses.append(pose)

        obj.operation = CollisionObject.ADD

        return obj


    # ==================================================
    # 7. REGISTER COLLISION OBJECT
    # ==================================================

    def register_collision_object(self):

        if self.collision_registered:
            return

        if self.collision_pending:
            return

        if not self.scene_client.service_is_ready():

            if not self.service_wait_logged:

                self.get_logger().warning(
                    "Waiting for MoveIt service: "
                    + APPLY_SCENE_SERVICE
                )

                self.service_wait_logged = True

            return

        try:

            collision_object = (
                self.create_collision_object()
            )

            scene = PlanningScene()

            scene.is_diff = True
            scene.robot_state.is_diff = True

            scene.world.collision_objects.append(
                collision_object
            )

            request = ApplyPlanningScene.Request()

            request.scene = scene

            self.collision_pending = True

            future = self.scene_client.call_async(
                request
            )

            future.add_done_callback(
                self.collision_result
            )

            self.get_logger().info(
                "Sending collision STL to MoveIt..."
            )

        except Exception as e:

            self.get_logger().error(
                f"Collision registration error: {e}"
            )


    # ==================================================
    # 8. COLLISION RESULT
    # ==================================================

    def collision_result(self, future):

        self.collision_pending = False

        try:

            result = future.result()

            if result.success:

                self.collision_registered = True

                self.collision_timer.cancel()

                self.get_logger().info(
                    "================================"
                )

                self.get_logger().info(
                    "COLLISION OBJECT REGISTERED"
                )

                self.get_logger().info(
                    f"Object ID: {COLLISION_OBJECT_ID}"
                )

                self.get_logger().info(
                    f"Reference frame: {REFERENCE_FRAME}"
                )

                self.get_logger().info(
                    "================================"
                )

            else:

                self.get_logger().error(
                    "MoveIt rejected Planning Scene request"
                )

        except Exception as e:

            self.get_logger().error(
                f"MoveIt service response error: {e}"
            )


    # ==================================================
    # 9. RVIZ VISUALIZATION
    # ==================================================

    def publish_visualization(self):

        array = MarkerArray()

        # ------------------------------------------
        # Clear old markers
        # ------------------------------------------

        clear = Marker()

        clear.action = Marker.DELETEALL
        clear.header.frame_id = REFERENCE_FRAME

        clear.header.stamp = (
            self.get_clock().now().to_msg()
        )

        array.markers.append(clear)

        # ------------------------------------------
        # Original product visualization
        # ------------------------------------------

        # mesh = Marker()

        # mesh.header.frame_id = REFERENCE_FRAME

        # mesh.header.stamp = (
        #     self.get_clock().now().to_msg()
        # )

        # mesh.ns = "pump"
        # mesh.id = 0

        # mesh.type = Marker.MESH_RESOURCE
        # mesh.action = Marker.ADD

        # mesh.mesh_resource = self.mesh_path.as_uri()

        # mesh.mesh_use_embedded_materials = False

        # mesh.pose.position.x = PRODUCT_POSITION[0]
        # mesh.pose.position.y = PRODUCT_POSITION[1]
        # mesh.pose.position.z = PRODUCT_POSITION[2]

        # mesh.pose.orientation.x = Q_BODY_PRODUCT[0]
        # mesh.pose.orientation.y = Q_BODY_PRODUCT[1]
        # mesh.pose.orientation.z = Q_BODY_PRODUCT[2]
        # mesh.pose.orientation.w = Q_BODY_PRODUCT[3]

        # mesh.scale.x = VISUAL_MESH_SCALE
        # mesh.scale.y = VISUAL_MESH_SCALE
        # mesh.scale.z = VISUAL_MESH_SCALE

        # mesh.color.r = 0.65
        # mesh.color.g = 0.68
        # mesh.color.b = 0.72
        # mesh.color.a = 1.0

        # array.markers.append(mesh)

        # ------------------------------------------
        # CSV groups
        # ------------------------------------------

        groups = {}

        for item in self.points:

            group = item["group_id"]

            position = (
                item["x"],
                item["y"],
                item["z"]
            )

            orientation = normalize_quaternion((
                item["qx"],
                item["qy"],
                item["qz"],
                item["qw"]
            ))

            groups.setdefault(
                group,
                []
            ).append(
                (position, orientation)
            )

        colors = [
            (1.0, 0.15, 0.1),
            (0.1, 0.8, 1.0),
            (0.2, 1.0, 0.25),
            (1.0, 0.7, 0.1),
            (0.8, 0.2, 1.0)
        ]

        # ------------------------------------------
        # Draw paths and TCP arrows
        # ------------------------------------------

        for group_index, (group_id, path) in enumerate(
            groups.items()
        ):

            color = colors[
                group_index % len(colors)
            ]

            # Path
            line = Marker()

            line.header.frame_id = REFERENCE_FRAME
            line.header.stamp = (
                self.get_clock().now().to_msg()
            )

            line.ns = "paint_path_" + group_id
            line.id = group_index

            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD

            line.scale.x = 0.003

            line.color.r = color[0]
            line.color.g = color[1]
            line.color.b = color[2]
            line.color.a = 1.0

            for position, _ in path:

                p = Point()

                p.x, p.y, p.z = position

                line.points.append(p)

            array.markers.append(line)

            # TCP arrows
            arrow_step = max(
                1,
                len(path) // 30
            )

            for point_index in range(
                0,
                len(path),
                arrow_step
            ):

                position, orientation = path[point_index]

                arrow = Marker()

                arrow.header.frame_id = REFERENCE_FRAME
                arrow.header.stamp = (
                    self.get_clock().now().to_msg()
                )

                arrow.ns = "tcp_orientation_" + group_id
                arrow.id = point_index

                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD

                arrow.pose.position.x = position[0]
                arrow.pose.position.y = position[1]
                arrow.pose.position.z = position[2]

                # Arrow display correction
                correction = (
                    0.0,
                    -math.sin(math.pi / 4.0),
                    0.0,
                    math.cos(math.pi / 4.0)
                )

                q = normalize_quaternion(
                    quaternion_multiply(
                        orientation,
                        correction
                    )
                )

                arrow.pose.orientation.x = q[0]
                arrow.pose.orientation.y = q[1]
                arrow.pose.orientation.z = q[2]
                arrow.pose.orientation.w = q[3]

                arrow.scale.x = 0.025
                arrow.scale.y = 0.004
                arrow.scale.z = 0.004

                arrow.color.r = color[0]
                arrow.color.g = color[1]
                arrow.color.b = color[2]
                arrow.color.a = 1.0

                array.markers.append(arrow)

        self.marker_pub.publish(array)


# ==================================================
# 10. MAIN
# ==================================================

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mesh",
        required=True,
        help="Original visualization STL"
    )

    parser.add_argument(
        "--collision-mesh",
        required=True,
        help="Collision STL with required free spaces"
    )

    parser.add_argument(
        "--csv",
        required=True,
        help="TCP path CSV"
    )

    args = parser.parse_args()

    rclpy.init()

    node = None

    try:

        node = PaintVisualizer(
            args.mesh,
            args.collision_mesh,
            args.csv
        )

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    except Exception as e:

        print(
            f"ERROR: {e}",
            file=sys.stderr
        )

    finally:

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":

    main()
