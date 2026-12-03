"""Decode a robot's ROS H.264 packets to a raw image topic."""

import argparse
from contextlib import ExitStack
import os
import re
import sys


class Decoder:
    def __init__(self):
        import av  # rusty-linter: ignore

        self.av = av
        self.codec = None
        self.next_sequence = None
        self.headers = {}

    def decode(self, message):
        if message.encoding.partition(";")[0] != "h264" or message.pts >= 2**63:
            return []

        if message.pts != self.next_sequence:
            self.codec = None
            self.headers.clear()

        self.next_sequence = message.pts + 1
        if self.codec is None:
            if not message.flags & 1:
                return []

            self.codec = self.av.CodecContext.create("h264", "r")
            self.codec.thread_count = 1

        packet = self.av.Packet(bytes(message.data))
        packet.pts = message.pts
        self.headers[message.pts] = message.header
        # bound metadata even when damaged packets yield no frames
        if len(self.headers) > 32:
            del self.headers[next(iter(self.headers))]

        try:
            frames = self.codec.decode(packet)
        except self.av.error.InvalidDataError:
            self.codec = None
            self.headers.clear()

            return []

        decoded = []
        for frame in frames:
            header = self.headers.pop(frame.pts, None)
            if header is not None:
                decoded.append((frame, header))

        return decoded


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-name", required=True)
    parser.add_argument("--input-topic", default="camera/video_encoded")
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", args.robot_name):
        parser.error("robot-name must be the robot name without a leading slash")

    # custom transports could add a network interface to the localhost participant
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["SKIP_DEFAULT_XML"] = "1"
    for key in (
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        "FASTDDS_DEFAULT_PROFILES_FILE",
        "FASTDDS_ENVIRONMENT_FILE",
    ):
        os.environ.pop(key, None)

    # load ROS bindings after setting transport defaults
    from cv_bridge import CvBridge  # rusty-linter: ignore
    from ffmpeg_image_transport_msgs.msg import FFMPEGPacket  # rusty-linter: ignore
    import rclpy  # rusty-linter: ignore
    from rclpy.context import Context  # rusty-linter: ignore
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor  # rusty-linter: ignore
    from rclpy.qos import QoSProfile, ReliabilityPolicy  # rusty-linter: ignore
    from rclpy.signals import SignalHandlerOptions, uninstall_signal_handlers  # rusty-linter: ignore
    from sensor_msgs.msg import Image  # rusty-linter: ignore

    decoder, bridge = Decoder(), CvBridge()
    context = Context()
    namespace = f"/{args.robot_name}"
    with ExitStack() as cleanup:
        rclpy.init(
            args=[],
            context=context,
            signal_handler_options=SignalHandlerOptions.ALL,
        )
        cleanup.callback(uninstall_signal_handlers)
        cleanup.callback(context.try_shutdown)

        local_node = rclpy.create_node(
            "decoded_camera",
            namespace=namespace,
            context=context,
        )
        cleanup.callback(local_node.destroy_node)
        publisher = local_node.create_publisher(Image, "camera/video_raw", 1)

        def receive(message):
            for frame, header in decoder.decode(message):
                image = bridge.cv2_to_imgmsg(
                    frame.to_ndarray(format="bgr24"), encoding="bgr8"
                )
                image.header = header
                publisher.publish(image)

        input_node = rclpy.create_node(
            "camera_h264_receiver",
            namespace=namespace,
            context=context,
        )
        cleanup.callback(input_node.destroy_node)
        subscription = input_node.create_subscription(
            FFMPEGPacket,
            args.input_topic,
            receive,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        input_node.get_logger().info(
            f"Waiting for {subscription.topic_name}. "
            f"Decoded images will be on {publisher.topic_name}."
        )
        executor = SingleThreadedExecutor(context=context)
        cleanup.callback(executor.shutdown)
        try:
            rclpy.spin(input_node, executor=executor)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass


if __name__ == "__main__":
    try:
        main()
    except ImportError as error:
        sys.exit(
            f"FAIL: camera decoder dependency unavailable ({error}). "
            "Check ROS Humble, python3-av, ros-humble-cv-bridge and "
            "ros-humble-ffmpeg-image-transport-msgs."
        )
