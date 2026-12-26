import queue
import time

import numpy as np
import rclpy
from openwakeword.model import Model
from rclpy.node import Node
from speech_action_interfaces.msg import Wakeword
from std_msgs.msg import Bool

try:
    import sounddevice as sd
except ImportError:
    sd = None


class WakewordNode(Node):
    def __init__(self):
        super().__init__("wakeword_node")

        self.declare_parameter("topic", "/speech_detect/wakeword")
        self.declare_parameter("word", "nico")
        self.declare_parameter("model_path", "")
        self.declare_parameter("sample_rate", 16000)
        self.declare_parameter("block_size", 1280)
        self.declare_parameter("threshold", 0.5)
        self.declare_parameter("cooldown_sec", 2.0)
        self.declare_parameter("device", -1)

        topic = self.get_parameter("topic").value
        self.word = self.get_parameter("word").value
        self.model_path = self.get_parameter("model_path").value
        self.sample_rate = self.get_parameter("sample_rate").value
        self.block_size = self.get_parameter("block_size").value
        self.threshold = self.get_parameter("threshold").value
        self.cooldown_sec = self.get_parameter("cooldown_sec").value
        device = self.get_parameter("device").value
        self.device = None if device < 0 else device

        self.publisher = self.create_publisher(Wakeword, topic, 10)
        self.stt_listening_sub = self.create_subscription(
            Bool, "/stt/listening", self.stt_listening_callback, 10
        )
        self.audio_queue = queue.Queue(maxsize=20)
        self.last_detection = 0.0
        self.stt_active = False

        if not self.model_path:
            raise ValueError("El parámetro ROS model_path es obligatorio")
        self.model = Model(wakeword_model_paths=[self.model_path])

        if sd is None:
            raise RuntimeError(
                "Falta sounddevice. Instálalo con: "
                "python3 -m pip install sounddevice"
            )

        self.stream = sd.InputStream(
            samplerate=self.sample_rate,
            blocksize=self.block_size,
            channels=1,
            dtype="int16",
            device=self.device,
            callback=self.audio_callback,
        )
        self.stream.start()
        self.timer = self.create_timer(0.01, self.process_audio)
        self.get_logger().info(
            f"Escuchando '{self.word}' y publicando en {topic}"
        )

    def audio_callback(self, indata, frames, time_info, status):
        if status:
            self.get_logger().warning(str(status))

        try:
            self.audio_queue.put_nowait(indata[:, 0].copy())
        except queue.Full:
            pass

    def detect_wakeword(self, audio: np.ndarray) -> bool:
        prediction = self.model.predict(audio)
        if not prediction:
            return False

        score = max(float(value) for value in prediction.values())
        return score >= self.threshold


    def stt_listening_callback(self, message: Bool):
        self.stt_active = message.data
        if self.stt_active:
            if self.stream.active:
                self.stream.stop()
            while not self.audio_queue.empty():
                try:
                    self.audio_queue.get_nowait()
                except queue.Empty:
                    break
            self.get_logger().info("Wakeword pausado durante STT")
        else:
            if not self.stream.active:
                self.stream.start()
            self.get_logger().info("Wakeword reactivado")

    def process_audio(self):
        if self.stt_active:
            return
        try:
            audio = self.audio_queue.get_nowait()
        except queue.Empty:
            return

        if not self.detect_wakeword(audio):
            return

        now = time.monotonic()
        if now - self.last_detection < self.cooldown_sec:
            return
        self.last_detection = now

        message = Wakeword()
        message.word = self.word
        message.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(message)
        self.get_logger().info(f"Wakeword detectada: {self.word}")

    def destroy_node(self):
        if hasattr(self, "stream"):
            self.stream.stop()
            self.stream.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WakewordNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
