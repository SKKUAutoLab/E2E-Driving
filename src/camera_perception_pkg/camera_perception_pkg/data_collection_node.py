#!/usr/bin/env python3

from datetime import datetime
from pathlib import Path
import time
 
import cv2
import rclpy
from rclpy.node import Node
import serial
 
 
class ManualDataCollectionNode(Node):
    def __init__(self):
        super().__init__("data_collection_node")
 
        defaults = {
            "cam_num": 0,
            "serial_port": "/dev/ttyACM0",
            "baud_rate": 115200,
            "save_dir": "~/E2E_REAL_DATA",
            "speed_step": 10,
            "steering_sign": 1,  
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
 
        def param(name):
            return self.get_parameter(name).value
 
        self.speed_step = int(param("speed_step"))
        self.steering_sign = int(param("steering_sign"))
        if not 1 <= self.speed_step <= 255 or self.steering_sign not in (-1, 1):
            raise ValueError("speed_step: 1~255, steering_sign: 1 또는 -1")
 
        self.steering = 0  
        self.speed = 0
        self.recording = False
        self.quit_requested = False
        self.saved_count = 0
        self.cap = None
        self.ser = None
        self.window_name = "Manual Driving / Data Collection"
        self.window_open = False
 
        root = Path(str(param("save_dir"))).expanduser()
        session = datetime.now().strftime("session_%Y%m%d_%H%M%S_%f")
        self.save_dir = root / session
 
        try:
            self.save_dir.mkdir(parents=True, exist_ok=False)
            self.cap = cv2.VideoCapture(int(param("cam_num")))
            if not self.cap.isOpened():
                raise RuntimeError("카메라를 열 수 없습니다. cam_num을 확인하세요.")
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
 
            self.ser = serial.Serial(
                port=str(param("serial_port")),
                baudrate=int(param("baud_rate")),
                timeout=0.1,
                write_timeout=0.2,
            )
            # 시리얼 연결 시 리셋되는 아두이노의 부팅을 기다린다.
            time.sleep(1.0)
            self.send_command()
 
            cv2.namedWindow(self.window_name, cv2.WINDOW_AUTOSIZE)
            self.window_open = True
        except BaseException:
            self.close()
            self.destroy_node()
            raise
 
        self.get_logger().info(f"저장 위치: {self.save_dir}")
        self.get_logger().info(
            "카메라 창에서 W/S 속도, A/D 조향, "
            "R 수집, Q 정지 후 종료. 시작 상태: 정지 / 수집 OFF"
        )
 
    def handle_key(self, key):
        if key < 0:
            return
        key &= 0xFF
        if ord("A") <= key <= ord("Z"):
            key += ord("a") - ord("A")
 
        if key == ord("w"):
            self.speed = min(255, self.speed + self.speed_step)
        elif key == ord("s"):
            self.speed = max(-255, self.speed - self.speed_step)
        elif key == ord("a"):
            self.steering = max(
                -7, min(7, self.steering - self.steering_sign)
            )
        elif key == ord("d"):
            self.steering = max(
                -7, min(7, self.steering + self.steering_sign)
            )
        elif key == ord("r"):
            self.recording = not self.recording
            self.get_logger().info(
                f"수집 {'ON' if self.recording else 'OFF'} / "
                f"누적 {self.saved_count}장"
            )
        elif key == ord("q"):
            self.steering = self.speed = 0
            self.recording = False
            self.quit_requested = True
 
    def send_command(self):
        message = f"s{self.steering}l{self.speed}r{self.speed}\n"
        payload = message.encode("ascii")
        if self.ser.write(payload) != len(payload):
            raise RuntimeError("제어 명령을 완전히 전송하지 못했습니다.")
 
    def save_frame(self, frame):
        timestamp = int(time.time() * 1000)
        filename = (
            f"image_{timestamp}_s{self.steering:.2f}"
            f"_l{self.speed:.2f}_r{self.speed:.2f}.png"
        )
        path = self.save_dir / filename
        if not cv2.imwrite(str(path), frame):
            raise RuntimeError(f"이미지 저장 실패: {path}")
        self.saved_count += 1
 
    def show_frame(self, frame):
        display = frame.copy()
        lines = [
            f"REC: {'ON' if self.recording else 'OFF'}   "
            f"Saved: {self.saved_count}",
            f"Steering: {self.steering:+d}   "
            f"Left/Right speed: {self.speed}",
            "W/S: speed   A/D: steer",
            "R: record   Q: stop and quit",
        ]
        for index, text in enumerate(lines):
            cv2.putText(
                display, text, (12, 28 + index * 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2,
            )
        cv2.imshow(self.window_name, display)
 
    def process_frame(self):
        if self.quit_requested:
            return
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.steering = self.speed = 0
            self.recording = False
            self.quit_requested = True
            self.send_command()
            self.get_logger().error("카메라 입력이 끊겨 정지 후 종료합니다.")
            return
 
        frame = cv2.resize(frame, (640, 480))
        self.show_frame(frame)
        self.handle_key(cv2.waitKey(1))
        if cv2.getWindowProperty(self.window_name, cv2.WND_PROP_VISIBLE) < 1:
            self.handle_key(ord("q"))
 
        self.send_command()
        if self.quit_requested:
            return
        if self.recording:
            self.save_frame(frame)
 
    def close(self):
        self.steering = self.speed = 0
        self.recording = False
        if self.ser is not None and self.ser.is_open:
            try:
                self.send_command()
                self.ser.flush()
            except Exception as error:
                self.get_logger().error(f"종료 시 정지 명령 전송 실패: {error}")
            finally:
                self.ser.close()
        if self.cap is not None:
            self.cap.release()
        if self.window_open:
            cv2.destroyAllWindows()
            self.window_open = False
 
 
def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ManualDataCollectionNode()
        while rclpy.ok() and not node.quit_requested:
            node.process_frame()
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.close()
            finally:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
 
 
if __name__ == "__main__":
    main()