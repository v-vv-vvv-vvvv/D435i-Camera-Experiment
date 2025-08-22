import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import os
from datetime import datetime
import threading
import numpy as np
import cv2.aruco as aruco

class RGBDImageSubscriber(Node):
    i = 0
    t_rgb = 0
    t_d = 0
    rec_mod = 1

    def __init__(self):
        super().__init__('rgbd_image_subscriber')

        # 创建订阅器
        self.rgb_subscriber = self.create_subscription(
            Image,
            '/camera/camera/color/image_raw',  # RGB 图像话题
            self.rgb_callback,
            10
        )

        self.depth_subscriber = self.create_subscription(
            Image,
            '/camera/camera/depth/image_rect_raw',  # 深度图像话题
            self.depth_callback,
            10
        )
        self.save_dir = os.path.expanduser('/home/pupu/work/workspace/src/rgbd_image_subscriber/img')

        # CvBridge 用于转换 ROS 图像消息到 OpenCV 格式
        self.bridge = CvBridge()

        self.should_save = False
        self.frame_id = 0

        # 启动监听键盘线程
        self.keyboard_thread = threading.Thread(target=self.keyboard_listener, daemon=True)
        self.keyboard_thread.start()

        # 相机内参
        self.fx = 908.885
        self.fy = 908.644
        self.cx = 647.712
        self.cy = 373.746

        self.latest_depth = None

    
    def keyboard_listener(self):
        while True:
            key = input("按 s 保存图像，按 q 退出节点：")
            if key.lower() == 's':
                self.should_save = True
            elif key.lower() == 'q':
                print("用户请求退出节点")
                rclpy.shutdown()
                break

    def rgb_callback(self, msg):
        try:
            rgb_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

            if self.rec_mod == 0:
                # 转为灰度图
                image = rgb_image
                gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

                # 选择 ArUco 字典
                dictionary = aruco.getPredefinedDictionary(aruco.DICT_5X5_100)  # 修改为你需要的字典类型

                # 创建检测参数（可选调整）
                parameters = aruco.DetectorParameters()

                # 检测标记
                corners, ids, _ = aruco.detectMarkers(gray, dictionary, parameters=parameters)

                # 如果找到了 marker
                if ids is not None:
                    print(f"检测到 {len(ids)} 个 ArUco 标记")
                    for i, corner in enumerate(corners):
                        c = corner[0]  # 4 个角点
                        # 计算中心点 (u, v)
                        u = int(np.mean(c[:, 0]))
                        v = int(np.mean(c[:, 1]))
                        print(f"ID: {ids[i][0]} | 像素坐标中心: (u={u}, v={v})")

                        # 查询深度图中该点的深度值
                        if self.latest_depth is not None and 0 <= v < self.latest_depth.shape[0] and 0 <= u < self.latest_depth.shape[1]:
                            Z = self.latest_depth[v, u]
                            if Z == 0 or np.isnan(Z):
                                print("深度值无效（为0或NaN），跳过")
                                continue

                            # 如果是以毫米为单位，可转为米
                            if self.latest_depth.dtype == np.uint16:
                                Z = Z / 1000.0  # mm 转 m

                            X = (u - self.cx) * Z / self.fx
                            Y = (v - self.cy) * Z / self.fy

                            print(f"相机坐标系坐标: X={X:.3f} m, Y={Y:.3f} m, Z={Z:.3f} m")
                        else:
                            print("!!! 无法获取有效深度图或坐标越界 !!!")

                        # 画出检测到的框
                        aruco.drawDetectedMarkers(image, corners, ids)
                        # 画出中心点
                        cv2.circle(image, (u, v), 4, (0, 0, 255), -1)
                else:
                    print("未检测到任何 ArUco 标记")
                cv2.imshow("RGB Image", image)

                
            elif self.rec_mod == 1 or self.should_save == True:
                cv2.imshow("RGB Image", rgb_image)
                filename = f"rgb/frame_{self.frame_id:05d}.png"
                filepath = os.path.join(self.save_dir, filename)
                cv2.imwrite(filepath, rgb_image)
                self.get_logger().info(f"图像已保存：{filepath}")
                self.should_save = False
                self.frame_id += 1

        except Exception as e:
            self.get_logger().error(f"图像处理错误：{e}")

    def depth_callback(self, msg):
        try:
            # 将 ROS 深度图像消息转换为 OpenCV 图像
            depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            self.latest_depth = depth_image.copy()
            # self.get_logger().info('接收到深度图像')
            # 归一化到 0~255，避免显示全黑全白
            depth_normalized = cv2.normalize(depth_image, None, 0, 255, cv2.NORM_MINMAX)
            depth_normalized = np.uint8(depth_normalized)

            if self.rec_mod == 1:
                filename = f"depth/frame_{self.frame_id:05d}.png"
                depth_path = os.path.join(self.save_dir, filename)

                if depth_image.dtype == np.uint16:
                    cv2.imwrite(depth_path, depth_image)
                    self.get_logger().info(f"图像已保存：{depth_path}")
                else:
                    # 若为 float32 格式（单位 m），需乘以 1000 并转为 uint16
                    depth_image_mm = (depth_image * 1000.0).astype(np.uint16)
                    cv2.imwrite(depth_path, depth_image_mm)
                    self.get_logger().info(f"图像已保存：{depth_path}")

            # cv2.imshow("Normalized Depth", depth_normalized)
            cv2.waitKey(1)
        except Exception as e:
            self.get_logger().error(f"无法处理深度图像: {e}")


def main(args=None):
    rclpy.init(args=args)

    node = RGBDImageSubscriber()

    rclpy.spin(node)

    # 销毁节点
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
