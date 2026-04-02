#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from geometry_msgs.msg import Quaternion
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf_transformations import quaternion_from_euler
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
import serial   
import threading
import time
import math

class CarNode(Node):
    def __init__(self, name, port = '/dev/stm32_dev', baudrate = 115200):
        super().__init__(name)
        # --- 1. ROS2 通信对象初始化 ---
        # 发布者：发布里程计信息 (Odometry)
        self.odometry_pub = self.create_publisher(Odometry, '/odom', 10)
        # 动态坐标广播器：广播 odom -> base_footprint 的实时位置
        self.odometry_broadcaster = TransformBroadcaster(self)
        # 静态坐标广播器：广播机器人内部固定的组件位置，如 base_footprint -> base_link -> laser_link
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)


        # 定时器：每 0.1s (10Hz) 执行一次里程计发布
        self.create_timer(0.1, self.publish_odom)

        # 订阅者：接收键盘控制或导航算法发出的速度指令
        self.key_control_sub = self.create_subscription(Twist, '/key_control', self.key_control_callback, 10)
        self.cmd_vel_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)

        # --- 2. 坐标系与位姿参数 ---
        # map -> odom -> base_footprint -> base_link -> laser_link
        self.odomframe_id = 'odom'
        self.basefootframe_id = 'base_footprint'
        self.baseframe_id = 'base_link'
        self.laserframe_id = 'laser_link'
        self.pos_x = 0.0      # 累计 X 坐标 (单位：内部数值)
        self.pos_y = 0.0      # 累计 Y 坐标
        self.v_x = 0.0        # 线速度
        self.v_z = 0.0        # 角速度
        self.angle = 0.0      # 累计航向角 (弧度)
        
        self.gyroz = 0.0      # 底盘回传的陀螺仪 Z 轴角速度
        self.left_speed = 0.0 # 左轮实时速度
        self.right_speed = 0.0# 右轮实时速度
        self.target_speed = 0.0 # 目标线速度
        self.target_angle = 0.0 # 目标角速度
        
        self.current_time = 0.0
        self.last_time = self.get_clock().now()
        
        # --- 3. 硬件通讯初始化 ---
        try:
            self.serial_port = serial.Serial(port, baudrate, timeout=0.001)
            self.get_logger().info('串口已打开: {}'.format(port))
        except:
            self.get_logger().error('串口打开失败: {}'.format(port))
            self.serial_port = None
        
        # 发布机器人固有的物理连接关系 (如雷达相对于底盘的位置)
        self.publish_static_tf()
        
        # 启动独立线程：负责与单片机进行高频串口收发，避免阻塞 ROS 主循环
        self.car_thread = threading.Thread(target=self.car_loop)
        self.car_thread.start()   

    def publish_static_tf(self):
        """发布机器人固定的硬件连接关系（静态变换）"""
        # base_footprint(地面投影中心) -> base_link(机器人中心)
        basefoot_to_base = TransformStamped()
        basefoot_to_base.header.stamp = self.get_clock().now().to_msg()
        basefoot_to_base.header.frame_id = self.basefootframe_id
        basefoot_to_base.child_frame_id = self.baseframe_id
        basefoot_to_base.transform.translation.x = 0.0
        basefoot_to_base.transform.translation.y = 0.0
        basefoot_to_base.transform.translation.z = 0.043# 机器人中心离地高度 4.3cm
        basefoot_to_base.transform.rotation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        
        # base_link -> laser_link(雷达中心)
        base_to_laser = TransformStamped() 
        base_to_laser.header.stamp = self.get_clock().now().to_msg()
        base_to_laser.header.frame_id = self.baseframe_id 
        base_to_laser.child_frame_id = self.laserframe_id  
        base_to_laser.transform.translation.x = 0.057# 雷达安装在中心前方 5.7cm
        base_to_laser.transform.translation.y = 0.0  
        base_to_laser.transform.translation.z = 0.0745# 雷达高度 7.45cm
        q = quaternion_from_euler(0, 0, 0)  # 雷达无旋转偏移
        base_to_laser.transform.rotation = Quaternion(
            x=q[0], y=q[1], z=q[2], w=q[3]
        )

        self.static_tf_broadcaster.sendTransform(basefoot_to_base)
        self.static_tf_broadcaster.sendTransform(base_to_laser)
        self.get_logger().info('已发布静态TF: base_footprint → base_link → laser_link') 
    
    def key_control_callback(self, msg):
        """键盘控制回调，直接赋值"""
        self.target_speed = msg.linear.x
        self.target_angle = msg.angular.z
        
    def cmd_vel_callback(self, msg):
        """
        导航控制回调，包含限幅逻辑：
        ROS 坐标系中左转为正，若底盘定义不同，此处可能需要对角速度取反
        """
        self.target_speed = msg.linear.x
        self.target_angle = -msg.angular.z 
        
        # 安全限幅：限制最大线速度 0.5m/s，且过滤极小的无效指令
        if self.target_speed > 0:
            if self.target_speed > 0.5: 
                self.target_speed = 0.5
            elif self.target_speed < 0.2:
                self.target_speed = 0.2
        elif self.target_speed < 0:
            if self.target_speed < -0.5:
                self.target_speed = -0.5
            elif  self.target_speed > -0.2:
                self.target_speed = -0.2
        else:
            self.target_speed = 0 
            
    def car_loop(self):
        """串口收发主循环（运行在独立线程）"""
        while rclpy.ok():
            if self.serial_port:
                # 1. 向下位机发送控制指令
                message = '(x={},z={})\r\n'.format(self.target_speed, self.target_angle)
                self.serial_port.write(message.encode('utf-8'))
                
                # 2. 读取下位机反馈数据
                if self.serial_port.in_waiting > 0:
                    raw_data = self.serial_port.readline().decode('utf-8').strip()
                    
                    # 协议解析：期望格式 (角速度,左轮速,右轮速)
                    if raw_data.startswith('(') and raw_data.endswith(')') and ',' in raw_data:
                        try:
                            content = raw_data[1:-1]  
                            gyroz_str, left_str, right_str = content.split(',')

                            self.gyroz = float(gyroz_str)
                            self.gyroz = -self.gyroz    # 陀螺仪 Z 轴数据取反（对齐 ROS 坐标系）
                            self.left_speed = float(left_str)
                            self.right_speed = float(right_str)

                            # 调试用（正式使用时可以注释掉）
                            # self.get_logger().info(
                            #     f"串口数据 - gyroz: {self.gyroz}, left: {self.left_speed}, right: {self.right_speed}",
                            #     throttle_duration_sec=0.5  # 每0.5秒最多打印一次
                            # )
                            
                        except ValueError as e:
                            self.get_logger().error(f"整数转换错误: {raw_data} - {e}")
                        except Exception as e:
                            self.get_logger().error(f"数据处理异常: {raw_data} - {e}")
            
            time.sleep(0.005)   # 200Hz 的通讯频率

    def publish_odom(self):
        """里程计解算与发布（定时器触发）"""
        self.current_time = self.get_clock().now()
        dt = (self.current_time - self.last_time).nanoseconds * 1e-9 # 计算两次解算之间的时间差
        # 计算平均位移量（此处 self.left_speed/right_speed 可能是单位时间内位移增量）
        d = (self.left_speed + self.right_speed) / 2
        
        # 1. 航向角解算：基于陀螺仪积分，设置 0.1 的死区过滤噪声漂移
        if abs(self.gyroz) > 0.1:
            self.angle += self.gyroz * dt  
            self.angle = math.atan2(math.sin(self.angle), math.cos(self.angle))  # 限制在[-π, π]
        # 2. 坐标解算：基于三角函数将位移分解到 X 和 Y 轴
        self.pos_x += d * math.cos(self.angle) 
        self.pos_y += d * math.sin(self.angle)
        # 3. 速度解算
        self.v_x = d / dt if dt > 0 else 0
        self.v_z = self.gyroz if abs(self.gyroz) > 0.1 else 0
        
        self.last_time = self.current_time
        
        # 调试用（正式使用时可以注释掉）
        # self.get_logger().info(f"Odometry - X: {self.pos_x / 66.6 :.3f} m, Y: {self.pos_y / 66.6 :.3f} m, Angle: {self.angle:.3f} rad",throttle_duration_sec=0.5)   
        
        # 创建并发布里程计消息
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self.odomframe_id
        odom.child_frame_id = self.basefootframe_id       
        
        # 填充位姿信息（需要将欧拉角转为四元数）
        quaternion = quaternion_from_euler(0, 0, self.angle)  
        odom.pose.pose.position.x = float(self.pos_x) / 66.6# 66.6 为编码器脉冲到米的缩放系数
        odom.pose.pose.position.y = float(self.pos_y) / 66.6
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = quaternion[0]
        odom.pose.pose.orientation.y = quaternion[1]
        odom.pose.pose.orientation.z = quaternion[2]
        odom.pose.pose.orientation.w = quaternion[3]
        
        # 填充速度信息
        odom.twist.twist.linear.x = float(self.v_x)
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = float(self.v_z)
        
        self.odometry_pub.publish(odom) 
        # 5. 发布动态 TF 变换：odom -> base_footprint
        transform = TransformStamped()
        transform.header.stamp = odom.header.stamp
        transform.header.frame_id = self.odomframe_id
        transform.child_frame_id = self.basefootframe_id
        transform.transform.translation.x = self.pos_x / 66.6
        transform.transform.translation.y = self.pos_y / 66.6
        transform.transform.rotation = Quaternion(
            x=quaternion[0],
            y=quaternion[1],
            z=quaternion[2],
            w=quaternion[3]
        ) 
        self.odometry_broadcaster.sendTransform(transform)   

def main(args=None):
    rclpy.init(args=args)           # 初始化rclpy
    node = CarNode("car_node")      # 新建一个节点
    try:
        rclpy.spin(node)            # 保持节点运行，检测是否收到退出指令（Ctrl+C）
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()        # 关闭rclpy