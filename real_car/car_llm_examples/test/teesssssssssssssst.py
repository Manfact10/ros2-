import rclpy,time
from rclpy.node import Node
from std_msgs.msg import String

class StringPublisher(Node):
    def __init__(self):
        # 初始化节点，名称为"simple_string_publisher"
        super().__init__("simple_string_publisher")
        # 创建发布者：话题名"string_topic"，消息类型String，队列大小10
        self.publisher_ = self.create_publisher(String, "/chat_model/whichone", 10)
        self.publisher_2 = self.create_publisher(String, "/tts_node/tts_text", 10)
        # 定时器：每1秒发布一次消息（可修改0.5为其他频率，单位秒）
        # self.timer = self.create_timer(1.0, self.publish_string_msg)

        self.publish_string_msg()

    def publish_string_msg(self):
        # 构造String消息
        msg = String()
        # msg.data = f"未知,查看有什么水果"  
        # msg.data= f"追踪前方的人的头部，仅需要头部，不需要其他部分的坐标！！"  
        # msg.data= f"抓取前方整个黄色方块"  
        # msg.data= f"追踪前面的老虎"
        # msg.data= f"追踪前方绿色拱门"  
        # msg.data= f"抓取前方橙色的圆柱体"
        # msg.data= f"识别并抓取前方的螺丝刀的刀柄部分"  
        # msg.data= f"抓取红色的方块"  
        # msg.data= f"放置到红色的框中"  
        # msg.data= f"抓取青色的半圆柱" 
        # msg.data= f"抓取绿色的方块，然后放置到红色的框中"  
        # 发布消息
        self.publisher_.publish(msg)
        # 打印日志（终端可见，可选）
        self.get_logger().info(f"发布消息: {msg.data}")
        
        time.sleep(1.0)

        # msg.data= f"放置到蓝色的框中"  
        # self.publisher_.publish(msg)
        # self.get_logger().info(f"发布消息: {msg.data}")

        # msg = String()
        # msg.data = f"好的。"  # 可修改
        # self.publisher_2.publish(msg)

def main(args=None):
    # 初始化ROS 2
    rclpy.init(args=args)
    # 创建节点实例
    node = StringPublisher()
    # 运行节点（循环发布）
    rclpy.spin(node)
    # 关闭节点
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()