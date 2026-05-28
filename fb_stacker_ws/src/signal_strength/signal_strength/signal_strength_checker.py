import rclpy

from rclpy.node import Node

from std_msgs.msg import String
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy
import subprocess


class WifiSignalStrengthPublisher(Node):

    def __init__(self):

        super().__init__('wifi_signal_strength_publisher')
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=10)
        qos.reliability = QoSReliabilityPolicy.BEST_EFFORT
        self.publisher_1 = self.create_publisher(String, 'wifi_signal_quality', qos)

        self.publisher_2=self.create_publisher(String,'wifi_signal_level',qos)

        self.timer_1 = self.create_timer(1.0, self.publish_wifi_signal_quality)

        self.timer_2 = self.create_timer(1.0, self.publish_wifi_signal_level)

 

    def publish_wifi_signal_quality(self):

        # Execute system command to retrieve WiFi signal strength

        command = 'iwconfig wlp4s0 | grep -i signal'

        process = subprocess.Popen(command, shell=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)

        output, _ = process.communicate()

        # signal_strength = int(output.strip().decode('utf-8'))

        s=str(output)


        # Publish the signal strength

        msg = String()

        msg.data = s[12:30]

        self.publisher_1.publish(msg)

     

    def publish_wifi_signal_level(self):

        # Execute system command to retrieve WiFi signal strength

        command = 'iwconfig wlp4s0 | grep -i signal'

        process = subprocess.Popen(command, shell=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)

        output, _ = process.communicate()

        # signal_strength = int(output.strip().decode('utf-8'))

        s=str(output)


        msg = String()

        msg.data = s[31:]

        self.publisher_2.publish(msg)    





def main(args=None):

    rclpy.init(args=args)

 

    wifi_signal_strength_publisher = WifiSignalStrengthPublisher()

 

    rclpy.spin(wifi_signal_strength_publisher)

 

    wifi_signal_strength_publisher.destroy_node()

    rclpy.shutdown()





if __name__ == '__main__':

    main()

 