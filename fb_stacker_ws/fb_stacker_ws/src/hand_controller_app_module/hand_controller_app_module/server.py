import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from geometry_msgs.msg import Twist
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

from math import pi
from time import sleep

import os
import signal
import socket
import asyncio
from threading import Thread
import subprocess


class Hand_controller_node(Node):

    def __init__(self):
        super().__init__('hand_controller_app_module')
        qos_settings = QoSProfile(depth=10)
        qos_settings.reliability = QoSReliabilityPolicy.BEST_EFFORT

        # qos_profile = QoSProfile(
        #     reliability=QoSReliabilityPolicy.RELIABLE,
        #     durability=QoSDurabilityPolicy.VOLATILE,
        #     history=QoSHistoryPolicy.KEEP_LAST,
        #     depth=10
        # )
        
        self.pose_sub = self.create_subscription(PoseStamped, '/current_pose', self.current_pose_callback, qos_settings)
        self.pose_sub 
        self.vel_sub = self.create_subscription(Twist, '/byd/average_speed', self.current_vel_callback, qos_settings)
        self.vel_sub 
        self.bms_sub = self.create_subscription(String, '/bms', self.bms_callback, qos_settings)
        self.bms_sub


        self.current_pose, self.current_vel, self.battery_percentage, self.safety_status = None, None, None, None
        self.safety_state_publisher = self.create_publisher(String, '/safety_turnoff', 10)
        self.safety_state_sub = self.create_subscription(String, '/safety_turnoff', self.safety_turnoff_callback, 10)
        self.mode_state_publisher = self.create_publisher(String, '/state', 10)

        self.safe_control = True
        self.vel_publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        self.command_prefix = "source /opt/ros/humble/setup.bash && source $HOME/bopt_vs_ws/install/setup.bash && "
        self.wms_ip, self.wms_port = "192.168.68.71", 12345   

        tcp_server_thread = Thread(target=self.start_async_tcp_handler)
        udp_server_thread = Thread(target=self.start_async_udp_handler)
        tcp_server_thread.start()
        udp_server_thread.start()

    def safety_turnoff_callback(self, msg):
        self.safety_status = msg.data

    def bms_callback(self, msg):
        bms_data = msg.data.split(',')
        try:
            self.battery_percentage = float(bms_data[0].strip().split('=')[1].strip().replace('%', ''))
        except ValueError:
            self.battery_percentage = None

    
    async def handle_tcp_client(self,reader,writer):
        addr = writer.get_extra_info('peername')
        print(f"Connected by {addr}")
        
        try:
            byt = await reader.read(1024)
            # if len(byt): self.get_logger().info(byt.decode())
            recv_msg = byt.decode()
            if len(recv_msg): self.get_logger().info(recv_msg)
            if recv_msg[-1] == '\n': recv_msg = recv_msg[:-1] 
            self.get_logger().info(f"Received message: |{recv_msg}|")
            
            if recv_msg == "RC:permission=controller": 
                writer.write("RC:controller=grant".encode())
                self.get_logger().info(f"Successfully granted permission to client {addr} for controller!")
                await writer.drain()
            elif recv_msg == "HC:safe_control=true": 
                self.safe_control = True
                s = String()
                s.data = "TurnOn"
                self.safety_state_publisher.publish(s)
                writer.write(b"HC:safe_control=enabled")
                await writer.drain()
            elif recv_msg == "HC:safe_control=false": 
                self.safe_control = False
                s = String()
                s.data = "TurnOff"
                self.safety_state_publisher.publish(s)
                writer.write(b"HC:safe_control=disabled")
                await writer.drain()
            elif recv_msg == "TM:action=cancel_task":
                res = self.cancel_current_task()
                if res: writer.write("TM:cancel_task=done".encode())
                else: writer.write("TM:cancel_task=undone".encode())
                await writer.drain()
                # self.get_logger().info(f"Successfully granted permission to client {addr} for cancelling task!")
            elif recv_msg == "TM:action=fork_down":
                res = self.fork_down()
                if res: writer.write("TM:fork_down=done".encode())
                else: writer.write("TM:fork_down=undone".encode())
                await writer.drain()
                # self.get_logger().info(f"Successfully granted permission to client {addr} for fork down!")
            elif recv_msg == "TM:action=fork_up":
                res = self.fork_up()
                if res: writer.write("TM:fork_up=done".encode())
                else: writer.write("TM:fork_up=undone".encode())
                await writer.drain()
                # self.get_logger().info(f"Successfully granted permission to client {addr} for fork up!")
            elif recv_msg == "TM:action=move_buffer":
                res = self.move_to_buffer()
                if res: writer.write("TM:move_buffer=done".encode())
                else: writer.write("TM:move_buffer=undone".encode())
                await writer.drain()
                # self.get_logger().info(f"Successfully granted permission to client {addr} for moving to buffer area!")
            elif recv_msg == "TM:action=move_parking":
                res = self.move_to_parking()
                if res: writer.write("TM:move_parking=done".encode())
                else: writer.write("TM:move_parking=undone".encode())
                await writer.drain()
            elif recv_msg == "HC:get=battery_percentage":
                writer.write(f"HC:battery_percentage={self.battery_percentage}".encode())
                await writer.drain()
            elif recv_msg == "HC:get=safety_status":
                writer.write(f"HC:safety_status={self.safety_status}".encode())
                await writer.drain()
                # self.get_logger().info(f"Successfully granted permission to client {addr} for moving to parking area!")
        except Exception as e:
            print(f"Error: {e}")
        finally:
            writer.close()
            await writer.wait_closed()
            print(f"Connection closed with {addr}")        
            
 
 
    async def start_async_server(self,host,port):
        server = await asyncio.start_server(self.handle_tcp_client, host, port)
        addr = server.sockets[0].getsockname()
        print(f'Serving on {addr}')
 
        async with server:
            await server.serve_forever()
 
 
    def start_async_tcp_handler(self):
        HOST = '192.168.68.55'  # Server's IP address
        PORT = 5009        # Server's port
        asyncio.run(self.start_async_server(HOST, PORT))
        
        
        
        
    def start_async_udp_handler(self):
        HOST = '192.168.68.55'  # Server's IP address
        PORT = 5010
        
        logger = self.get_logger()
        publisher = self.vel_publisher


        try:
            asyncio.run(self.start_udp_server(HOST, PORT, logger, publisher))
        except KeyboardInterrupt:
            print("Server stopped manually.")
        except Exception as e:
            print(f"Server encountered an error: {e}")
 

    def current_pose_callback(self, pose_stamped):
        # self.get_logger().info(f'I hheard: "{msg.data}"')
        if self.current_pose is None: self.current_pose = [
            pose_stamped.pose.position.x, 
            pose_stamped.pose.position.y, 
            pose_stamped.pose.orientation.z, 
            pose_stamped.pose.orientation.w
        ]
        else: 
            self.current_pose[0] = pose_stamped.pose.position.x
            self.current_pose[1] = pose_stamped.pose.position.y
            self.current_pose[2] = pose_stamped.pose.orientation.z
            self.current_pose[3] = pose_stamped.pose.orientation.w
        
        
    

    def current_vel_callback(self, vel):
        if self.current_vel is None: 
            self.current_vel = [vel.linear.x, vel.angular.z]
        else: 
            self.current_vel[0], self.current_vel[1] = vel.linear.x, vel.angular.z



    def connection_made(self, transport):
        self.transport = transport

    def datagram_received(self, data, addr):
        try:
            message = data.decode()
            # self.logger.info(f"Received message from {addr}: |{message}|")

            if message.startswith("RC:JSval="):
                self.handle_rc_jsval(message)
            elif message == "VT:data=(spd,pos)":
                self.send_velocity_and_position(addr)

        except Exception as e:
            self.logger.error(f"Error handling data from {addr}: {e}")

        
    def handle_rc_jsval(self, message):
        twist = Twist()
        try:
            lx, az = map(float, message[10:-1].split(','))
            twist.linear.x, twist.angular.z = lx, az
            # if not self.safe_control:
            #     state = String()
            #     state.data = 'manual'
            #     self.state_publisher.publish(state)
            self.vel_publisher.publish(twist)
        except Exception as e:
            self.logger.error(f"Error processing RC:JSval: {e}")
            twist.linear.x = twist.angular.z = float(0)
            self.vel_publisher.publish(twist)
        

    def send_velocity_and_position(self, addr):
        try:
            response = f'VT:data=({(None,) * 2 if self.current_vel is None else tuple(self.current_vel)}, {(None,) * 4 if self.current_pose is None else tuple(self.current_pose)})'
            # print(f"res-(vel,pos): {response}")
            self.transport.sendto(response.encode(), addr)
        except Exception as e:
            self.logger.error(f"Error sending velocity and position to {addr}: {e}")


    async def start_udp_server(self, host, port, logger, publisher):
        loop = asyncio.get_running_loop()
                
        try:
            transport, _ = await loop.create_datagram_endpoint(
                lambda: self,
                local_addr=(host, port)
            )
            logger.info(f'Serving on {(host, port)}')

            try:
                await asyncio.Event().wait()  # Keeps the server running indefinitely
            except asyncio.CancelledError:
                logger.info("Server shutting down...")
                twist = Twist()
                twist.linear.x = twist.angular.z = 0
                publisher.publish(twist)
            finally:
                transport.close()
        except Exception as e:
            logger.error(f"Failed to start server on {host}:{port} - {e}")


    
    def send_data(self, message, retries=1, delay=3):
        """
        Attempt to send data to a specified IP and port with retries.

        Args:
        ip (str): The IP address of the host.
        port (int): The port number to connect to.
        message (bytes): The data to send.
        retries (int): Number of retries for the connection.
        delay (int): Delay between retries in seconds.

        Returns:
        str: The response from the server or an error message.
        """
        ip = self.wms_ip
        port = self.wms_port
        for attempt in range(retries):
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                    s.connect((ip, port))
                    s.sendall(message)
                    data = s.recv(1024).decode()
                    print(f"Received: {data}")
                    return data
            except socket.error as e:
                print(f"Attempt {attempt + 1} failed: {e}")
                sleep(delay)  # Delay between retries

        return False


    def cancel_current_task(self):
        try:
            res = subprocess.Popen('/usr/bin/bash -c "pgrep -f workflow_node"', shell=True, stdout=subprocess.PIPE)
            pids = [p[:-1].decode() if p[-1] == ord('\n') else p.decode() for p in res.stdout]
            print(pids)
            if not len(pids): 
                self.get_logger().warning(f"No task is currently running...")
                return False
            else:
                if len(pids) == 2:
                    commands = [f'kill -SIGINT {pids[1]}', f'kill -SIGTERM {pids[0]}']
                else: commands = [f'kill -SIGINT {pids[2]}', f'kill -SIGTERM {pids[1]}']
                for command in commands:
                    subprocess.run(f'/usr/bin/bash -c "{command}"', shell=True)
                ms = String()
                ms.data = 'manual'
                self.mode_state_publisher.publish(ms)
                ms.data = 'automatic'
                self.mode_state_publisher.publish(ms)
                
                # subprocess.Popen([f'/usr/bin/bash -c "{command}"' for command in commands], shell=True)
                return True
            # with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as wsock:
            #     wsock.connect((self.wms_ip, self.wms_port))
            #     wsock.send("cancel the task".encode())
            #     rmsg = wsock.recv(128).decode()
            #     self.get_logger().info(f"Resp: {rmsg}")
            #     if rmsg == "Task_cancel_status_updated": 
            #         pass
                    # if self.parking_process is None:
                    #     subprocess.Popen(commands, shell=True)
                    #     wsock.send("cancel the task".encode())
                    #     rmsg = wsock.recv(128).decode()
                    #     self.get_logger().info(f"Resp: {rmsg}")
                    #     if rmsg == "Task_cancel_status_updated": return True
                    # else:
                    #     os.killpg(os.getpgid(self.parking_process.pid), signal.SIGINT)
                    #     os.killpg(os.getpgid(self.parking_process.pid), signal.SIGTERM)
                    #     self.parking_process.wait()
                    #     self.parking_process = None
                    #     self.get_logger().info("killing parking...")
                    #     return True
                    
        except Exception as e:
            self.get_logger().warning(f"Unable to cancel the task... {e}")
        
        return False

                
    def move_to_parking(self):
        res1 = self.cancel_current_task()
        res2 = self.fork_down()
        print(f'res1: {res1}, res2: {res2}')
        try:
            # res = self.send_data("HC:moving_to_parking".encode())
            # command = "ros2 run load_transporter_node load_transporter_node_v7 parking"
            command = "ros2 run load_transporter_node load_transporter_node_v7t P2 parking"
            self.get_logger().info(f'send_to_parking: {command}')
            # self.parking_process = subprocess.Popen(command, shell=True, preexec_fn=os.setsid)
            Thread(target=lambda: subprocess.run(f'/usr/bin/bash -c "{self.command_prefix + command}"', shell=True)).start()
            print("Down__________________!")
            # with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as wsock:
            #     wsock.connect((self.wms_ip, self.wms_port))
            #     wsock.send("HC:moving_to_parking".encode())
            #if res: return True
            return True
                
        except Exception as e:
            self.get_logger().warning(f"Exception in moving to parling: {e}")
                    
        return False
    
    def move_to_buffer(self):
        return True
    

    
    def fork_down(self):
        res = False
        CAN_FORK_DOWN_MSG = 0x0000000000000100
        
        command = "ros2 service call /byd/send_command example_interfaces/srv/Command \"{command: 'down'}\""

        subprocess.Popen(command, shell=True)
        return True

    def fork_up(self):
        
        res = False
        CAN_FORK_UP_MSG = bytearray(b'\xfe\xff\x00d\x00\x01\x00\x00')  # 0x0000000000001000
        
        command = "ros2 service call /byd/send_command example_interfaces/srv/Command \"{command: 'up'}\""

        message_id=0x209
        subprocess.Popen(command, shell=True)
        return True
    
    

def main(args=None):
    rclpy.init(args=args)
    node = Hand_controller_node()
    # try:
    rclpy.spin(node)
    # except KeyboardInterrupt: pass
    # finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
