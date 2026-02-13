import rclpy
from rclpy.node import Node
from dynamixel_sdk import *
from sensor_msgs.msg import JointState
import math
from src.initial import read_and_set_offsets
from src.dynamixel import DXL_VALUE
from src.config import Config


class MultiDynamixelReader(Node):
    def __init__(self):
        super().__init__('multi_dynamixel_reader')
        self.dxl = DXL_VALUE
        self.cfg = Config

        # 우선 로봇의 state를 먼저 받아서 offste으로 설정하기
        self.temp_data = None
        sub = self.create_subscription(JointState, 'robot_state_action', self._temp_callback, 10)
        print("robot_state_action 토픽 대기중...")
        while rclpy.ok() and self.temp_data is None:
            rclpy.spin_once(self)
        self.destroy_subscription(sub)

        #offset 설정 함수
        read_and_set_offsets(list(self.temp_data.position))
        self.prev_teleop_state = self.temp_data.position

        print("Press Enter to continue.")
        input()

        self.portHandler = PortHandler(self.cfg.TELEOP_PORT)
        self.packetHandler = PacketHandler(self.dxl.PROTOCOL_VERSION)
        self.publisher_radian = self.create_publisher(JointState, 'teleop_joint_state', 10)

        if self.portHandler.openPort():
            self.get_logger().info("Succeeded to open the port!")
        else:
            self.get_logger().error("Failed to open the port!")
            self.destroy_node()
            rclpy.shutdown()
            return

        if self.portHandler.setBaudRate(self.dxl.BAUDRATE):
            self.get_logger().info("Succeeded to change the baudrate!")
        else:
            self.get_logger().error("Failed to change the baudrate!")
            self.destroy_node()
            rclpy.shutdown()
            return

        self.enable_gripper_torque_and_zero_goal(7)

        self.groupSyncRead = GroupSyncRead(
            self.portHandler,
            self.packetHandler,
            self.dxl.PRESENT_POSITION,
            self.dxl.LEN_PRESENT_POSITION
        )

        for dxl_id in self.cfg.DXL_IDS:
            if not self.groupSyncRead.addParam(dxl_id):
                self.get_logger().error(f"[ID:{dxl_id}] groupSyncRead addParam failed")
                rclpy.shutdown()
                return

        self.timer = self.create_timer(0.05, self.read_positions)

    #----------------------------------------------------------------------------------------
    # 실제 토픽 쏴주는 파트(콜백)
    #----------------------------------------------------------------------------------------
    def read_positions(self):
        dxl_comm_result = self.groupSyncRead.txRxPacket()

        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().warn(f"{self.packetHandler.getTxRxResult(dxl_comm_result)}")
            return

        current_positions = []
        motor_encoder_position = []
        read_success = True

        for dxl_id in self.cfg.DXL_IDS:
            if self.groupSyncRead.isAvailable(dxl_id,self.dxl.PRESENT_POSITION,self.dxl.LEN_PRESENT_POSITION):
                # 데이터 가져오기 (getData)
                position = self.groupSyncRead.getData(dxl_id, self.dxl.PRESENT_POSITION,self.dxl.LEN_PRESENT_POSITION)

                if position > 0x7FFFFFFF:
                    position -= 0x100000000

                #여기서 조인트 라디안으로 매핑 Pulse to Radian
                motor_encoder_position.append(position)
                angle_rad = position * (2 * math.pi) / 4095.0
                current_positions.append(angle_rad)
            else:
                self.get_logger().warn(f"[ID:{dxl_id}] data not available")
                read_success = False
                break

        if not self.safety_check(current_positions):
            self.get_logger().error("!!!! SAFETY CHECK FAILED: JOINT JUMP DETECTED !!!!")
            self.get_logger().error("Shutting down the node immediately for safety.")
            rclpy.shutdown()
            sys.exit(1)

        if read_success:
            self.prev_teleop_state  = current_positions
            js_msg = JointState()
            js_msg.header.stamp = self.get_clock().now().to_msg()
            js_msg.name = self.cfg.JOINT_NAMES
            js_msg.position = current_positions
            self.publisher_radian.publish(js_msg)

    #----------------------------------------------------------------------------------------
    # 안전장치 이전의 조인트값과의 차이를 비교(속도값)
    #----------------------------------------------------------------------------------------
    def safety_check(self, current_positions):
        prev_state = self.prev_teleop_state[:6]
        current_positions = current_positions[:6]
        deltas = [abs(curr - prev) for curr, prev in zip(current_positions, prev_state)]
        if max(deltas[:3]) > self.cfg.BASE_THRES or max(deltas[3:6]) > self.cfg.WRIST_THRES:
            return False
        else:
            return True

    #----------------------------------------------------------------------------------------
    # 그리퍼 파트의 토크와 제로값 결정
    #----------------------------------------------------------------------------------------
    def enable_gripper_torque_and_zero_goal(self, dxl_id):

        ##게인 데이터 보내주기
        p_gain_data = (self.dxl.P_GAIN_VALUE).to_bytes(self.dxl.LEN_P_GAIN, 'little')
        dxl_comm_result, dxl_error = self.packetHandler.writeTxRx(
            self.portHandler, dxl_id,self.dxl.POSITION_P_GAIN, self.dxl.LEN_P_GAIN, p_gain_data
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f"FATAL: ID {dxl_id} P Gain 설정 실패: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
            rclpy.shutdown(); sys.exit(1)

        self.get_logger().info(f"SUCCESS: ID {dxl_id} P Gain을 {self.dxl.P_GAIN_VALUE}로 설정 완료.")

        ## 토크값 enable로 활성화 해주기
        enable_data = (self.dxl.TORQUE_ENABLE_VALUE).to_bytes(1, 'little')
        dxl_comm_result, dxl_error = self.packetHandler.writeTxRx(
            self.portHandler, dxl_id, self.dxl.TORQUE_ENABLE, 1, enable_data
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f"FATAL: ID {dxl_id} 토크 활성화 실패: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
            rclpy.shutdown(); sys.exit(1) # sys import 필요

        self.get_logger().info(f"SUCCESS: ID {dxl_id} 토크 활성화 완료.")

        ## 목표 포지션을 0으로 설정해서 0으로 보내주기
        goal_data = (self.dxl.GRIPPER_GOAL_POS_VALUE).to_bytes(self.dxl.LEN_PRESENT_POSITION, 'little', signed=True)
        dxl_comm_result, dxl_error = self.packetHandler.writeTxRx(
            self.portHandler, dxl_id,self.dxl.GOAL_POSITION,  self.dxl.LEN_PRESENT_POSITION, goal_data
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f"FATAL: ID {dxl_id} Goal Position 0 설정 실패: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
            rclpy.shutdown(); sys.exit(1)

        self.get_logger().info(f"SUCCESS: ID {dxl_id} Goal Position을 0으로 설정 완료.")

    def _temp_callback(self, msg):
        self.temp_data = msg

    def on_shutdown(self):
        self.groupSyncRead.clearParam()
        self.portHandler.closePort()
        self.get_logger().info("Port closed.")


def main(args=None):
    rclpy.init(args=args)
    node = MultiDynamixelReader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.on_shutdown()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()