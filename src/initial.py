from dynamixel_sdk import *
import sys
import math
from src.config import Config
from src.dynamixel import DXL_VALUE

#----------------------------------------------------------------------------------------
# 현재의 로봇 관절 데이터를 받아서 Offset 설정하기
#----------------------------------------------------------------------------------------
def read_and_set_offsets(state):
    cfg = Config
    dxl = DXL_VALUE

    portHandler = PortHandler(cfg.TELEOP_PORT)
    packetHandler = PacketHandler(dxl.PROTOCOL_VERSION)
    groupSyncRead = GroupSyncRead(portHandler, packetHandler, dxl.PRESENT_POSITION, dxl.LEN_PRESENT_POSITION)


    if not portHandler.openPort():
        print("ERROR: 포트 열기 실패!")
        sys.exit(1)
    if not portHandler.setBaudRate(dxl.BAUDRATE):
        print("ERROR: 통신 속도 설정 실패!")
        portHandler.closePort()
        sys.exit(1)

    #이거 0으로 설정하는 이유가 기존의값에 더해서 누적해서 쌓이는게 생김
    reset_value = (0).to_bytes(dxl.LEN_PRESENT_POSITION, 'little', signed=True)
    groupSyncWrite = GroupSyncWrite(portHandler, packetHandler, dxl.HOMING_OFFSET, dxl.LEN_PRESENT_POSITION)

    for dxl_id in cfg.DXL_IDS:
        if not groupSyncWrite.addParam(dxl_id, reset_value):
            print(f"FATAL: [ID:{dxl_id}] Offset 0 설정 실패!")
            groupSyncWrite.clearParam()
            portHandler.closePort()
            sys.exit(1)

    comm_result = groupSyncWrite.txPacket()
    groupSyncWrite.clearParam()

    if comm_result != COMM_SUCCESS:
        print(f"WARNING: Offset 0으로 초기화 통신 오류 발생. ({packetHandler.getTxRxResult(comm_result)})")
    else:
        print("SUCCESS: Homing Offset initialization")

    for dxl_id in cfg.DXL_IDS:
        if not groupSyncRead.addParam(dxl_id):
            print(f"ERROR: [ID:{dxl_id}] SyncRead 등록 실패")
            portHandler.closePort()
            sys.exit(1)
    dxl_comm_result = groupSyncRead.txRxPacket()

    if dxl_comm_result != COMM_SUCCESS:
        print(f"ERROR: 위치 읽기 통신 실패 ({packetHandler.getTxRxResult(dxl_comm_result)})")
        groupSyncRead.clearParam()
        portHandler.closePort()
        sys.exit(1)

    positions_data = {}
    success_count = 0
    read_success_flag = True

    for dxl_id in cfg.DXL_IDS:
        if groupSyncRead.isAvailable(dxl_id, dxl.PRESENT_POSITION, dxl.LEN_PRESENT_POSITION):
            position = groupSyncRead.getData(dxl_id, dxl.PRESENT_POSITION, dxl.LEN_PRESENT_POSITION)

            # 음수 변환 처리
            if position > 0x7FFFFFFF:
                position -= 0x100000000

            positions_data[f"joint_{dxl_id}_pos"] = position
            success_count += 1

        else:
            print(f"FATAL: [ID:{dxl_id}] 데이터 읽기 실패. Offset 설정 중단.")
            read_success_flag = False
            break
    groupSyncRead.clearParam()

    if read_success_flag:

        groupSyncWrite = GroupSyncWrite(portHandler, packetHandler, dxl.HOMING_OFFSET, dxl.LEN_PRESENT_POSITION)

        for dxl_id in cfg.DXL_IDS:

            robot_angle_deg = state[dxl_id - 1] / (2 * math.pi) * 4095
            dxl_current_deg = positions_data[f"joint_{dxl_id}_pos"]
            if dxl_id == 3:
                offset_value_deg = int(round(-robot_angle_deg + dxl_current_deg))
            else:
                offset_value_deg = int(round(robot_angle_deg - dxl_current_deg))

            param_data = offset_value_deg.to_bytes(dxl.LEN_PRESENT_POSITION, 'little', signed=True)

            if not groupSyncWrite.addParam(dxl_id, param_data):
                print(f"FATAL: [ID:{dxl_id}] SyncWrite 파라미터 추가 실패!")
                groupSyncWrite.clearParam()
                portHandler.closePort()
                sys.exit(1)

        comm_result = groupSyncWrite.txPacket()
        groupSyncWrite.clearParam()

        if comm_result != COMM_SUCCESS:
            print(f"FATAL: Offset 기록 실패: {packetHandler.getTxRxResult(comm_result)}")
        else:
            print("!!! SUCCESS: Homing Offset 기록 완료 !!!")

    else:
        # 읽기 실패 시 경고
        print("\nFAIL: 일부 모터 데이터 읽기 실패로 Offset 설정을 건너뜁니다.")


    portHandler.closePort()


if __name__ == '__main__':

    read_and_set_offsets()