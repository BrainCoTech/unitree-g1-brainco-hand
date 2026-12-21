# ros2 humble stark controller

## RS-485 或 CAN 版本

### 下载依赖

```shell
# Download the matching SDK header and runtime library.
./download-lib.sh

# 下载完成后目录包含如下
ros2_stark_ws/dist
├── include/stark-sdk.h
└── shared/<platform>/libbc_stark_sdk.*
```

The controller compiles and links against this single downloaded SDK copy so
that the C header and runtime library cannot drift to different versions.

The downloader selects SDK **2.2.1** for Linux ARM64/x86_64, macOS
ARM64/x86_64 (universal), and Windows x64. Rerun `./download-lib.sh` and
clean/rebuild the workspace when upgrading an existing installation.

Each archive includes the matching header, shared library, and MIT license.
The Linux ARM64 archive's SHA-256 is
`f04c5558c982bc10c73137d5c263321e187791543e1db191d4e98f18f47fc77d`.

The SDK 2.2.1 Python wheel requires Python 3.9 or later. On a G1 with
Python 3.8, use the Linux ARM64 C library for the ROS 2 controller or a
`ctypes` integration.

Revo2Touch uses `STARK_HARDWARE_TYPE_REVO2_TOUCH` (`11`); the legacy value `4`
now identifies Revo1AdvancedTouch. The node uses the status-returning API to
log touch-enable failures. Success confirms the transport
operation, not sensor calibration or measurement accuracy.

### 启动控制器节点

```shell
cd ros2_stark_ws
chmod +x stark_serial_manager.sh # 给脚本执行权限
./stark_serial_manager.sh launch # 启动控制器节点
# ./stark_serial_manager.sh launch build # 如果需要编译
# ./stark_serial_manager.sh launch build clean # 如果需要编译并清理
```

### 重启开启另一个终端

```shell
cd ros2_stark_ws
./stark_serial_manager.sh # 测试发送位置控制命令
./stark_serial_manager.sh monitor  # 监控电机状态
./stark_serial_manager.sh monitor_touch  # 监控触觉状态
ros2 topic list # 查看话题列表
ros2 service list # 查看服务列表
ros2 param list # 查看参数列表
ros2 param get /stark_node port # 查看串口参数
ros2 topic info /set_motor_single_1 # 查看单个手指控制话题信息
# 发送单个手指位置控制命令
ros2 topic pub --once /set_motor_single_1 ros2_stark_msgs/msg/SetMotorSingle "{
  slave_id: 1,
  mode: 1,
  motor_id: 5,
  position: 100,
  speed: 0,
  current: 0,
  pwm: 0,
  duration: 0
}"
```

## ROS2 EtherCAT 版本

### 启动控制器节点 - EtherCAT 版本

```shell
ip link show # 检查网络接口
ethercat version # 检查 EtherCAT 版本
sudo systemctl enable ethercat # 启用 EtherCAT 主站
sudo systemctl restart ethercat # 重启 EtherCAT 主站
sudo systemctl status ethercat # 检查 EtherCAT 主站是否运行

journalctl -u ethercat.service -b # 查看 EtherCAT 运行日志
# 查看内核日志，排查 驱动层 / 网卡绑定 是否正常
dmesg | grep EtherCAT
dmesg | grep ec_

sudo ethercat slaves  # 检查是否有 EtherCAT 设备连接
sudo ethercat sdos # 检查 EtherCAT 设备的 SDO 信息
sudo ethercat pdos # 检查 EtherCAT 设备的 PDO 信息

# 读取固件版本
ethercat upload -t string -p 0 0x8000 0x11 # FW version
ethercat upload -t string -p 0 0x8000 0x12 # SN
ethercat upload -t string -p 0 0x8000 0x13 # Wrist FW version
ethercat upload -t string -p 0 0x8000 0x14 # Wrist SN

ethercat upload -t uint8 -p 0 0x8010 0x06 # Touch Sensor Vendor ID
ethercat upload -t string -p 0 0x8010 0x0D # Thumb Touch Sensor FW
ethercat upload -t string -p 0 0x8010 0x0E # Index Touch Sensor FW
ethercat upload -t string -p 0 0x8010 0x0F # Middle Touch Sensor FW
ethercat upload -t string -p 0 0x8010 0x10 # Ring Touch Sensor FW
ethercat upload -t string -p 0 0x8010 0x11 # Pinky Touch Sensor FW 

# 在OP模式下，读取关节信息
# echo "=== 读取所有关节数据 ==="
# echo "位置数据 (6x UINT16):"
ethercat upload -t raw -p 0 0x6000 0x01
ethercat upload -t raw -p 0 0x6000 0x01 | xxd -r -p | od -An -t u2 --endian=little -w2 | awk '{printf "关节位置%d: %d\n", NR, $1}'

# 在OP模式下，读取触觉信息
ethercat upload -t raw -p 0 0x6010 0x01
ethercat upload -t raw -p 0 0x6010 0x01 | xxd -r -p | od -An -t u2 --endian=little -w2 | awk '{printf "法向力%d: %d\n", NR, $1}'

cd ros2_stark_ws
chmod +x stark_ethercat_manager.sh # 给脚本执行权限
./stark_ethercat_manager.sh launch # 启动控制器节点
#./stark_ethercat_manager.sh launch build # 如果需要编译
#./stark_ethercat_manager.sh launch build clean # 如果需要编译并清理
```

### 重启开启另一个终端 - EtherCAT 版本

```shell
cd ros2_stark_ws
./stark_ethercat_manager.sh # 测试发送位置控制命令
./stark_ethercat_manager.sh monitor  # 监控左电机状态
./stark_ethercat_manager.sh monitor_right  # 监控右电机状态
./stark_ethercat_manager.sh touch   # 监控左触觉状态
./stark_ethercat_manager.sh touch_right  # 监控右触觉状态
```
