# STM32F103C8T6 四向 VL53L0X 采集板固件（GCC 工程）

本目录为四向 ToF 测距采集板的完整 STM32F103C8T6 固件工程，使用 `arm-none-eabi-gcc` 在 Linux（含 Orange Pi 5 Plus ARM64）下直接编译与烧录，串口输出协议与 ROS1 节点 `tof_velocity_guard/src/serial_range_node.cpp` 完全一致。

## 1. 目录结构

- `App/`：主采集状态机（`main.c`）、板级外设驱动（`board.c/.h`）、`$TOF1` 串口帧编码与 CRC16（`frame.c/.h`）、VL53L0X 平台移植层（`vl53l0x_platform.c/.h`）
- `Drivers/`：CMSIS（含 GNU 启动文件 `startup_stm32f10x_md.s`）、STM32F10x 标准外设库 V3.5.0、ST VL53L0X API V1.0.2
- `hardware/`：采集板原理图（`SCH_Schematic1_2026-12-04.pdf`）
- `STM32F103C8Tx_FLASH.ld` & `Makefile`：STM32F103C8T6（64 KB Flash / 20 KB RAM）链接脚本与编译/烧录脚本
- `release/`：已编译好的成品烧录固件（`VL53L0X_Quad.bin` / `VL53L0X_Quad.hex`，可直接烧录）
- `build/`：本地编译中间产物目录（已由 `.gitignore` 忽略，不提交到 Git）

## 2. 硬件引脚定义（对应原理图 `SCH_Schematic1_2026-12-04.pdf`）

- 主控：`STM32F103C8T6`，外部 `8 MHz` 晶振（倍频至 `72 MHz`）
- 共享硬件 I2C1：`PB6`（SCL）、`PB7`（SDA），400 kHz
- 串口输出：`PA9`（USART1_TX）/ `PA10`（USART1_RX）→ 板载 `CH340N` → USB Type-C（`115200 8N1`）
- 调试下载口：`H7` 4P SWD 接口（`3.3V / GND / SWDIO(PA13) / SWCLK(PA14)`）；`BOOT0(Pin 44)` 经 `R34(10 kΩ)` 下拉至 GND

| 方向 | XSHUT 引脚 | GPIO1/INT 引脚 | 分配 7 位 I2C 地址 |
| :---: | :---: | :---: | :---: |
| 前（Front） | `PB12` | `PA0` | `0x30` |
| 后（Rear） | `PB13` | `PA1` | `0x31` |
| 左（Left） | `PB14` | `PA2` | `0x32` |
| 右（Right） | `PB15` | `PA3` | `0x33` |

## 3. 串口输出协议（`$TOF1`）

- 波特率 `115200`，`8N1`，每轮四向采样完成输出一行 ASCII 帧（约 30 Hz）：
  ```text
  $TOF1,<seq>,<t_ms>,<front_mm>,<front_status>,<rear_mm>,<rear_status>,<left_mm>,<left_status>,<right_mm>,<right_status>*<CRC16>\r\n
  ```
- 状态码定义：`0` = 有效测距，`1` = 传感器测距无效，`2` = 等待超时，`3` = 通道离线或 I2C 故障。
- 校验码：对 `$` 与 `*` 之间的内容计算 `CRC-16/CCITT-FALSE`（初值 `0xFFFF`，多项式 `0x1021`），4 位大写十六进制。

## 4. 编译与烧录（Orange Pi / Linux）

### 安装依赖（首次）
```bash
sudo apt-get install -y gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi stlink-tools openocd stm32flash
```

### 编译固件
```bash
cd ~/MyWorks/src/tof_velocity_guard/firmware
make -j8 release
# 一键编译并自动同步成品 VL53L0X_Quad.bin / .hex 到 release/（约 15 KB Flash / 4.4 KB RAM）
```

### 一键编译 + 同步 `release/` + 烧录
以下命令均会自动执行 **编译 → 搬移 `.bin/.hex` 到 `release/` → 烧录**：

- **方式一：ST-LINK SWD 烧录（推荐）**  
  将 ST-LINK 接到板子 `H7`（`3.3V / GND / SWDIO / SWCLK`），执行：
  ```bash
  make -C ~/MyWorks/src/tof_velocity_guard/firmware -j8 flash          # 编译 + 搬移 + st-flash 烧录并复位
  # 或
  make -C ~/MyWorks/src/tof_velocity_guard/firmware -j8 flash-openocd  # 编译 + 搬移 + OpenOCD 烧录并校验复位
  ```
- **方式二：USB-C 串口 ISP 烧录（无 ST-LINK 时备用）**  
  因原理图 `BOOT0` 默认经 `R34` 接地，需先用数据 Type-C 线连接电脑确认出现 `/dev/ttyUSB0`，再将 `R34` 靠 STM32 第 44 脚（`BOOT0`）一端临时搭接 `3.3V` 并按一下 `SW1` 复位进入 Bootloader，然后执行：
  ```bash
  make -C ~/MyWorks/src/tof_velocity_guard/firmware -j8 flash-uart     # 默认 /dev/ttyUSB0，可加 PORT=/dev/ttyUSB1
  ```
  烧录完成后撤掉 `BOOT0` 短接，再按一次 `SW1` 复位即正常运行。

## 5. 上电与 ROS1 联调验证

```bash
# 1. 直接查看原始串口帧（应持续输出 $TOF1,...*XXXX）
stty -F /dev/ttyUSB0 115200 raw -echo && cat /dev/ttyUSB0

# 2. 启动 ROS1 测距节点并查看四向话题
source /opt/ros/noetic/setup.bash && source ~/MyWorks/devel/setup.bash
roslaunch tof_velocity_guard serial_range.launch port:=/dev/ttyUSB0
```
