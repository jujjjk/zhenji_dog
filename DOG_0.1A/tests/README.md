# LZC2/2 shadow 核心

本目录 C harness 测试 `Core/Src/closed_loop.c`。配套主机实现和固定黄金向量在
`gym_dog/zhenji/jetson_motor_service/{closed_loop,tests}`；版本标识 `LZC2/2`，仅 shadow。
完整字节表、时序、状态机、验证记录和回退步骤在 `gym_dog/docs/closed_loop/`。

独立测试示例（从 DOG_0.1A 目录）：

```sh
gcc -std=c99 -O2 -Wall -Wextra -Werror -pedantic -ICore/Inc Core/Src/closed_loop.c tests/closed_loop_test.c -o closed_loop_test
./closed_loop_test
```

Keil target `DOG_0.1` 默认原模式，`BOARD_IS_A` 默认 0。仅在临时副本中编译台架入口：
Defines 增加 `CL_SHADOW_BENCH=1,BOARD_IS_A=1`（A）或 `CL_SHADOW_BENCH=1,BOARD_IS_A=0`（B）。
两个板号已编译链接通过，未烧录。

shadow 入口只统计模拟入队，不调用物理 CAN 发送，也不配置报告或使能电机。
`cl_port_boot_nonce` 和 `cl_port_clock_locked` 默认返回 0，使新会话/准备失败。
必须用真实板级实现提供复位唯一标识和测得的时钟健康，不能写固定值绕过检查。
SPI 软件 NSS 分帧、TIM2 到前台延迟、CAN TX 证据和共同保护尚未实机验证。
FAULT/DISARM 是此模拟核心的状态，不代表已实现物理安全停止。

保持用户原有 RTE 修改；不要使用整仓库 reset/clean 回退本次工作。
