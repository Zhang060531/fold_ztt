# fold_ztt 用 ET16 + RF209S（W.BUS）替换 DT7 + DR16 教程

> 工程：`C:\Users\ztt\Desktop\fold_ztt\h7gimbal`
> 目标：把原来接在 UART5（RX=PD2）上的 **大疆 DT7 + DR16 接收机**，换成 **天地飞 ET16 遥控器 + RF209S 接收机**，走 **W.BUS 协议**（兼容标准 S.BUS）。
> 结论：**只改 3 个文件**，其余控制逻辑（`Control_Task.c` / `Shoot_Task.c`）完全不用动。

---

## 0. 先搞清两件事（很重要）

### ① RF209S 是天地飞（WFLY），不是 RadioLink

RF209S 是天地飞（深圳市天地飞）的接收机，和 ET16 / ET16S / ET16Pro 配套。
它有好几种输出模式，**必须手动切到 W.BUS 模式**：

- **W.BUS**：兼容标准 S.BUS，2048 分辨率 —— **我们要用的就是这个**
- **W.BUS2**：非标准 S.BUS，频率不同，**不要用**
- **PPM**：8 通道
- **PWM**：9 通道

**切换方法**：接收机上有 SET 键，短按循环切换模式，看 LED 颜色：

| LED 颜色 | 模式 |
|---------|------|
| 绿色 | W.BUS ✅ |
| 蓝色 | PPM |
| 紫色 | PWM |

也可以进 ET16 遥控器的 **Linkage（联动）→ Receiver output（接收机输出）** 菜单里改。
**确认接收机 LED 是绿色再往下做。**

### ② 协议差异一览（为什么必须改代码）

| | 大疆 DR16（现在） | W.BUS / 标准 S.BUS（要换成） |
|---|---|---|
| 波特率 | 100000 | 100000 |
| 帧格式 | 8 数据位 + 偶校验 + 2 停止位 | 8 数据位 + 偶校验 + 2 停止位（**一样**）|
| 信号电平 | 不反相（TTL 电平）| **反相**（标准 S.BUS 是反相的）|
| 一帧字节数 | **18** | **25** |
| 通道数 | 4 通道 + 2 拨杆 + 鼠标 + 键盘 | **16 个通道**（每个 11bit）|
| 帧头 | 无（第 0 字节直接是通道数据）| **第 0 字节 = 0x0F** |

关键结论：
1. 波特率和帧格式（8E2）**已经是现成的**，不用改 UART 配置。
2. 帧长要从 18 改成 25。
3. 解析函数要整个重写（DR16 是 18 字节自定义格式，S.BUS 是 25 字节标准格式）。
4. **信号反相**：DR16 是不反相，S.BUS 是反相，所以要加一个「反相」处理（软件就能做，见第 3 步）。

---

## 1. 硬件接线

RF209S 的 W.BUS 信号线，接到原来 DR16 接的那根线上（UART5 RX = **PD2**）：

```
RF209S  VCC  →  5V
RF209S  GND  →  GND
RF209S  W.BUS(S.BUS)信号  →  PD2  (UART5_RX)
```

> 反相不用动硬件，软件就能反（STM32H7 的串口硬件支持反相接收），见第 3 步。

---

## 2. 改动 1：帧长 18 → 25

文件：`h7gimbal/Components/Device/Inc/Remote_Control.h`，第 **58** 行。

改前：
```c
#define SBUS_RX_BUF_NUM		18u
```

改后：
```c
#define SBUS_RX_BUF_NUM		25u
```

> 这一个宏被 `Remote_Control.c` 的缓冲数组、`bsp_uart.c` 的 DMA 长度和判断全都引用，改这一处就全跟着变了，不用别处再找。

---

## 3. 改动 2：串口反相（W.BUS 是反相信号）

文件：`h7gimbal/BSP/Src/bsp_uart.c`，第 **91~92** 行之间插入一行。

原代码（第 91~92 行）：
```c
		//USART3 Init（注：这里实际初始化的是 USART5，接 SBUS 遥控接收机）
		 USART_RxDMA_MultiBuffer_Init(&huart5,(uint32_t *)SBUS_MultiRx_Buf[0],(uint32_t *)SBUS_MultiRx_Buf[1],SBUS_RX_BUF_NUM);
```

改成：
```c
		//USART3 Init（注：这里实际初始化的是 USART5，接 SBUS 遥控接收机）
		 /* W.BUS(S.BUS) 信号是反相的。STM32H7 的串口硬件自带反相接收，开 RXINV 即可，不用外接反相电路。
		  * 若开 RXINV 后收不到数据，把这一行删掉试试（有些接收机输出的是不反相的 S.BUS）。 */
		 huart5.Instance->CR2 |= USART_CR2_RXINV;
		 USART_RxDMA_MultiBuffer_Init(&huart5,(uint32_t *)SBUS_MultiRx_Buf[0],(uint32_t *)SBUS_MultiRx_Buf[1],SBUS_RX_BUF_NUM);
```

> 这一行要放在 `HAL_UART_Init()` 之后（`BSP_USART_Init` 本来就在 `MX_UART5_Init` 之后被调用，顺序没问题）。

---

## 4. 改动 3：重写解析函数

文件：`h7gimbal/Components/Device/Src/Remote_Control.c`

### 4.1 先加一个「3 段开关 → 1/2/3」的小工具函数

在 `SBUS_TO_RC` 函数**前面**（约第 64 行的注释块之后、第 65 行函数之前）插入：

```c
/**
  * @brief  把 SBUS 某个通道的值，归类成 3 段开关的 1/2/3
  * @param  val: 该通道原始 11bit 值（0~2047）
  * @retval 1=上  2=下  3=中  （和原来 DT7 拨杆的约定一致）
  * @note   3 段开关典型值：上≈2047、中≈1024、下≈0。
  *         阈值留了余量（>1600 算上，<400 算下）。如果你的开关方向反了，
  *         把下面 return 1 和 return 2 对调即可。
  */
static uint8_t SBUS_SwitchPos(uint16_t val)
{
    if (val > 1600)      return 1;   // 上
    else if (val < 400)  return 2;   // 下
    else                 return 3;   // 中
}
```

### 4.2 把整个 `SBUS_TO_RC` 函数（第 65~109 行）替换成下面这段

```c
void SBUS_TO_RC(volatile const uint8_t *sbus_buf, Remote_Info_Typedef  *remote_ctrl)
{
    if (sbus_buf == NULL || remote_ctrl == NULL) return;

    /* 帧头校验：标准 S.BUS 第 0 字节必须是 0x0F，不是就丢弃（防止把噪声当帧） */
    if (sbus_buf[0] != 0x0F) return;

    /* ===== 标准 S.BUS：16 个通道，每通道 11bit，从 buf[1] 开始紧密拼接 =====
     * 逐通道跨字节取 11bit，得到 0~2047 的原始值。 */
    uint16_t ch[16];
    ch[0]  = ((sbus_buf[1]       | sbus_buf[2] << 8)                         & 0x07FF);
    ch[1]  = ((sbus_buf[2] >> 3  | sbus_buf[3] << 5)                         & 0x07FF);
    ch[2]  = ((sbus_buf[3] >> 6  | sbus_buf[4] << 2 | sbus_buf[5] << 10)     & 0x07FF);
    ch[3]  = ((sbus_buf[5] >> 1  | sbus_buf[6] << 7)                         & 0x07FF);
    ch[4]  = ((sbus_buf[6] >> 4  | sbus_buf[7] << 4)                         & 0x07FF);
    ch[5]  = ((sbus_buf[7] >> 7  | sbus_buf[8] << 1 | sbus_buf[9] << 9)      & 0x07FF);
    ch[6]  = ((sbus_buf[9] >> 2  | sbus_buf[10] << 6)                        & 0x07FF);
    ch[7]  = ((sbus_buf[10] >> 5 | sbus_buf[11] << 3)                        & 0x07FF);
    ch[8]  = ((sbus_buf[12]      | sbus_buf[13] << 8)                        & 0x07FF);
    ch[9]  = ((sbus_buf[13] >> 3 | sbus_buf[14] << 5)                        & 0x07FF);
    ch[10] = ((sbus_buf[14] >> 6 | sbus_buf[15] << 2 | sbus_buf[16] << 10)   & 0x07FF);
    ch[11] = ((sbus_buf[16] >> 1 | sbus_buf[17] << 7)                        & 0x07FF);
    ch[12] = ((sbus_buf[17] >> 4 | sbus_buf[18] << 4)                        & 0x07FF);
    ch[13] = ((sbus_buf[18] >> 7 | sbus_buf[19] << 1 | sbus_buf[20] << 9)    & 0x07FF);
    ch[14] = ((sbus_buf[20] >> 2 | sbus_buf[21] << 6)                        & 0x07FF);
    ch[15] = ((sbus_buf[21] >> 5 | sbus_buf[22] << 3)                        & 0x07FF);

    /* ===== 通道映射：把 ET16 的通道塞进原来 remote_ctrl.rc 里 =====
     * ET16 默认（美国手 Mode2）：
     *   CH1 = 右摇杆左右   CH2 = 右摇杆上下   CH3 = 左摇杆上下   CH4 = 左摇杆左右
     * 原来的 DT7 定义是：
     *   ch[0]=yaw(右左右)  ch[1]=pitch(右上下)  ch[2]=左右平移  ch[3]=前后平移  ch[4]=拨弹轮
     * 所以：SBUS CH1→ch[0]，CH2→ch[1]，CH4→ch[2]，CH3→ch[3]（注意 3/4 对调）。 */
    remote_ctrl->rc.ch[0] = (int16_t)ch[0] - 1024;   // CH1 右摇杆左右 → yaw
    remote_ctrl->rc.ch[1] = (int16_t)ch[1] - 1024;   // CH2 右摇杆上下 → pitch
    remote_ctrl->rc.ch[2] = (int16_t)ch[3] - 1024;   // CH4 左摇杆左右 → 底盘左右平移
    remote_ctrl->rc.ch[3] = (int16_t)ch[2] - 1024;   // CH3 左摇杆上下 → 底盘前后平移
    remote_ctrl->rc.ch[4] = (int16_t)ch[4] - 1024;   // CH5 → 拨弹轮(发射)，可接旋钮/开关

    /* ===== 拨杆：S.BUS 没有专门的拨杆位，拨杆就是高通道 =====
     * 这里假设 CH6 做左拨杆(s[0]=操作模式)，CH7 做右拨杆(s[1]=折叠/伸展)。
     * 如果你 ET16 上实际是别的通道，把下面 ch[5]/ch[6] 的序号改掉即可。 */
    remote_ctrl->rc.s[0] = SBUS_SwitchPos(ch[5]);   // 左拨杆 → 模式 (1小陀螺/3云底/2自瞄)
    remote_ctrl->rc.s[1] = SBUS_SwitchPos(ch[6]);   // 右拨杆 → 大pitch (1无力/3伸展/2收缩)

    /* ET16 没有鼠标/键盘，这些清零，避免读到旧值 */
    remote_ctrl->mouse.x = 0;
    remote_ctrl->mouse.y = 0;
    remote_ctrl->mouse.z = 0;
    remote_ctrl->mouse.press_l = 0;
    remote_ctrl->mouse.press_r = 0;
    remote_ctrl->key.v = 0;

    /* 掉线/失控检测：S.BUS 第 23 字节 flags，bit3=丢帧(0x08) bit2=failsafe(0x04)。
     * 只有这两个都没置位才认为这帧正常，重置在线计数；否则交给 Remote_Message_Moniter 判定掉线。 */
    if ((sbus_buf[23] & 0x0C) == 0)
    {
        remote_ctrl->online_cnt = 0xFAU;
        remote_ctrl->rc_lost = false;
    }
}
```

> `Remote_Message_Moniter()` 函数不用动，它照旧靠 `online_cnt` 递减来判断掉线。

---

## 5. 通道怎么对、开关方向怎么确认

改完上面 3 处先编译，烧进去。然后用 **Keil 的 Watch 窗口**（你已经会用）实时看这几个变量，边拨遥控器边确认：

| Watch 变量 | 拨哪个 | 期望现象 |
|-----------|--------|---------|
| `remote_ctrl.rc.ch[0]` | 右摇杆左右 | 左负右正（约 ±1000）|
| `remote_ctrl.rc.ch[1]` | 右摇杆上下 | 下负上正 |
| `remote_ctrl.rc.ch[2]` | 左摇杆左右 | 左负右正 |
| `remote_ctrl.rc.ch[3]` | 左摇杆上下 | 下负上正 |
| `remote_ctrl.rc.ch[4]` | 你当拨弹轮的旋钮/开关 | 拨动变化 |
| `remote_ctrl.rc.s[0]` | 你当「模式」的三段开关 | 1 / 3 / 2 三档 |
| `remote_ctrl.rc.s[1]` | 你当「折叠/伸展」的三段开关 | 1 / 3 / 2 三档 |

**如果某个变量不动 / 值对不上**，说明通道序号对错了。常见要改的地方：

1. **摇杆方向和 DT7 相反**（比如右推杆 yaw 反了）：把对应的 `(int16_t)ch[x] - 1024` 改成 `1024 - (int16_t)ch[x]`（取反）。
2. **左右平移/前后平移反了**（ch[2] 和 ch[3] 觉得不对）：把映射里 `ch[3]` 和 `ch[2]` 对调回来。
3. **拨杆档位方向反了**（比如开关打到上却是「收缩」）：改 `SBUS_SwitchPos` 里 `return 1` 和 `return 2` 对调。

> 提示：ET16 具体哪个开关是 CH5/CH6/CH7，取决于你在遥控器里的通道分配，不同机型和设置不一样。最靠谱的办法就是上面这种「拨一下看 Watch」逐个确认，确认后把 `SBUS_TO_RC` 里的 `ch[]` 序号改成实际的。

---

## 6. 灵敏度说明（可选）

DT7 通道原始范围约 0~1680（中位 1024，所以满行程约 ±660）。
标准 S.BUS 是 0~2047（中位 1024，满行程 ±1023）。

**结果：S.BUS 满行程比 DT7 大，同样的摇杆幅度会让云台/底盘更灵敏。**

- 觉得**太快/太灵敏**：去 `Control_Task.h` 把 `CHANNEL_PITCH_SCALE_FACTOR`、`CHANNEL_YAW_SCALE_FACTOR` 调大（越大越慢），把 `REMOTE_CHANNLE_TO_CHASSIS_SPEED` 调小。
- 想**完全保持原来手感**：在 `SBUS_TO_RC` 里把每个通道 `- 1024` 之后，再乘一个 `660.0f/1024.0f ≈ 0.645`，缩放到和 DT7 一样的行程。例如：
  ```c
  remote_ctrl->rc.ch[0] = (int16_t)(((int16_t)ch[0] - 1024) * 0.645f);
  ```
  （其余 ch[1..4] 同样处理。）

---

## 7. 排查清单

| 现象 | 原因 | 解决 |
|------|------|------|
| 完全收不到数据，`remote_ctrl.rc_lost` 一直为 1 | 反相不对 | 第 3 步那行 `CR2 |= RXINV` 反过来：开了就删掉，没开就加上 |
| 完全收不到数据 | 接收机没切到 W.BUS | 确认 LED 是**绿色** |
| 收到数据但值乱跳 | 波特率/帧格式不对 | 确认接收机是 W.BUS（不是 W.BUS2）|
| 数据正常但开关档位不对 | 通道序号错 / 方向反 | 用第 5 步 Watch 确认后改映射 |
| 摇杆感觉比 DT7 灵敏 | S.BUS 行程大 | 第 6 步调 scale 或缩放 |
| 拨弹轮(ch[4])一碰就发射 | 阈值 ±500 太容易被超过 | 调大阈值或换行程小的旋钮 |

---

### 涉及文件小结

| 文件 | 行 | 改动 |
|------|----|------|
| `Components/Device/Inc/Remote_Control.h` | 58 | `SBUS_RX_BUF_NUM` 18 → 25 |
| `BSP/Src/bsp_uart.c` | 91~92 之间 | 加一行 `CR2 |= USART_CR2_RXINV` |
| `Components/Device/Src/Remote_Control.c` | 64 前 | 新增 `SBUS_SwitchPos()` |
| `Components/Device/Src/Remote_Control.c` | 65~109 | 重写 `SBUS_TO_RC()` |

RF209S Summary Manual (FCC) (https://fcc.report/FCC-ID/TZVRF209S/4649066.pdf)
  - 天地飞 ET16 技术参数 (http://www.wflysz.com/product/204.html?type=%e6%8a%80%e6%9c%af%e5%8f%82%e6%95%b0)
  - ET16S 技术参数 (http://www.wflysz.com/cases_135/206.html)

---

# 追加篇：上车实测后要修的三个问题

> 前面几步跑通（能收到数据、`rc_lost` 不再是问题）之后，实际装车试出来三个现象：
> ① pitch 方向反了；② pitch 自己慢慢往上漂；③ 不知道哪个拨杆是折叠/伸展。
> 下面按**当前工作副本**的行号写，逐个解决。

---

## 追加问题 1：pitch 方向反了（往上拨却往下动）

**原因**：`PitchAngleRefSet()` 里 pitch 用了**两个负号**，净效果正好和 yaw 相反。

文件：`h7gimbal/Application/Task/Src/Control_Task.c`，第 **875~876** 行。

改前：
```c
add_angle = -(float)remote_ctrl.rc.ch[1] / CHANNEL_PITCH_SCALE_FACTOR - (float)VT13_Info.RC.Channel[1] / CHANNEL_PITCH_SCALE_FACTOR - (float)remote_ctrl.mouse.y / MOUSE_SCALE_FACTOR - VT13_Info.Mouse.Y / MOUSE_SCALE_FACTOR;
addPitchAngle(angle_set, -add_angle);   // ← 多了一个负号
```

**改法（二选一）**：
- **遥控器里改（不用烧录）**：ET16 菜单把 **CH2（升降/ELE）** 通道设成 **反向 REV**，最省事。
- **改代码**：把第 876 行的 `-add_angle` 改成 `add_angle`（见下面问题 2 的合并改法）。

---

## 追加问题 2：pitch 自己慢慢往上漂

**原因**：不是 PID 漂，是**摇杆中位不正好是 0**。S.BUS 中位是 1024，接收端 `ch[1] = 原始值 - 1024`。如果 ET16 摇杆回中后实际读出 1024±几格（机械中位/微调没校准，很常见），`ch[1]` 就不是 0 而是比如 `+6`。`PitchAngleRefSet` 每 1ms 把这个残留值累加进目标角，`6 ÷ 2000 = 0.003°/ms ≈ 3°/s`，于是慢慢往上漂到限位。

**改法**：加一个「死区」，中位附近当 0。顺便把问题 1 的方向也一起改掉。

文件：`h7gimbal/Application/Task/Src/Control_Task.c`，第 **874~876** 行。

改前：
```c
        // 俯仰目标角增量 = 摇杆输入 之和：【DT7】ch[1](右摇杆上下) + 【DT7】mouse.y(鼠标Y)+【图传VT13】Channel[1] +【图传VT13】Mouse.
        add_angle = -(float)remote_ctrl.rc.ch[1] / CHANNEL_PITCH_SCALE_FACTOR - (float)VT13_Info.RC.Channel[1] / CHANNEL_PITCH_SCALE_FACTOR - (float)remote_ctrl.mouse.y / MOUSE_SCALE_FACTOR - VT13_Info.Mouse.Y / MOUSE_SCALE_FACTOR;
        addPitchAngle(angle_set, -add_angle);
```

改后（①治漂、②治方向，两处一起改）：
```c
        int16_t pitch_in = remote_ctrl.rc.ch[1];
        if (pitch_in > -20 && pitch_in < 20) pitch_in = 0;   // ① 死区：中位残留当 0，治"慢慢往上漂"

        // 俯仰目标角增量 = 摇杆输入 之和：【DT7】ch[1](右摇杆上下) + 【DT7】mouse.y(鼠标Y)+【图传VT13】Channel[1] +【图传VT13】Mouse.
        add_angle = -(float)pitch_in / CHANNEL_PITCH_SCALE_FACTOR - (float)VT13_Info.RC.Channel[1] / CHANNEL_PITCH_SCALE_FACTOR - (float)remote_ctrl.mouse.y / MOUSE_SCALE_FACTOR - VT13_Info.Mouse.Y / MOUSE_SCALE_FACTOR;
        addPitchAngle(angle_set, add_angle);   // ② 原来是 -add_angle，去掉负号治"方向反了"
```

> - 死区阈值 `20` 是可调的：觉得中位附近太"死"就调小（比如 10），还漂就调大（比如 30）。
> - **根治**：在 ET16 的「微调/Subtrim」里把 CH2 中位调到正好 1024，死区只是兜底。
> - 想确认是不是这个原因：Keil Watch 加 `remote_ctrl.rc.ch[1]`，摇杆回中看是不是 0，不是 0 就实锤了。
> - 如果 **yaw 也漂**，用同样办法给 `ch[0]`（`YawAngleRefSet` 里第 920 行）加死区。

---

## 追加问题 3：哪个拨杆是折叠/伸展

折叠/伸展对应代码里的 **`s[1]`**，它来自 S.BUS 的 **第 7 通道（CH7）**。

文件：`h7gimbal/Components/Device/Src/Remote_Control.c`，第 **171~172** 行：
```c
remote_ctrl->rc.s[0] = SBUS_SwitchPos(ch[5]);   // CH6 → 操作模式
remote_ctrl->rc.s[1] = SBUS_SwitchPos(ch[6]);   // CH7 → 折叠/伸展 ← 就是这个
```

三档对应关系（`Control_Task.c` 第 447~465 行）：

| 拨杆位置 | s[1] 值 | 效果 |
|---------|--------|------|
| 上 | 1 | 无力（松手自由）|
| **中** | **3** | **伸展**（大pitch 立起来）|
| 下 | 2 | 收缩（大pitch 趴下去）|

**怎么找到实体那个开关**：ET16 开机后在**通道显示/舵机显示（Monitor）**页面，逐个拨那两三个三档开关，看哪个通道（CH5~CH16）的柱状条跟着变。**动 CH7 的那个开关就是折叠/伸展拨杆。**

> - 如果拨起来**方向反了**（想伸展却收缩）：把 `Remote_Control.c` 第 62~64 行 `SBUS_SwitchPos` 里 `return 1` 和 `return 2` 对调；或遥控器里把 CH7 反相。
> - 如果**根本不是 CH7 动的**：在监视页记下实际通道号，回来改 `Remote_Control.c` 第 172 行的 `ch[6]` 序号即可（比如实际是 CH8，就把 `ch[6]` 改成 `ch[7]`）。

---

### 本次追加涉及文件小结

| 文件 | 行 | 改动 |
|------|----|------|
| `Application/Task/Src/Control_Task.c` | 874~876 | 加死区 + 去掉 pitch 多余负号 |
| `Components/Device/Src/Remote_Control.c` | 171~172 | （可选）确认/改 CH7 折叠拨杆通道号 |

---

# 追加篇 2：按你实测到的通道 / 拨杆改映射

> 你在调试里实测到的（ET16S CN）：
> - **ch0 = 左摇杆左右，ch1 = 右摇杆上下，ch2 = 右摇杆左右，ch3 = 左摇杆上下**
> - **ch4 = SA 拨杆，ch5 = SB 拨杆（= s[0]），ch6 = 没有对应开关**
> - 所有通道中位都是 **0xFFE0**（int16 = **-32**，不是 0）
> - SB 拨杆三档实测：**上=2 / 中=3 / 下=1**（方向和代码约定相反）

下面 4 处改动，前 3 处都在 `Components/Device/Src/Remote_Control.c`。

---

## 改动 1：把摇杆映射改对（第 162~166 行）

之前代码里猜的通道和你的机器对不上。按你实测的对应关系改：

| 用途 | 实体的杆 | 你机器上的通道 |
|------|---------|--------------|
| 云台 yaw | 右摇杆左右 | **ch2** |
| 云台 pitch | 右摇杆上下 | **ch1** |
| 底盘左右平移 | 左摇杆左右 | **ch0** |
| 底盘前后平移 | 左摇杆上下 | **ch3** |

改前（第 162~166 行）：
```c
    remote_ctrl->rc.ch[0] = (int16_t)ch[0] - 1024;   // CH1 右摇杆左右 → yaw
    remote_ctrl->rc.ch[1] = (int16_t)ch[1] - 1024;   // CH2 右摇杆上下 → pitch
    remote_ctrl->rc.ch[2] = (int16_t)ch[3] - 1024;   // CH4 左摇杆左右 → 底盘左右平移
    remote_ctrl->rc.ch[3] = (int16_t)ch[2] - 1024;   // CH3 左摇杆上下 → 底盘前后平移
    remote_ctrl->rc.ch[4] = (int16_t)ch[4] - 1024;   // CH5 → 拨弹轮(发射)，可接旋钮/开关
```

改后：
```c
    /* 实测：ch0=左摇杆左右  ch1=右摇杆上下  ch2=右摇杆左右  ch3=左摇杆上下 */
    remote_ctrl->rc.ch[0] = (int16_t)ch[2] - 1024;   // ch2 右摇杆左右 → yaw
    remote_ctrl->rc.ch[1] = (int16_t)ch[1] - 1024;   // ch1 右摇杆上下 → pitch
    remote_ctrl->rc.ch[2] = (int16_t)ch[0] - 1024;   // ch0 左摇杆左右 → 底盘左右平移
    remote_ctrl->rc.ch[3] = (int16_t)ch[3] - 1024;   // ch3 左摇杆上下 → 底盘前后平移
    remote_ctrl->rc.ch[4] = 0;                        // SA 改给折叠/伸展用了，这里清 0（见改动 3）
```

---

## 改动 2：拨杆方向对调（第 62~64 行）

你实测 SB 拨杆是「上=2 / 中=3 / 下=1」，也就是这台机器三段开关是**上=低值、下=高值**，和原来注释写的方向相反。把 `return 1` 和 `return 2` 对调，恢复成「上=1 / 中=3 / 下=2」的约定。

改前（第 62~64 行）：
```c
    if (val > 1600)      return 1;   // 上
    else if (val < 400)  return 2;   // 下
    else                 return 3;   // 中
```

改后：
```c
    /* 你的 ET16S 三段开关是"上=低值、下=高值"，和注释方向相反，所以 1/2 对调 */
    if (val > 1600)      return 2;   // 下（杆打到"下"才是高值）
    else if (val < 400)  return 1;   // 上（杆打到"上"是低值）
    else                 return 3;   // 中
```

---

## 改动 3：折叠/伸展拨杆用 SA（第 171~172 行）

`s[1]`（折叠/伸展）原来接 ch6（CH7），但你发现 CH7 没有对应开关。你机器上现成有两个三档开关：**SB（ch5）和 SA（ch4）**。SB 已经给操作模式（s[0]）了，就把 **SA 给折叠/伸展（s[1]）**。

改前（第 171~172 行）：
```c
    remote_ctrl->rc.s[0] = SBUS_SwitchPos(ch[5]);   // 左拨杆 → 模式 (1小陀螺/3云底/2自瞄)
    remote_ctrl->rc.s[1] = SBUS_SwitchPos(ch[6]);   // 右拨杆 → 大pitch (1无力/3伸展/2收缩)
```

改后：
```c
    remote_ctrl->rc.s[0] = SBUS_SwitchPos(ch[5]);   // SB 拨杆 → 操作模式 (1小陀螺/3云底/2自瞄)
    remote_ctrl->rc.s[1] = SBUS_SwitchPos(ch[4]);   // SA 拨杆 → 折叠/伸展 (1无力/3伸展/2收缩)
```

> ⚠️ 注意：SA（ch4）原本还被当成「发射扳机」用（`Shoot_Task.c` 第 197 行 `dt7_fire`，判断 `|rc.ch[4]|>500` 就发射）。现在 SA 改给折叠/伸展了，如果不同时把 `rc.ch[4]` 清 0，你拨 SA 折叠/伸展时就会**误触发发射**。所以改动 1 里已经把 `rc.ch[4] = 0` 了，发射暂时没有控制，等你要发射时再单独找一个空通道（旋钮 VL/VR 或某个两段开关）接回 `rc.ch[4]`。

---

## 改动 4：中位是 -32（0xFFE0），这是 pitch 漂的根源

你实测所有通道中位都是 **0xFFE0**。`0xFFE0` 是 int16 的 **-32**（也就是原始 S.BUS 值 = 992，比标准中位 1024 少了 32）。所以摇杆回中后 `rc.ch[1]` 不是 0 而是 **-32**，`PitchAngleRefSet` 每 1ms 把这个 -32 累加进目标角，就慢慢往上漂。

上一节我写的死区是 `±20`，**不够**（-32 在 ±20 外面）。改成 **±50**：

文件 `Application/Task/Src/Control_Task.c`，第 874~876 行，改成下面这样（顺带把方向那处负号一起去掉）：

```c
        int16_t pitch_in = remote_ctrl.rc.ch[1];
        if (pitch_in > -50 && pitch_in < 50) pitch_in = 0;   // 死区 ±50（你中位是 -32，±20 不够）

        // 俯仰目标角增量 = 摇杆输入 之和：...
        add_angle = -(float)pitch_in / CHANNEL_PITCH_SCALE_FACTOR - (float)VT13_Info.RC.Channel[1] / CHANNEL_PITCH_SCALE_FACTOR - (float)remote_ctrl.mouse.y / MOUSE_SCALE_FACTOR - VT13_Info.Mouse.Y / MOUSE_SCALE_FACTOR;
        addPitchAngle(angle_set, add_angle);   // 原来是 -add_angle，去掉负号治"方向反了"
```

> 更彻底的办法（可选）：在 ET16S 的**微调/Subtrim**里把每个摇杆轴的中位校到 **0x0000**（不是 0xFFE0），这样漂的根源就没了，死区只当兜底。校不到正好 0 也没关系，死区 ±50 已经够用。
> 如果 **yaw 也漂**，同样给 `YawAngleRefSet` 里第 920 行的 `rc.ch[0]` 加死区（复制上面两行，把 `ch[1]` 换成 `ch[0]`）。

---

## 改完后最终对照表

**摇杆：**
| 用途 | 实体的杆 | 通道 |
|------|---------|------|
| 云台 yaw | 右摇杆左右 | ch2 |
| 云台 pitch | 右摇杆上下 | ch1 |
| 底盘左右平移 | 左摇杆左右 | ch0 |
| 底盘前后平移 | 左摇杆上下 | ch3 |

**拨杆（三档，上=1 / 中=3 / 下=2）：**
| 拨杆 | 上(1) | 中(3) | 下(2) |
|------|-------|-------|-------|
| SB（操作模式） | 小陀螺 | 云底跟随 | 自瞄 |
| SA（折叠/伸展） | 无力 | **伸展** | 收缩 |

---

### 本次追加涉及文件小结

| 文件 | 行 | 改动 |
|------|----|------|
| `Components/Device/Src/Remote_Control.c` | 162~166 | 摇杆映射 ch0/ch2/ch3 对调 + `rc.ch[4]=0` |
| `Components/Device/Src/Remote_Control.c` | 62~64 | `SBUS_SwitchPos` 的 return 1/2 对调 |
| `Components/Device/Src/Remote_Control.c` | 171~172 | `s[1]` 从 ch6 改成 ch4（SA 拨杆） |
| `Application/Task/Src/Control_Task.c` | 874~876 | 死区 ±20 → ±50 + 去掉 pitch 负号 |

---

# 追加篇 3：通道 ↔ 键位对照 + 怎么加新拨杆

> 前面你已经实测出 CH1~CH6 的对应关系。这篇把「每个通道 = 哪个实体键位」一次性讲清，
> 并给出一套**加新拨杆/开关做"别的模式"的标准写法**，你以后想加几个模式就复制粘贴改序号。

---

## 一、先建立正确认知：ET16S 是「16 通道」，但开关不是写死绑通道的

ET16S 是一台 **16 通道**遥控器，但它的实体控件比通道多，而且**开关/旋钮/侧拨杆默认并不固定绑在某个通道上**——是你自己在遥控器的 **通道设置（Function / 辅助通道）** 菜单里分配的。

所以「每个通道对应啥键位」这个问题，要分两半回答：

- **CH1~CH4（摇杆 4 个轴）**：出厂就固定，绝大多数机器都一样（只是顺序可能随"手型/模式"不同）。
- **CH5~CH16（12 个辅助通道）**：没有"固定键位"，看你把哪个开关/旋钮分给了哪个通道。

结论：**别背默认表，以「Monitor 监视页 + Watch 窗口」实测为准**（这就是你上次"猜的映射全错、实测才对"的根本原因）。

---

## 二、ET16S 实体控件清单（记住这些名字）

| 名字 | 类型 | 说明 |
|------|------|------|
| **J1 / J2** | 摇杆 | 左摇杆 J1、右摇杆 J2，各 2 个轴 = 4 个通道（CH1~CH4）|
| **SA / SB / SC / SD / SG** | 三档拨杆 | 短柄/长柄三档，上/中/下 |
| **SE / SF** | 三档或两档 | 短柄三档 / 长柄两档 |
| **SH** | 瞬时复位开关 | 掰一下自己弹回，适合"扳机/点动"类功能 |
| **VL / VR** | 顶部旋钮（比例量）| 连续 0~2047，不是三档；说明书里也叫 LD/RD |
| **LS / RS** | 两侧拨杆（比例量）| 连续 0~2047 |
| **T1~T6** | 微调钮 | 摇杆中位微调，一般别拿来当模式 |

> 你之前一直说的 "SA 拨杆 / SB 拨杆"，就是上面表里的 **SA（短柄三档）/ SB（长柄三档）**。

---

## 三、你**已经实测**到的通道 ↔ 键位（这个为准）

| S.BUS 通道（代码 ch[] 下标）| 遥控器 CH 号 | 实体键位 | 现在用途 |
|---------------------------|-------------|---------|---------|
| `ch[0]` | CH1 | 左摇杆左右 | 底盘左右平移（rc.ch[2]）|
| `ch[1]` | CH2 | 右摇杆上下 | 云台 pitch（rc.ch[1]）|
| `ch[2]` | CH3 | 右摇杆左右 | 云台 yaw（rc.ch[0]）|
| `ch[3]` | CH4 | 左摇杆上下 | 底盘前后平移（rc.ch[3]）|
| `ch[4]` | CH5 | **SA 拨杆** | 折叠/伸展（s[1]）|
| `ch[5]` | CH6 | **SB 拨杆** | 操作模式（s[0]）|
| `ch[6]` | CH7 | **没接开关（空）** | ← 可以拿来加新模式 |

> 注意：你实测的 CH1~CH4 和官方默认（美国手 AETR）**对不上**——官方默认 CH1=右摇杆左右、CH4=左摇杆左右，你机器上正好是左/右对调。
> 这再次说明**你的机器通道被重新分配过（或出厂顺序不同），一切以实测为准**。
> （代码里 `Remote_Control.c` 第 156~161 行还留着旧的"默认 Mode2"注释，那是当时猜的，已经过时了，建议顺手改掉免得误导自己。）

---

## 四、剩下的 CH7~CH16 怎么找（找到你要用的那个开关）

你要加新拨杆，第一步是**选一个空闲的实体开关**，第二步是**确认它现在在哪个通道**（或把它分到某个通道）。方法有两个：

### 方法 A（最靠谱）：Monitor 监视页拨一下看

1. ET16S 开机，进 **Monitor（舵机显示 / 通道显示）** 页面。
2. 逐个拨剩下的开关（SC / SD / SE / SF / SG / SH），转旋钮 VL/VR，拨侧杆 LS/RS。
3. 看哪一格的柱状条跟着动，格子上标的 **CH 号**就是它的通道。

### 方法 B：主动分配（想让哪个开关 = 哪个通道，自己定）

进 **通道设置 / Function（辅助通道）** 菜单，把某个空闲通道（比如 CH7）的"来源"选成你想用的那个开关（比如 `SC`）。这样你就能**自己决定**"新拨杆放 CH7"。

> 建议：新拨杆直接**占 CH7（代码里 `ch[6]`）**——它现在是空的，正好用，代码里也最省事。

---

## 五、加一个新拨杆做"别的模式"：完整写法

假设你要加一个**三档拨杆（比如 SC）**，做第三种模式，放在 `s[2]` 里。

### 第 1 步：把 SC 分到 CH7（或 Monitor 确认 SC 已在 CH7）

按上面第四篇方法，让 **SC = CH7**（即代码里的 `ch[6]`）。

### 第 2 步：结构体加一个位置 —— `Remote_Control.h` 第 149 行

现在 `rc` 里拨杆只有 2 个（`s[2]`），加一个变 3 个：

改前：
```c
		int16_t ch[5];
		uint8_t s[2];
```

改后：
```c
		int16_t ch[5];
		uint8_t s[3];          // s[0]=SB模式  s[1]=SA折叠  s[2]=新拨杆(SC)
```

### 第 3 步：解析里加一行 —— `Remote_Control.c` 第 172 行下面

改前（第 171~172 行）：
```c
    remote_ctrl->rc.s[0] = SBUS_SwitchPos(ch[5]);   // SB 拨杆 → 操作模式
    remote_ctrl->rc.s[1] = SBUS_SwitchPos(ch[4]);   // SA 拨杆 → 折叠/伸展
```

改后（多一行）：
```c
    remote_ctrl->rc.s[0] = SBUS_SwitchPos(ch[5]);   // SB 拨杆 → 操作模式
    remote_ctrl->rc.s[1] = SBUS_SwitchPos(ch[4]);   // SA 拨杆 → 折叠/伸展
    remote_ctrl->rc.s[2] = SBUS_SwitchPos(ch[6]);   // SC 拨杆 → 你的新模式 (CH7)
```

### 第 4 步：在控制逻辑里用 `remote_ctrl.rc.s[2]`

到 `Control_Task.c`（或你要加模式的地方），读它的值分支即可，三档值约定是：

| `s[2]` 值 | 拨杆位置 |
|----------|---------|
| 1 | 上 |
| 3 | 中 |
| 2 | 下 |

（方向和 `SBUS_SwitchPos` 里的 return 1/2 一致；如果你发现方向反了，要么对调 return 1/2，要么遥控器里给 CH7 反相。）

---

## 六、三种控件，三种写法（别混用）

不是所有"键位"都适合塞进 `s[]`。按你加的东西选对写法：

### ① 三档拨杆（SA/SB/SC/SD/SG）→ 用 `s[]`
```c
remote_ctrl->rc.s[2] = SBUS_SwitchPos(ch[6]);   // 三档：1/3/2
```

### ② 两档开关（SF 或 SH 瞬时）→ 不要用 `SBUS_SwitchPos`，直接比中位
两档开关只有 0 和 2047 两个值，`SBUS_SwitchPos` 会把它判成 1 或 2（永远没 3），但语义怪。直接用：
```c
remote_ctrl->rc.s[2] = (ch[6] > 1024) ? 1 : 0;   // 两档：拨上是 1，拨下是 0
```

### ③ 旋钮 / 侧拨杆（VL/VR/LS/RS，比例量）→ 塞进 `rc.ch[]`，别用 `s[]`
旋钮是连续量，适合做"拨弹轮/发射"或"手动调速"，要减中位变正负：
```c
remote_ctrl->rc.ch[4] = (int16_t)ch[6] - 1024;   // 旋钮 → 之前空着的"发射/拨弹轮"位
```
> 这就是当初 `rc.ch[4]`（发射扳机）的用法。你现在 `rc.ch[4]` 是 0（发射被暂时关掉了），等你要发射时，把某个旋钮/两档开关接回 `rc.ch[4]` 就行。

---

## 七、加多个拨杆的通用套路（背这个就行）

以后每加一个"键位/模式"，重复 4 件事：

1. **选实体**：从空闲开关里挑一个（三档→`s[]`，两档/旋钮→`ch[]`）。
2. **定通道**：Monitor 找它现在在哪个 CH，或通道设置里把它分到某个空 CH（建议顺着 CH7、CH8、CH9… 往后排）。
3. **扩结构体**：`Remote_Control.h` 里 `s[2]`→`s[3]`（或 `ch[5]`→`ch[6]`）。
4. **加一行解析**：`Remote_Control.c` 里 `s[N] = SBUS_SwitchPos(ch[M])`，`ch[M]` 的 M = CH号 − 1。

> 通道 CH 号 和 代码 `ch[]` 下标的关系：**`ch[CH号 - 1]`**。
> 例：CH7 → `ch[6]`，CH8 → `ch[7]`，CH9 → `ch[8]`…… 记住这个就不会写错。

---

### 本次追加涉及文件小结

| 文件 | 行 | 改动 |
|------|----|------|
| `Components/Device/Inc/Remote_Control.h` | 149 | （加新拨杆时）`s[2]` → `s[3]` |
| `Components/Device/Src/Remote_Control.c` | 172 后 | （加新拨杆时）新增 `s[2] = SBUS_SwitchPos(ch[6])` |
| `Components/Device/Src/Remote_Control.c` | 156~161 | （建议）删掉过时的"默认 Mode2"注释 |
| 遥控器菜单 | 通道设置 | 把新开关分到 CH7（或确认它已在 CH7）|

---

## 参考来源

- [WFLY ET16S 说明书（官方 PDF）](http://www.wflysz.com/static/upload/file/20240826/1724641173549185.pdf)
- [WFLY ET16 穿越机设置 PDF](http://www.wflysz.com/wflyftp/ET16/ET16穿越机设置-参考.pdf)
- [WFLY ET16S Instruction Manual (manualslib)](https://www.manualslib.com/manual/3130604/Wfly-Et16s.html)

---

# 追加篇 4：全部实体控件 + 各自通道对照（SC/SD/SE/SF/SG/SH/旋钮/侧杆 一次列全）

> 上一篇只重点讲了 SA/SB，这篇把 ET16S **机身上所有能当"键位"的东西**都列出来，
> 并把"它们对应哪个通道"这件事彻底讲清。看完你就能自己决定每个开关占哪个通道。

---

## 一、先记住一个残酷事实：开关 ≠ 固定通道

ET16S 是 **16 通道**遥控器，但机身实体控件很多。它们的通道是**软件分配的**，不是焊死的：

- **CH1~CH4**：给摇杆 4 个轴，出厂固定（顺序随"手型/机型"略有差异）。
- **CH5~CH16**：这 12 个通道，给下面的开关/旋钮/侧杆用，**谁占哪个通道是你在"通道设置"菜单里定的**。

而且说明书里不同"机型模板"（固定翼/直升机/多旋翼/云台）的默认分配**都不一样**。
所以任何人在网上给你一张"SC 就是 CH7"的表，都**只对某个特定模板成立**，对你机器不一定对。

**唯一靠谱的答案 = 你机器上 Monitor 页显示什么，就是什么。** 下面两张表给你做参考和速查。

---

## 二、ET16S 机身全部"键位"清单（一张表列全，别再漏）

| 名字 | 类型 | 档位/量程 | 适合干嘛 |
|------|------|----------|---------|
| **J1 / J2** | 摇杆 | 2 轴 × 2 = 4 轴 | 云台/底盘主操控（CH1~CH4）|
| **SA** | 三档拨杆 | 上/中/下 | 你已用它做「折叠/伸展」|
| **SB** | 三档拨杆 | 上/中/下 | 你已用它做「操作模式」|
| **SC** | 三档拨杆 | 上/中/下 | 加新模式（候选）|
| **SD** | 三档拨杆 | 上/中/下 | 加新模式（候选）|
| **SE** | 三档拨杆 | 上/中/下 | 加新模式（候选）|
| **SF** | 两档拨杆 | 上/下（没有中）| 做开关类：锁死/解锁、启动/停止 |
| **SG** | 三档拨杆 | 上/中/下 | 加新模式（候选）|
| **SH** | 瞬时复位开关 | 掰一下自己弹回 | 做"扳机/点动"：点一下触发一次 |
| **VL（左旋钮）** | 旋钮（比例量）| 连续 0~2047 | 拨弹轮/发射、手动调速 |
| **VR（右旋钮）** | 旋钮（比例量）| 连续 0~2047 | 同上（说明书写法也叫 LD/RD）|
| **LS（左侧拨杆）** | 侧杆（比例量）| 连续 0~2047 | 比例量，如手动俯仰 |
| **RS（右侧拨杆）** | 侧杆（比例量）| 连续 0~2047 | 同上 |
| **T1~T6** | 微调钮 | 小范围 | 校摇杆中位，**别拿来做模式** |

> 一句话区分：**三档拨杆（SA~SE、SG）= 上/中/下 三档**，适合做"模式选择"；
> **两档（SF）/瞬时（SH）= 开/关**；**旋钮 VL/VR 和侧杆 LS/RS = 连续比例量**，适合做"量"而不是"档"。

---

## 三、通道对照速查表（"典型默认" vs "你机器实测"）

下表左边是最常见的出厂默认分配（你这台 **SA=CH5、SB=CH6** 正好吻合前两位），右边是你实测到的。

| 实体控件 | 典型默认通道 | 你的机器实测 | 备注 |
|---------|------------|------------|------|
| 左摇杆左右 | CH4 | **CH1** ✓ | 你机器和默认对调了 |
| 右摇杆上下 | CH2 | **CH2** ✓ | 一致 |
| 右摇杆左右 | CH1 | **CH3** ✓ | 对调 |
| 左摇杆上下 | CH3 | **CH4** ✓ | 对调 |
| **SA** | CH5 | **CH5** ✓ | 折叠/伸展 |
| **SB** | CH6 | **CH6** ✓ | 操作模式 |
| **SC** | CH7 | **CH7 = 空** ⚠️ | 你机器上 CH7 没接任何开关 |
| **SD** | CH8 | 待查 | 见下面"怎么查/怎么设" |
| **SE** | CH9 | 待查 | 同上 |
| **SF** | CH10 | 待查 | 同上 |
| **SG** | CH11 | 待查 | 同上 |
| **SH** | CH12 | 待查 | 同上 |
| **VL** 左旋钮 | CH13 | 待查 | 同上 |
| **VR** 右旋钮 | CH14 | 待查 | 同上 |
| **LS** 左侧杆 | CH15 | 待查 | 同上 |
| **RS** 右侧杆 | CH16 | 待查 | 同上 |

> ⚠️ "典型默认"那一列是**参考**，尤其 CH7 以后，你机器已经证明和默认对不上（CH7 是空的）。
> 所以 CH7 以后**不要背表**，用下面两种方法亲自确认。

---

## 四、怎么知道 SC/SD/… 到底在哪个通道（两种方法）

### 方法 A：Monitor 监视页读（最快，只读不改）

1. ET16S 开机 → 按 **HOME/MON** 键进主菜单，找到 **Monitor（监视器/舵机显示）**。
2. 屏幕上会显示 **CH1~CH16** 的柱状条/数值。
3. 依次拨 **SC、SD、SE、SF、SG、SH**，转 **VL、VR**，推 **LS、RS**。
4. 哪个 CH 的条跟着动，那个控件就是那个 CH。

**这就是你上次测出 SA=CH5、SB=CH6 的同一个办法**，现在把剩下几个也测一遍就齐了。

### 方法 B：通道设置里主动指定（想让谁=哪个通道，你说了算）

进 **模型功能 → 通道设置（Channel Setting）**：

1. 光标移到某个空通道（比如 **CH7**）。
2. 按确定，进入"来源"选择，把来源选成 **SC**。
3. 保存退出。现在 **SC = CH7**，代码里就是 `ch[6]`。

> 想加几个新模式，就顺着空通道往后排：SC→CH7、SD→CH8、SG→CH9…… 自己定顺序，代码跟着 `ch[CH号-1]` 写就行。

---

## 五、加新拨杆的代码（照抄，改两处序号）

前面追加篇 3 已经给过完整写法，这里再给一次"直接套用"版本。假设你按方法 B 把 **SC 设到了 CH7**：

### 第 1 步：`Remote_Control.h` 第 149 行，`s[2]` 扩成 `s[3]`
```c
		int16_t ch[5];
		uint8_t s[3];          // 多了一个 s[2]
```

### 第 2 步：`Remote_Control.c` 第 172 行下面，加一行
```c
    remote_ctrl->rc.s[2] = SBUS_SwitchPos(ch[6]);   // SC 拨杆(CH7) → 你的新模式
```

### 第 3 步：控制逻辑里读 `remote_ctrl.rc.s[2]`，三档值是 1/3/2
```c
    if (remote_ctrl.rc.s[2] == 1)      { /* SC 拨到"上"干的事 */ }
    else if (remote_ctrl.rc.s[2] == 3) { /* "中" */ }
    else                                { /* "下"(=2) */ }
```

---

## 六、三档 / 两档 / 瞬时 / 旋钮，四种写法对照（别再混）

| 控件类型 | 塞进哪个变量 | 解析写法 |
|---------|------------|---------|
| 三档拨杆（SA/SB/SC/SD/SE/SG）| `rc.s[]` | `s[n] = SBUS_SwitchPos(ch[m]);` → 得 1/3/2 |
| 两档拨杆（SF）| `rc.s[]` | `s[n] = (ch[m] > 1024) ? 1 : 0;` → 得 1/0 |
| 瞬时复位（SH）| `rc.s[]` | `s[n] = (ch[m] > 1024) ? 1 : 0;`（掰住是 1，松手回 0）|
| 旋钮/侧杆（VL/VR/LS/RS，比例量）| `rc.ch[]` | `ch[n] = (int16_t)ch[m] - 1024;` → 得 ±1023 连续值 |

> 关键：**只有三档拨杆用 `SBUS_SwitchPos`**。两档和瞬时开关没有"中位"，用 `>1024` 判断；
> 旋钮/侧杆是连续量，要减 1024 变正负，塞进 `rc.ch[]`（别塞 `s[]`）。

---

## 七、总结：你以后加"键位"的固定四步

1. **挑控件**：三档→`s[]`，两档/瞬时→`s[]` 用 `>1024`，旋钮/侧杆→`ch[]`。
2. **定通道**：Monitor 读它现在在哪，或通道设置里把它指定到某个空 CH。
3. **扩结构体**：`Remote_Control.h` 里 `s[2]→s[3]`（或 `ch[5]→ch[6]`）。
4. **加解析**：`Remote_Control.c` 里按上面表写一行 `s[n] = ...` / `ch[n] = ...`。

记住换算：**`ch[CH号 − 1]`**。CH7=`ch[6]`、CH8=`ch[7]`、CH13=`ch[12]`……

---

### 本次追加涉及文件小结

| 文件 | 行 | 改动 |
|------|----|------|
| `Components/Device/Inc/Remote_Control.h` | 149 | 加新模式时 `s[2]` → `s[3]` |
| `Components/Device/Src/Remote_Control.c` | 172 后 | 加新模式时新增 `s[2] = SBUS_SwitchPos(ch[6])` |
| 遥控器菜单 | 模型功能 → 通道设置 | 把 SC/SD/… 指定到空闲 CH |

---

# 追加篇 5：你 Monitor 实测的完整通道表（以此为准，之前有处记错了）

> 你在遥控器 Monitor 页实测到的 16 通道全表如下，**这是最终权威答案**，
> 之前教程里写的"SA/CH5"有误，按下面纠正。

---

## 一、你的机器完整通道 ↔ 实体控件表（实测）

| CH 号 | 代码 `ch[]` | 实体控件 | 类型 | 现在用途 |
|------|-----------|---------|------|---------|
| CH1 | `ch[0]` | **J4**（左摇杆左右）| 摇杆 | 底盘左右平移 |
| CH2 | `ch[1]` | **J2**（右摇杆上下）| 摇杆 | 云台 pitch |
| CH3 | `ch[2]` | **J3**（右摇杆左右）| 摇杆 | 云台 yaw |
| CH4 | `ch[3]` | **J1**（左摇杆上下）| 摇杆 | 底盘前后平移 |
| CH5 | `ch[4]` | **SF** | 两档 ⚠️ | 之前当"折叠/伸展"用（有问题，见下）|
| CH6 | `ch[5]` | **SB** | 三档 | 操作模式 |
| CH7 | `ch[6]` | **SC** | 三档 | **空闲** ← 可接折叠/伸展 |
| CH8 | `ch[7]` | **SD** | 三档 | **空闲** ← 可加新模式 |
| CH9 | `ch[8]` | **SH** | 瞬时复位 | **空闲** ← 可做"点动/扳机" |
| CH10 | `ch[9]` | **SG** | 三档 | **空闲** ← 可加新模式 |
| CH11 | `ch[10]` | SB（重复）| 三档 | 和 CH6 同一个开关，忽略 |
| CH12 | `ch[11]` | SF（重复）| 两档 | 和 CH5 同一个开关，忽略 |
| CH13 | `ch[12]` | SF（重复）| 两档 | 忽略 |
| CH14 | `ch[13]` | SF（重复）| 两档 | 忽略 |
| CH15 | `ch[14]` | SF（重复）| 两档 | 忽略 |
| CH16 | `ch[15]` | SF（重复）| 两档 | 忽略 |

> **关于摇杆的命名**：你的机器用 **J1~J4** 表示 4 根轴，对应关系是：
> **J1=左摇杆上下、J2=右摇杆上下、J3=右摇杆左右、J4=左摇杆左右**。
> 这和你之前实测的 `ch0=左左右 / ch1=右上下 / ch2=右左右 / ch3=左上下` 完全对得上，**代码摇杆映射已经是正确的，不用动**。

---

## 二、⚠️ 纠正两件事（重要）

### ① CH5 是 SF，不是 SA

之前几篇里我把 CH5 写成"SA"，那是错的。你 Monitor 实测 **CH5 = SF**。
以后以 **SF** 为准（你机器上压根没有 SA/SE 这两个开关，实体只有 **SB/SC/SD/SF/SG/SH** 六个）。

### ② SF 是"两档"，但折叠/伸展要"三档"——这是现在的坑

SF 是**两档开关**（只有上/下，没有中间档）。而"折叠/伸展"逻辑要三档（无力/伸展/收缩）。

现在代码里：
```c
remote_ctrl->rc.s[1] = SBUS_SwitchPos(ch[4]);   // CH5 = SF（两档）→ 折叠/伸展
```
`SBUS_SwitchPos` 只对三档有意义。SF 只有两个值，`s[1]` 永远出不来"中"档 → **折叠/伸展会少一个状态**。

> 请你拨一下 SF 确认：如果它**只有两个档位**，就实锤了；如果它其实也是三档（有的机器 SF 是三档），那不用改，告诉我一声。
> 下面按"SF 是两档"这个最可能的情况来修。

---

## 三、推荐最终布局（修正 + 加新模式一起排）

| 变量 | 开关 | 通道 | 类型 | 用途 |
|------|------|------|------|------|
| `s[0]` | SB | CH6 (`ch[5]`) | 三档 | 操作模式（不动）|
| `s[1]` | **SC** | CH7 (`ch[6]`) | 三档 | 折叠/伸展（**从 SF 换到 SC**）|
| `s[2]` | **SD** | CH8 (`ch[7]`) | 三档 | 你的新模式 A（新增）|
| `s[3]` | **SG** | CH10 (`ch[9]`) | 三档 | 你的新模式 B（可选，先留空也行）|
| — | SF | CH5 (`ch[4]`) | 两档 | 留给 on/off 类功能（发射使能、锁死等）|
| — | SH | CH9 (`ch[8]`) | 瞬时 | 留给"点一下触发一次"类功能 |

> 为什么要换到 SC：SC(CH7)/SD(CH8)/SG(CH10) 都是**三档**，能出 1/3/2 三个值，正好配折叠/伸展和"模式"。
> SF(CH5) 两档，以后做"开关"类更合适；SH(CH9) 瞬时，做"点动"。

---

## 四、代码改动（3 个文件）

### 改动 1：`Remote_Control.h` 第 149 行，`s[2]` 扩到 `s[4]`

改前：
```c
		int16_t ch[5];
		uint8_t s[2];
```
改后：
```c
		int16_t ch[5];
		uint8_t s[4];          // s[0]模式 s[1]折叠 s[2]新模式A s[3]新模式B
```

### 改动 2：`Remote_Control.c` 第 168~172 行，重写映射注释 + 三行拨杆

改前（第 162~172 行）：
```c
    remote_ctrl->rc.ch[0] = (int16_t)ch[2] - 1024;   // CH1 右摇杆左右 → yaw
    remote_ctrl->rc.ch[1] = (int16_t)ch[1] - 1024;   // CH2 右摇杆上下 → pitch
    remote_ctrl->rc.ch[2] = (int16_t)ch[0] - 1024;   // CH4 左摇杆左右 → 底盘左右平移
    remote_ctrl->rc.ch[3] = (int16_t)ch[3] - 1024;   // CH3 左摇杆上下 → 底盘前后平移
    remote_ctrl->rc.ch[4] = 0;

    remote_ctrl->rc.s[0] = SBUS_SwitchPos(ch[5]);   // SB 拨杆 → 操作模式
    remote_ctrl->rc.s[1] = SBUS_SwitchPos(ch[4]);   // SA 拨杆 → 折叠/伸展
```

改后（摇杆那 4 行**不动**，只改注释 + 拨杆 3 行）：
```c
    /* ===== 摇杆（你 Monitor 实测，代码下标已对，不用改）=====
     * CH1=J4左摇杆左右  CH2=J2右摇杆上下  CH3=J3右摇杆左右  CH4=J1左摇杆上下 */
    remote_ctrl->rc.ch[0] = (int16_t)ch[2] - 1024;   // CH3(J3右摇杆左右) → yaw
    remote_ctrl->rc.ch[1] = (int16_t)ch[1] - 1024;   // CH2(J2右摇杆上下) → pitch
    remote_ctrl->rc.ch[2] = (int16_t)ch[0] - 1024;   // CH1(J4左摇杆左右) → 底盘左右平移
    remote_ctrl->rc.ch[3] = (int16_t)ch[3] - 1024;   // CH4(J1左摇杆上下) → 底盘前后平移
    remote_ctrl->rc.ch[4] = 0;

    /* ===== 拨杆（你 Monitor 实测）=====
     * SB=CH6  SC=CH7  SD=CH8  SH=CH9  SG=CH10 */
    remote_ctrl->rc.s[0] = SBUS_SwitchPos(ch[5]);   // CH6 SB(三档) → 操作模式
    remote_ctrl->rc.s[1] = SBUS_SwitchPos(ch[6]);   // CH7 SC(三档) → 折叠/伸展  ← 从SF(CH5)换到SC
    remote_ctrl->rc.s[2] = SBUS_SwitchPos(ch[7]);   // CH8 SD(三档) → 新模式A       ← 新增
    remote_ctrl->rc.s[3] = SBUS_SwitchPos(ch[9]);   // CH10 SG(三档) → 新模式B      ← 新增(可选)
```

### 改动 3：控制逻辑里用新变量

到 `Control_Task.c`（或你要加模式的地方）读新变量：

```c
    // 新模式 A：SD 拨杆（CH8）三档
    if (remote_ctrl.rc.s[2] == 1)      { /* 上 */ }
    else if (remote_ctrl.rc.s[2] == 3) { /* 中 */ }
    else                               { /* 下(=2) */ }

    // 新模式 B：SG 拨杆（CH10）三档（如果不用，第 4 行 s[3] 可以删掉，结构体就扩到 s[3]）
    if (remote_ctrl.rc.s[3] == 1)      { /* 上 */ }
    else if (remote_ctrl.rc.s[3] == 3) { /* 中 */ }
    else                               { /* 下(=2) */ }
```

---

## 五、改完后最终对照表（照这个记）

**摇杆：**
| 用途 | 摇杆轴 | CH |
|------|-------|----|
| 云台 yaw | J3 右摇杆左右 | CH3 |
| 云台 pitch | J2 右摇杆上下 | CH2 |
| 底盘左右平移 | J4 左摇杆左右 | CH1 |
| 底盘前后平移 | J1 左摇杆上下 | CH4 |

**拨杆（三档，上=1 / 中=3 / 下=2）：**
| 拨杆 | CH | 变量 | 上(1) | 中(3) | 下(2) |
|------|----|------|-------|-------|-------|
| SB | CH6 | `s[0]` | 小陀螺 | 云底跟随 | 自瞄 |
| SC | CH7 | `s[1]` | 无力 | 伸展 | 收缩 |
| SD | CH8 | `s[2]` | 新模式A上 | 中 | 下 |
| SG | CH10 | `s[3]` | 新模式B上 | 中 | 下 |

**两档 / 瞬时（以后用）：**
| 开关 | CH | 类型 | 建议用途 |
|------|----|------|---------|
| SF | CH5 | 两档 | 发射使能 / 锁死解锁 |
| SH | CH9 | 瞬时 | 点一下触发一次（扳机）|

---

### 本次追加涉及文件小结

| 文件 | 行 | 改动 |
|------|----|------|
| `Components/Device/Inc/Remote_Control.h` | 149 | `s[2]` → `s[4]` |
| `Components/Device/Src/Remote_Control.c` | 168~172 | 拨杆：`s[1]` 从 `ch[4]`(SF) 改到 `ch[6]`(SC)，新增 `s[2]=ch[7]`(SD)、`s[3]=ch[9]`(SG) |
| `Application/Task/Src/Control_Task.c` | 你要加模式的地方 | 读 `s[2]`/`s[3]` 分支 |
