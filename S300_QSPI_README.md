# S300 QSPI Flash Driver for OpenOCD

这个驱动为OpenOCD提供了对S300芯片外部QSPI Flash的支持，使用Cadence QSPI控制器的STIG（Software Triggered Instruction Generator）模式。

## 特性

- **完整的Flash操作支持**：读取、编程、擦除
- **STIG模式**：使用软件触发指令生成器，确保最大兼容性
- **自动Flash识别**：支持Winbond、Micron、Atmel、Macronix等主流厂商
- **优化的擦除策略**：根据地址对齐自动选择4KB/32KB/64KB擦除
- **错误恢复**：快速读取失败时自动回退到普通读取

## 硬件配置

- **控制器基地址**：0x4000D000UL
- **Flash内存映射基地址**：0x08000000UL
- **支持的Flash类型**：标准SPI NOR Flash（W25Q系列等）

## 构建集成

驱动已集成到OpenOCD构建系统中：

1. **源文件**：`src/flash/nor/s300_qspi.c`
2. **构建配置**：已添加到`src/flash/nor/Makefile.am`
3. **驱动注册**：已添加到`src/flash/nor/drivers.c`和`src/flash/nor/driver.h`

## 使用方法

### 1. 配置Flash Bank

```tcl
# 基本配置
flash bank flash0 s300_qspi 0x08000000 0x1000000 0 0 $_TARGETNAME

# 带时钟参数的配置
flash bank flash0 s300_qspi 0x08000000 0x1000000 0 0 $_TARGETNAME 100000000 25000000
```

### 2. 基本操作

```tcl
# 探测并识别Flash
flash probe 0

# 显示Flash信息
flash info 0

# 擦除扇区（例如：擦除前16个扇区）
flash erase_sector 0 0 15

# 编程固件
flash write_image erase firmware.bin 0x08000000

# 验证编程
flash verify_image firmware.bin 0x08000000

# 读取Flash内容
dump_image flash_dump.bin 0x08000000 0x100000
```

### 3. 使用配置文件

包含提供的配置文件：

```tcl
source [find board/s300_qspi_flash.cfg]

# 使用预定义的便捷命令
s300_flash_probe
s300_flash_program firmware.bin
s300_flash_verify firmware.bin
```

## 支持的Flash型号

### Winbond W25Q系列
- W25Q80 (1MB)
- W25Q16 (2MB) 
- W25Q32 (4MB)
- W25Q64 (8MB)
- W25Q128 (16MB)
- W25Q256 (32MB)

### Micron N25Q系列
- N25Q系列各种容量

### Atmel AT25SF系列
- AT25SF系列各种容量

### Macronix MX25L系列
- MX25L系列各种容量

## 技术细节

### STIG模式操作

驱动使用STIG模式执行所有Flash操作：

1. **读取操作**：
   - 优先使用快速读取（0x0B + 8 dummy cycles）
   - 失败时回退到普通读取（0x03）
   - 每次STIG操作最多8字节

2. **编程操作**：
   - 页编程（0x02）
   - 自动处理页边界
   - 每次STIG操作最多8字节

3. **擦除操作**：
   - 根据地址对齐自动选择擦除大小
   - 4KB扇区擦除（0x20）
   - 32KB块擦除（0x52）
   - 64KB块擦除（0xD8）

### 寄存器配置

- **CONFIG寄存器**：配置SPI模式、时钟分频、片选
- **SIZE寄存器**：配置地址字节数、页大小、块大小
- **CMDCTRL寄存器**：STIG命令控制
- **CMDADDRESS寄存器**：命令地址
- **数据寄存器**：读写数据缓冲

## 调试和故障排除

### 启用调试日志

```tcl
debug_level 3
```

### 常见问题

1. **Flash探测失败**
   - 检查QSPI控制器时钟是否正确配置
   - 确认Flash连接和电源正常
   - 验证控制器基地址设置

2. **读取错误**
   - 检查SPI时钟频率是否过高
   - 验证Flash是否支持快速读取
   - 尝试降低SPI时钟频率

3. **编程失败**
   - 确保Flash未被写保护
   - 检查擦除是否完成
   - 验证页编程边界对齐

### 性能优化

- 适当提高SPI时钟频率（最高可达Flash规格允许值）
- 使用块擦除而非扇区擦除（适当时）
- 确保目标系统时钟稳定

## 示例配置

完整的目标配置示例：

```tcl
# S300目标配置（简化）
adapter driver cmsis-dap
adapter speed 1000

set CHIPNAME s300
set CPUTAPID 0x4ba00477

jtag newtap $CHIPNAME cpu -irlen 4 -ircapture 0x1 -irmask 0xf -expected-id $CPUTAPID

target create $CHIPNAME.cpu cortex_m -chain-position $CHIPNAME.cpu

# 配置QSPI Flash
flash bank flash0 s300_qspi 0x08000000 0x1000000 0 0 $CHIPNAME.cpu 100000000 25000000

# 初始化
init
reset halt

# 探测Flash
flash probe 0
flash info 0
```

## 许可证

此驱动采用GPL-2.0-or-later许可证，与OpenOCD项目保持一致。