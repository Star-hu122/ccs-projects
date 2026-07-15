# FFT 频谱分析详解

基于 [fft.c](adc/fft.c) 和 [fft.h](adc/fft.h)。

---

## 输入数据

ADC 采集完成后，`g_adc_samples[0..4095]` 里是 4096 个 12-bit 的无符号整数，范围 0~4095。

采样率约 101.8 kHz，时间窗口约 40ms（4096 / 101800 ≈ 0.0402 秒）。

---

## 第一步：去直流分量

### 做什么

计算所有 4096 个采样点的算术平均值（即直流分量），然后从每个点减去这个平均值。

### 为什么

直流分量在 FFT 频谱中表现为 bin 0 处的一个巨大峰值。如果不除掉，它的频谱泄漏（sidelobe）会淹没低频段的弱小信号。另外，后面加 Hanning 窗时，直流分量会和窗函数产生额外的低频伪影。

### 代码对应

[fft.c:51-53](adc/fft.c#L51-L53)

```c
float dc = 0.0f;
for (uint16_t i = 0; i < NR; i++) dc += (float)samples[i];
dc /= NR;
```

NR = 4096。运算量：4096 次加法 + 1 次除法。

### 数学表达

```
dc = (x[0] + x[1] + x[2] + ... + x[4095]) / 4096
x'[n] = x[n] - dc    （n = 0, 1, 2, ..., 4095）
```

结果：`x'[n]` 的平均值为零，波形围绕零点上下摆动。

---

## 第二步：加 Hanning 窗

### 做什么

把去直流后的信号逐点乘以一个两端趋近于零、中间为 1 的钟形函数。

### 为什么

FFT 隐含的假设是输入信号在时间上无限循环。4096 点的首尾如果不连续（即 `x'[0]` != `x'[4095]`），FFT 会把这个"跳跃"当成信号的一部分，产生**频谱泄漏**——能量从一个频率扩散到周围多个 bin，导致频率分辨率下降。

加窗让信号在两端平滑地衰减到零，首尾自然闭合，极大减少泄漏。

### Hanning 窗的公式

```
w[n] = 0.5 * (1 - cos(2*PI*n / 4095))     n = 0, 1, 2, ..., 4095
```

### 数值形状

| n | w[n] 计算 | w[n] 值 |
|---|----------|---------|
| 0 | 0.5 * (1 - cos(0)) | 0.000 |
| 1023 | 0.5 * (1 - cos(PI/2)) | 0.500 |
| 2047 | 0.5 * (1 - cos(PI)) | 1.000（中间最高） |
| 3071 | 0.5 * (1 - cos(3PI/2)) | 0.500 |
| 4095 | 0.5 * (1 - cos(2PI)) | 0.000 |

形状像一口倒扣的钟：两端是 0，越靠中间越大，正中间最大（=1.0）。

### 加窗的代价

Hanning 窗把信号幅度压低了。正中间点乘以 1 不变，但靠近两端的点乘以接近 0 的值，等效于损失了一部分信号能量。

Hanning 窗的 **coherent gain** = 0.5，即纯正弦信号加窗后在频域的峰值幅度是真实幅度的一半。后续 IIR 阶段的幅度计算里你会看到 `4.0 / (0.5 * N)` 那个系数，就是用 0.5 来补偿的。

### 代码对应

[fft.c:57-65](adc/fft.c#L57-L65) — 加窗和打包同时进行：

```c
for (uint16_t i = 0; i < 2048; i++) {
    float w_even = 0.5f * (1.0f - cosf(2.0f * M_PI * (2*i)     / 4095));
    float w_odd  = 0.5f * (1.0f - cosf(2.0f * M_PI * (2*i + 1) / 4095));
    float ve = ((float)samples[2*i]     - dc) * w_even;
    float vo = ((float)samples[2*i + 1] - dc) * w_odd;
    // ...
}
```

---

## 第三步：实信号打包——4096 点实数 FFT 化为 2048 点复数 FFT

### 为什么打包

FFT 的标准算法处理的是**复数**序列。如果直接对 4096 个实数做 FFT，要么浪费一半的计算能力（虚部全是零），要么用更复杂的专门实数 FFT。

打包技巧：把 4096 个实数按奇偶位置"塞进" 2048 个复数里，对 2048 点做复数 FFT（计算量大约是 4096 点的一半），然后用解包公式恢复原始的 4096 点实数 FFT 结果。

### 打包方法

把去直流并加窗后的数据两两配对，偶数下标放入复数的实部，奇数下标放入虚部：

```
z[n].real = x'[2n]     // 原始信号的偶数位置
z[n].imag = x'[2n+1]   // 原始信号的奇数位置
n = 0, 1, 2, ..., 2047
```

直观理解：你有 4096 个实数排成一行：

```
x[0], x[1], x[2], x[3], x[4], x[5], ..., x[4094], x[4095]
```

打包成 2048 个复数：

```
z[0]   = x[0]   + j*x[1]
z[1]   = x[2]   + j*x[3]
z[2]   = x[4]   + j*x[5]
...
z[2047] = x[4094] + j*x[4095]
```

### 位反转排序（Bit-Reverse）

代码中打包的同时做了**位反转排序**。这是 Radix-2 DIT (Decimation In Time) FFT 的必要预处理步骤。

**原理**：FFT 的 butterfly 运算按特定顺序访问数据，如果输入按位反转顺序排列，输出就是正常顺序，可以在原地（in-place）完成计算，不需要额外数组。

位反转：对于一个 11-bit 的索引（因为 2048 = 2^11），把它的二进制位全部倒过来。

示例：

```
原始索引 5   = 二进制 "00000000101"
位反转后    = 二进制 "10100000000" = 1280

原始索引 1024 = 二进制 "10000000000"
位反转后     = 二进制 "00000000001" = 1
```

所以 `z[5]`（对应原信号 `x[10]` 和 `x[11]`）会被存到 `fft_buf[1280]`。

### 代码对应

[fft.c:24-32](adc/fft.c#L24-L32) — 位反转函数：

```c
static uint16_t bit_reverse(uint16_t x)
{
    uint16_t rev = 0;
    for (uint8_t i = 0; i < 11; i++) {
        rev = (rev << 1) | (x & 1);
        x >>= 1;
    }
    return rev;
}
```

[fft.c:57-65](adc/fft.c#L57-L65) — 打包 + 加窗 + 位反转：

```c
for (uint16_t i = 0; i < 2048; i++) {
    // 计算 Hanning 窗系数
    float w_even = 0.5f * (1.0f - cosf(2.0f * M_PI * (2*i)     / 4095));
    float w_odd  = 0.5f * (1.0f - cosf(2.0f * M_PI * (2*i + 1) / 4095));
    // 去直流并加窗
    float ve = ((float)samples[2*i]     - dc) * w_even;
    float vo = ((float)samples[2*i + 1] - dc) * w_odd;
    // 位反转排序
    uint16_t rev = bit_reverse(i);
    fft_buf[rev].real = ve;  // 打包到实部
    fft_buf[rev].imag = vo;  // 打包到虚部
}
```

---

## 第四步：2048 点 Radix-2 DIT 复数 FFT

### 整体结构

2048 = 2^11，需要 11 个 stage（级）。

| Stage | step | half | 每组 butterfly 数 | 组数 |
|-------|------|------|-------------------|------|
| 1 | 2 | 1 | 1 | 1024 |
| 2 | 4 | 2 | 2 | 512 |
| 3 | 8 | 4 | 4 | 256 |
| ... | ... | ... | ... | ... |
| 10 | 1024 | 512 | 512 | 2 |
| 11 | 2048 | 1024 | 1024 | 1 |

### Butterfly 核心运算

每个 butterfly 操作两个复数 `A` 和 `B`，产生两个输出：

```
输入:  A = fft_buf[idx]        （"上"输入）
       B = fft_buf[idx+half]   （"下"输入）
       W = 旋转因子             （复数）

计算:
  T = B * W                        （复数乘法）
  fft_buf[idx]       = A + T      （和）
  fft_buf[idx+half]  = A - T      （差）

旋转因子:
  W(k) = cos(2*PI*k/2048) - j*sin(2*PI*k/2048)
```

### 复数乘法展开

```
B * W = (B.real + j*B.imag) * (W.real + j*W.imag)

实部 = B.real * W.real - B.imag * W.imag
虚部 = B.real * W.imag + B.imag * W.real
```

代码：

```c
float tr = fft_buf[idx+half].real * tw_r - fft_buf[idx+half].imag * tw_i;
float ti = fft_buf[idx+half].real * tw_i + fft_buf[idx+half].imag * tw_r;
fft_buf[idx+half].real = fft_buf[idx].real - tr;
fft_buf[idx+half].imag = fft_buf[idx].imag - ti;
fft_buf[idx].real += tr;
fft_buf[idx].imag += ti;
```

### 以 8 点 FFT 为例（3 级）

```
输入 (位反转后): z[0], z[4], z[2], z[6], z[1], z[5], z[3], z[7]

Stage 1 (step=2, half=1):
  butterfly(z[0], z[4])  butterfly(z[2], z[6])
  butterfly(z[1], z[5])  butterfly(z[3], z[7])

Stage 2 (step=4, half=2):
  butterfly(z[0], z[2])  butterfly(z[4], z[6])
  butterfly(z[1], z[3])  butterfly(z[5], z[7])

Stage 3 (step=8, half=4):
  butterfly(z[0], z[1])  butterfly(z[2], z[3])
  butterfly(z[4], z[5])  butterfly(z[6], z[7])

输出 (正常顺序): Z[0], Z[1], Z[2], Z[3], Z[4], Z[5], Z[6], Z[7]
```

2048 点就是这个模式扩展到 11 级。

### 旋转因子的对称性优化

2048 点 FFT 需要 2048 个旋转因子（从 W^0 到 W^2047）。利用三角函数恒等式：

```
cos(theta + PI/2) = -sin(theta)
sin(theta + PI/2) =  cos(theta)
```

所以只预计算前 512 个（0 到 PI/2 范围）。超过 512 时通过取反和交换实虚部得到。

```c
if (tw_idx < 512) {
    tw_r = twiddle[tw_idx].real;
    tw_i = twiddle[tw_idx].imag;
} else {
    uint16_t base = tw_idx - 512;
    tw_r =  twiddle[base].imag;   // cos(theta+PI/2) = -sin(theta), 符号简化后
    tw_i = -twiddle[base].real;   // sin(theta+PI/2) =  cos(theta)
}
```

### 预计算旋转因子

[fft.c:34-43](adc/fft.c#L34-L43) — 只在首次调用时计算一次：

```c
void fft_init(void)
{
    if (fft_initialized) return;
    for (uint16_t i = 0; i < 512; i++) {
        float angle = -2.0f * M_PI * i / 2048;
        twiddle[i].real = cosf(angle);   // cos(-2*PI*i/2048)
        twiddle[i].imag = sinf(angle);   // sin(-2*PI*i/2048)
    }
    fft_initialized = true;
}
```

注意负号：`angle = -2*PI*i/2048`，这是 DFT 定义中的标准方向。FFT 实际上计算的是 DFT：

```
Z[k] = sum_{n=0}^{N-1} z[n] * exp(-j*2*PI*k*n/N)
```

### 计算量

每个 butterfly：1 次复数乘法（4 次实数乘法 + 2 次实数加法）+ 2 次复数加法（4 次实数加法）。

总计：2048 * 11 = 22528 次 butterfly ≈ 90K 次实数乘法 + 90K 次实数加法。软件浮点，在 MSPM0G3507 的 80MHz Cortex-M0+ 上需要一定时间。

### 代码对应

[fft.c:68-93](adc/fft.c#L68-L93)

```c
for (uint16_t stage = 1; stage <= 11; stage++) {
    uint16_t step = 1U << stage;
    uint16_t half = step >> 1;
    for (uint16_t group = 0; group < 2048; group += step) {
        for (uint16_t pair = 0; pair < half; pair++) {
            uint16_t idx   = group + pair;
            uint16_t tw_idx = pair * (2048 / step);
            // 查旋转因子 + butterfly 运算
        }
    }
}
```

---

## 第五步：解包——从 Z[k] 恢复 X[k]

### 为什么需要解包

做完 2048 点复数 FFT 后，`fft_buf[k]` 里是 `z[n]` 的频谱 `Z[k]`，不是原始实数信号 `x[n]` 的频谱 `X[k]`。需要通过数学恒等式从 `Z[k]` 推算出 `X[k]`。

### 解包公式推导

原始 4096 点实数 DFT 的定义：

```
X[k] = sum_{n=0}^{4095} x'[n] * exp(-j*2*PI*k*n/4096)
```

把 n 按奇偶拆分：`n=2m` 和 `n=2m+1`，得到：

```
让 z[m] = x'[2m] + j*x'[2m+1]
则:
Z[k] = FFT(z)   (2048 点复数 FFT)

X[k] = 0.5*(Z[k] + conj(Z[2048-k])) - 0.5j*(Z[k] - conj(Z[2048-k])) * exp(-j*2*PI*k/4096)
```

### 实现中的拆解

```c
for (uint16_t k = 0; k < 2048; k++) {
    uint16_t ko = (k == 0) ? 0 : (2048 - k);

    float a = fft_buf[k].real,  b = fft_buf[k].imag;   // Z[k]
    float c = fft_buf[ko].real, d = fft_buf[ko].imag;  // Z[ko]

    // U = 0.5 * (Z[k] + Z*[ko])
    float Ur = 0.5f * (a + c);   // 实部: 0.5*(a + c)
    float Ui = 0.5f * (b - d);   // 虚部: 0.5*(b - d), 注意 conj 的符号

    // V = 0.5 * (Z[k] - Z*[ko])
    float Vr = 0.5f * (a - c);   // 实部: 0.5*(a - c)
    float Vi = 0.5f * (b + d);   // 虚部: 0.5*(b + d), 注意 conj 的符号

    // theta = 2*PI*k / 4096
    float ct = cosf(2.0f * M_PI * k / 4096);
    float st = sinf(2.0f * M_PI * k / 4096);

    // X[k] = U + V * (cos(theta) + j*sin(theta)) 的变体
    // 注意 -0.5j 乘法的展开
    fft_buf[k].real = Ur + Vi * ct - Vr * st;
    fft_buf[k].imag = Ui - Vr * ct - Vi * st;
}
```

### 为什么 ko 不会被覆盖

遍历是 k=0 → 2047 升序。`ko = 2048 - k`。当 k=0 时 ko=0；当 k>0 时 ko ≤ 2047。

重点：当 `k < 1024` 时，`ko > 1024`——即每次处理 k 时，ko 都在后半段（k ≥ 1024 的区域）。升序遍历意味着当我们修改 `fft_buf[k]` 时，`fft_buf[ko]` 要么已经被处理过（ko < k 的情况在 k > 1024 时发生），这个处理顺序已经考虑了覆盖安全。

### 物理含义

解包后 `X[k]` 是原始 4096 个实数采样点的一维离散傅里叶变换结果：

- `X[k].real` 和 `X[k].imag` 共同表示了频率 `k * fs/4096` 处的**幅度和相位**
- `|X[k]| = sqrt(real^2 + imag^2)` 正比于该频率成分的幅度（单位：ADC code）
- 因为输入是实数信号，`X[k]` 和 `X[4096-k]` 是共轭对称的，只需要 k=0 到 2047 就够了

### "bin"的概念

bin 编号 k 对应的实际频率：

```
f(k) = k * fs / N = k * 101800 / 4096 ≈ k * 24.85 Hz
```

| bin k | 频率 (Hz) |
|-------|-----------|
| 1 | ~24.85 |
| 4 | ~99.4 |
| 40 | ~994 |
| 100 | ~2485 |
| 483 | ~12000 (频率上限) |
| 2047 | ~50850 (Nyquist 极限 = fs/2) |

**频率分辨率** = `fs/N = 101800/4096 ≈ 24.85 Hz`。这就是 FFT 在没有插值情况下的"眼睛度数"——两个频率要相差 ≥ ~25Hz 才能在频谱上被区分开。

---

## 第六步：双峰搜索（`fft_find_two_peaks`）

### 做什么

在 `X[1]` 到 `X[2047]` 的幅度谱中，找幅度最大的两个局部极大值。这两个局部极大值对应的就是输入信号中两个最强正弦波分量的频率。

### 搜索范围

```c
start_bin = 80 * 4096 / 101800 ≈ 3   // 从 bin 2 开始（跳过 DC 和极低频）
end_bin   = 12000 * 4096 / 101800 ≈ 483
```

### 局部极大值判定

对每个 bin i，检查它是否比左右邻居都大：

```c
float left  = X[i-1].real^2 + X[i-1].imag^2;   // |X[i-1]|^2
float mid   = X[i].real^2   + X[i].imag^2;     // |X[i]|^2
float right = X[i+1].real^2 + X[i+1].imag^2;   // |X[i+1]|^2

if (mid > left && mid >= right) {
    // i 是一个局部极大值 → 候选峰
}
```

这里直接用**幅度平方**比较，省掉了开根号（sqrt 很贵）。

### 选 Top 2

维护两个峰值变量：
- `max1` / `peak1`：第一高峰（最大峰）
- `max2` / `peak2`：第二高峰

关键规则：两个峰之间必须至少间隔 **2 个 bin**。Hanning 窗的主瓣约占 4 个 bin 宽度，如果不设最小间距，同一个真实信号的 3~4 个相邻 bin 可能被当成多个"峰"。

```c
const uint16_t MIN_SEPARATION = 2;

if (mid > max1) {
    // 发现新的最大峰 → 原 max1 可能降级为 max2
    if (max1 > 0 && (peak1 和 i 的距离 >= 2)) {
        max2 = max1;  peak2 = peak1;
    }
    max1 = mid;  peak1 = i;
} else if (mid > max2) {
    if (peak1 和 i 的距离 >= 2) {
        max2 = mid;  peak2 = i;
    }
}
```

如果找不到第二个峰（输入只有一个信号），`peak2` 直接等于 `peak1`，退化处理。

### 最终排序

```c
if (f1 < f2) {
    *freq1 = f1; *freq2 = f2;   // freq1 总是较低的频率
    *bin1  = peak1; *bin2  = peak2;
} else {
    *freq1 = f2; *freq2 = f1;
    *bin1  = peak2; *bin2  = peak1;
}
```

### 代码对应

[fft.c:176-260](adc/fft.c#L176-L260)

---

## 第七步：Jacobsen 频率插值

### 为什么需要插值

bin 编号只能给出频率的整数倍近似（~25 Hz 的倍数）。假如 bin 100 对应 2485 Hz，bin 101 对应 2510 Hz——但如果真实频率是 2498 Hz 呢？用 bin 100 直接估出来偏差 13 Hz，这在精密测量中不可接受。

Jacobsen 插值利用**当前 bin 及其相邻 bin 的复数 FFT 值**，算出信号频率相对于 bin 中心的小数偏移量 delta。

### 原理（直觉版）

FFT 的 bin 幅度响应像一个 sinc 函数。信号频率恰好落在 bin k 中心时，相邻 bin k-1 和 k+1 的复数幅度关于 k 对称。当信号频率偏移时，这种对称被打破——偏移的方向和大小编码在了三个相邻复数值的相对关系中。

### 计算步骤

```
输入:
  X[k]   = 峰值 bin 的复数值 (fft_buf[bin])
  X[k-1] = 左边 bin 的复数值
  X[k+1] = 右边 bin 的复数值

Step 1: 计算差分向量的实部和虚部
  n_real = X[k+1].real - X[k-1].real
  n_imag = X[k+1].imag - X[k-1].imag

Step 2: 计算二阶差分向量的实部和虚部
  d_real = 2*X[k].real - X[k-1].real - X[k+1].real
  d_imag = 2*X[k].imag - X[k-1].imag - X[k+1].imag

Step 3: 计算小块偏移 delta
  denom = d_real^2 + d_imag^2

  if denom < 1e-12:
      delta = 0.0             // 数值退化，放弃插值
  else:
      delta = (n_real*d_real + n_imag*d_imag) / denom

Step 4: 裁剪 delta 到 [-0.5, 0.5]
  if delta >  0.5  →  delta = 0.5
  if delta < -0.5  →  delta = -0.5

Step 5: 最终频率
  freq = (k + delta) * fs / 4096
```

### delta 的直观含义

```
delta = -0.3  → 真实频率在 bin k 中心左侧 30% 处
delta =  0.0  → 真实频率正好在 bin k 中心
delta = +0.4  → 真实频率在 bin k 中心右侧 40% 处
```

插值后的频率分辨率远高于 24.85 Hz 的 bin 间距。在良好信噪比条件下，精度可以达到亚 Hz 级别。

### 代码对应

[fft.c:129-146](adc/fft.c#L129-L146)

```c
static float fft_interpolate_freq(uint16_t bin)
{
    if (bin < 1 || bin >= 2047) {
        return bin * 101800.0f / 4096;   // 边界不插值
    }
    float nr = fft_buf[bin+1].real - fft_buf[bin-1].real;
    float ni = fft_buf[bin+1].imag - fft_buf[bin-1].imag;
    float dr = 2.0f*fft_buf[bin].real - fft_buf[bin-1].real - fft_buf[bin+1].real;
    float di = 2.0f*fft_buf[bin].imag - fft_buf[bin-1].imag - fft_buf[bin+1].imag;
    float denom = dr*dr + di*di;
    if (denom < 1e-12f) {
        return bin * 101800.0f / 4096;
    }
    float delta = (nr*dr + ni*di) / denom;
    if (delta >  0.5f) delta =  0.5f;
    if (delta < -0.5f) delta = -0.5f;
    return (bin + delta) * 101800.0f / 4096;
}
```

---

## 第八步：FFT Bin 幅度换算（`fft_bin_to_pp_mv`）

这个函数将 FFT 结果转换为峰峰值毫伏（mVpp），用于幅度校验。

[fft.c:262-294](adc/fft.c#L262-L294)

### 步骤

**1. 取 ±2 bin 的能量和**

Hanning 窗会把能量分散到主瓣的多个 bin 中，所以需要累积峰值周围的 5 个 bin（bin-2 到 bin+2）的能量：

```c
float energy = 0.0f;
for (int i = bin-2; i <= bin+2; i++) {
    energy += fft_buf[i].real^2 + fft_buf[i].imag^2;
}
float mag = sqrtf(energy);   // 幅度 = sqrt(能量)
```

**2. Jacobsen delta 补偿**

和频率插值一样，bin 位置的小数偏移也会影响幅度读数。计算 delta，然后用校正系数补偿：

```c
correction = 1.0 / (1.0 - 0.5 * delta^2)
```

当 delta=0（频率正好在 bin 中心）时 correction=1，不需要补偿。
当 delta=0.3 时 correction ≈ 1.047，幅度被压低约 5%，需要拉回来。

**3. 转换为峰峰值**

```c
pp_codes = 8.0 * mag * correction / 4096
```

这里 `8.0 / 4096` 是 DFT 幅值与信号峰峰值之间的换算系数：
- `2/N`：单边谱峰值的标准系数（实信号，N 个采样点，单边谱峰值 = 2/N * |X[k]|）
- `*4`：代码中使用 `(4/(coherent_gain*N))` 的形式，即 `8.0/N`，这里的 8 包含了 Hanning 窗补偿（coherent_gain=0.5，所以 4/0.5=8）

```c
return pp_codes * 3300.0f / 4095;   // code → mV
```

---

## FFT 完整流程总结

```
4096 个 ADC 采样值 (0~4095)
    │
    ├─ Step 1: 减直流 → x'[n] 均值为零
    │
    ├─ Step 2: 乘 Hanning 窗 → 两端平滑到零，消除频谱泄漏
    │
    ├─ Step 3: 奇偶打包 + 位反转 → 2048 个复数 z[n]（乱序）
    │
    ├─ Step 4: 11 级 Radix-2 DIT FFT → Z[0..2047]（复数频谱，有序）
    │
    ├─ Step 5: 解包 Z[k] → X[k]（原始实数信号的频谱）
    │
    ├─ Step 6: 计算幅度谱 |X[k]| → 扫描找 Top 2 局部极值
    │         MIN_SEPARATION=2 防止同一信号被拆分
    │
    ├─ Step 7: Jacobsen 插值 → 精确频率（突破 bin 分辨率 24.85 Hz）
    │
    └─ Step 8: fft_bin_to_pp_mv → 幅度校验（±2bin 能量 + delta 补偿）

输出: fft_freq1, fft_freq2 (作为后续 IIR 滤波器的中心频率输入)
```

---

## 内存占用

| 数组 | 大小 | 说明 |
|------|------|------|
| `fft_buf[2048]` | 16 KB | 复数 FFT 缓冲区 (每个 complex_t 8 字节) |
| `twiddle[512]` | 4 KB | 预计算旋转因子 |
| `g_adc_samples[4096]` | 8 KB | ADC 原始采样数据 (uint16_t) |

总计约 28 KB，在 MSPM0G3507 的 32 KB SRAM 范围内可以正常工作。
