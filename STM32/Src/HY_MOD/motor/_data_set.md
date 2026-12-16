# 霍爾邊界校正 (hall_bound) — SIM 模式操作流程

用途：量測 `MotorModelData.hall_angle_comp` (霍爾正轉補償角)。
換馬達、重裝 Hall、或 FOC 換相處 Iq 有 6 倍電頻跳動時執行。

---

## 1. 原理

```
模擬 (程式推進)                                 真實 (Hall 觀測)
curr×60° + sim_rad ─FOC (Vd)─► 定子磁場 d 軸 ─拖動─► 轉子 ─► Hall 腳 ─► hall_bound_last
        = d_rad                                (落後 δ)
```

- `MOTOR_CTRL_FOC_HALL_TEST` (與 `MOTOR_CTRL_FOC_ROT_AUTO` 輸出相同) 以固定電壓 Vd = `MOTOR_FOC_VDQ_VOLTAGE` 把定子磁場 d 軸放在模擬角度上，
  `MOTOR_SENSOR_SIM_AUTO` 依 `ref_rpm` 讓角度勻速旋轉，轉子磁極被 d 軸吸住跟著轉。
- 每個 PWM 週期 FOC 運算後輪詢實際 Hall 腳 (`motor_rotor_hall_test_cbi`)，與上次讀值 (`history.hall_bound_last`) 比較；
  實際 Hall 跨越邊界的瞬間，記錄當下的磁場角 `foc.d_rad`：
  - `history.hall_bound[dir][k]`：最新一筆邊界角 (rad)
  - `history.hall_bound_cnt[dir][k]`：累計次數
  - `dir`：0 = 正轉 (Hall 扇區遞增)，1 = 反轉 (遞減)
  - `k`：邊界編號，扇區 k ↔ k+1 之間 (正反轉共用編號)
- 轉子落後磁場 δ (摩擦、頓轉、負載)：正轉時磁場在前，反轉時磁場在後。
  **正反轉平均可抵消 δ**，因此兩個方向都必須量。

> 必須用 SIM 感測模式：若用 HALL_EXTI / HALL_PWM_T，FOC 角度本身來自 Hall (含 comp)，
> 磁場會跟著 Hall 走，量到的只是自己的補償值 (循環論證)。
> 也不要用 SIM_AUTO_HALL：其 d_rad 為插值角度，不是精確的磁場角。

---

## 2. 操作步驟

### 2.1 設定模式

覆寫 `motor_start_spin` (或 debugger 直接寫 `motor_h` 對應欄位)：

```c
void motor_start_spin(MotorParam *motor)
{
    motor_set_ctrl_mode(motor, MOTOR_CTRL_FOC_HALL_TEST);
    motor_set_rotor_mode(motor, MOTOR_SENSOR_SIM_AUTO);
    motor_set_rotate_mode(motor, MOTOR_ROTATE_NORMAL);
    motor_set_speed(motor, 10.0f);   // 低速, 正轉
}
```

- 只有 `MOTOR_CTRL_FOC_HALL_TEST` 會輪詢 / 記錄 (由 `motor_pwm_cb` 呼叫)，其餘模式完全不使用 hall_bound；
  切入 HALL_TEST 或切換感測模式時第一次讀值只當起點。
- 感測模式須為 SIM_AUTO (或 SIM_MANUAL)，其他感測模式下不記錄。
- `MOTOR_CTRL_FOC_ROT_AUTO` 輸出相同但不記錄邊界，只單純模擬旋轉。
- `ref_rpm` = 磁場轉速 (輸出軸 RPM)，正負決定方向。

### 2.2 清除舊資料

debugger 將 `motor_h.history.hall_bound` 與 `hall_bound_cnt` 全部寫 0。

### 2.3 正轉量測

1. 給正轉速度 (例：CAN `0x140` EXT `02 00 41 20 00 00` = +10 RPM)。
2. 確認轉子確實跟著轉 (目視 / `hall_bound_cnt[0][*]` 持續增加)。
3. 跑到 `hall_bound_cnt[0][0..5]` 各累積數百次。

### 2.4 反轉量測

1. 給反轉速度 (例：`02 00 C1 20 00 00` = −10 RPM)，速度大小與正轉相同。
2. 跑到 `hall_bound_cnt[1][0..5]` 各累積數百次。

### 2.5 檢查資料

- 同方向 6 個邊界的 cnt 應接近；某邊界明顯偏少 → 漏換相 / 跳格 / Hall 訊號問題。
- 只有單向有 cnt → 該方向轉子沒跟上，見第 5 節。
- 讀出 `hall_bound[0][k]`、`hall_bound[1][k]` (rad，換算度 = × 57.2958)。

---

## 3. 計算

對每個邊界 k (角度皆在 [0°, 360°)，注意跨 0°/360° 先修正)：

| 量 | 公式 |
|---|---|
| 真實邊界 B_k | (正轉_k + 反轉_k) / 2 |
| 落後角 δ_k | (正轉_k − 反轉_k) / 2 |
| 補償角 comp_k | B_k − (k+1)·60° |

- `comp = 6 個 comp_k 的平均` (取 [0°, 360°)，跨 0° 時先展開再平均)。
- 邊界與理想等距 60° 的偏差 (comp_k 之間的差) 即 Hall 安裝誤差，一般 ±3° 內。
- δ 應為正且各邊界接近；δ 很大代表拖動力矩不足或負載大。

> comp 的意義：正轉剛進入扇區 k+1 時 (rad_acc = 0)，
> `d_rad = (k+1)·60° + comp` 應等於真實邊界 B_k。

### 範例 (motor_agv)

| k | 正轉 | 反轉 | 2δ | 真實邊界 | comp |
|---|---|---|---|---|---|
| 0 | 17.2° | 278.2° | 99.0° | 327.7° | 267.7° |
| 1 | 80.5° | 344.2° | 96.3° | 32.4° | 272.4° |
| 2 | 137.9° | 44.8° | 93.1° | 91.4° | 271.4° |
| 3 | 196.4° | 99.2° | 97.2° | 147.8° | 267.8° |
| 4 | 260.2° | 164.7° | 95.5° | 212.5° | 272.5° |
| 5 | 317.2° | 224.6° | 92.6° | 270.9° | 270.9° |

平均 comp ≈ 270.5° → `.hall_angle_comp = PI_DIV(6) * 9.0f` (270°)。

---

## 4. 寫入與驗證

1. 填入 `HY_MOD/motor/basic.c` 該型號的 `.hall_angle_comp` (以 `PI_DIV(6) * x` 表示)。
2. 改回 `HALL_EXTI` (或 `HALL_PWM_T`) + FOC 閉環運轉：
   - `iq_fbk` 不應有 6 倍電頻的週期跳動 (每次換相角度跳變)。
   - 同轉速同負載下，正轉與反轉的 |Iq| 應接近 (方向補償正確)。
   - `id_fbk` 應在 0 附近。

---

## 5. 注意事項

- **速度要低**：讓轉子能穩定跟隨、δ 穩定。轉子跟不上 (滑步 / 抖動) 時降低 `ref_rpm`。
- **電壓**：Vd 固定為 `MOTOR_FOC_VDQ_VOLTAGE` (預設 0.15 pu)。拖不動可在 `main/config.h` 調高，
  但堵轉時電流 ≈ Vd / R，需監測相電流與溫度，量完即停。
- **方向切換**：正反轉切換時讓轉子先停穩，避免切換瞬間的錯誤跳變記入 (cnt 數百次時影響極小，
  也可切換後再清除該方向資料)。
- **停轉保護**：SIM 模式下霍爾計時器溢位 (一次 60° 推進時間超過溢位週期) 仍會觸發停轉保護
  (轉速回授歸零、PID 重置)；HALL_TEST 為開環，不影響量測，但極低速時可留意。
- `hall_bound` 只保留最新一筆 (覆寫)，不是平均；需要統計時可在 debugger 多次讀取。
