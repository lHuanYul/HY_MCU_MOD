# HFI + ESMO 混合式無感測控制：程式碼與論文對照

- 程式：`最終版本以防萬一20260805/`（TI F28379D 雙核 CCS 專案）
  - 下文 `cpu1/` = `最終版本以防萬一20260805/empty_driverlib_project_cpu1/`
  - 下文 `cpu2/` = `最終版本以防萬一20260805/empty_driverlib_project_cpu2/`
- 論文：`論文/2026-1115周宗呈_混合式無感測馬達控制之研究.pdf`（逢甲大學，2026-11，初稿）
- 「無感測」指不使用位置感測器（Hall／編碼器），只用相電流、電壓命令與馬達模型推估轉子角度。

---

## 0. 系統總覽

| 項目 | 論文 | 程式 |
|---|---|---|
| 控制器 | F28379D 雙核，200 MHz（表 4.8） | 同左 |
| PWM | 20 kHz | `cpu1/config/system_parameters.h` `SYS_PWM_FREQUENCY_HZ = 20000` |
| CPU1 控制中斷 | 5 kHz，上限 200 µs；實測最大 163.73 µs（7.2） | `SYS_CONTROL_HW_TRIGGER_FREQUENCY_HZ = 5000`，SOCA 每 4 個 PWM 週期觸發一次 |
| CPU1 工作 | ADC、FOC、HFI、接棒管理、SVPWM、保護 | `cpu1/control/control_foc.c`（約 3 萬行）、`control_hfi_observer.c` |
| CPU2 工作 | 2.5 kHz 執行 ESMO 與 PLL，經共享 RAM／IPC 回傳 | `cpu2/control/control_esmo_observer.c`（`ESMO_NOMINAL_DT_S = 0.0004`） |
| 速度 PI | ESMO 完整接管後 1.25 kHz，一般閉迴路 125 Hz | `cpu1/control/control_speed_pi.c` |
| 馬達 | 36 V／350 W 外轉子輪轂馬達，40 極（20 極對）（4.2） | — |
| 監控 | Python GUI（PyQtGraph，SCI-A 460800 baud，0xAA55 + CRC16）（4.9.3） | `cpu1/comm/comm_uart_telemetry.c` |

> ⚠️ **時基不一致**：`system_parameters.h` 的註解寫明是「Temporary 5-kHz compatibility mode」。硬體中斷是 5 kHz，但 `SYS_CONTROL_ISR_FREQUENCY_HZ` 仍等於相容時基 10 kHz。
> - HFI 觀測器的 `SENSORLESS_FAST_DT_S`、`SENSORLESS_FAST_ISR_HZ` 都由這個 10 kHz 算出。
> - 相位累加與 PLL 用的是實測 dt（200 µs），所以頻率本身正確。
> - 但用「樣本數」計算的 hold、timeout（例如 `inactive_hold_samples`、`pll_hold_samples`），實際時間約是設計值的 2 倍。

---

## 1. 為什麼要混合（論文 3.1）

- 反電動勢幅值 |e| ≈ |ωe|·ψf（式 3-1）。零速附近幾乎沒有訊號，電阻壓降、死區和量測偏移反而成為主要成分。
- HFI 主動注入已知的高頻電壓，用凸極造成的高頻阻抗差取得位置，不依賴轉速。
- 因此低速用 HFI、中高速用 ESMO，交疊區以「有效性 + 遲滯 + 持續時間」決定切換，而不是在單一轉速點硬切。

---

## 2. HFI 高頻注入（論文 3.2 ↔ `cpu1/control/control_hfi_observer.c`）

### 2.1 前提：馬達要有凸極（論文 3.2.1、4.3.2）

- 高頻阻抗 Zh,d/q ≈ Rs + jωh·Ld/q（式 3-2）。Ld ≠ Lq 時，注入電壓產生的電流響應就和轉子位置有關。
- 論文用 DE-5000 LCR 表在 1 kHz 做靜態角度掃描，凸極率 S = (Lmax − Lmin)/(Lmax + Lmin)：
  - 1 kHz：Lmax 1406–1420 µH、Lmin 1135–1146 µH，**S ≈ 10.66%**
  - 10 kHz：S ≈ 10.36%
  - 100 kHz：S ≈ 5.86%
  - 這是選用約 1 kHz 注入頻率的依據。
- 凸極比只有約 0.1，訊號很弱。這解釋了程式裡為什麼有大量的 ready、confidence、hold 機制，以及增益 5 的放大。

### 2.2 注入（式 3-3～3-6 ↔ `updateHfi()`，約 L1290）

| 論文 | 程式 |
|---|---|
| φh[k] = wrap(φh[k−1] + 2π·fh·Ts)（3-3） | `phase_inc_rad = 2π·freq_Hz·update_dt_s`，dt 由 `BoardF28379D_Timer_getTickUs()` 實測，只接受 20–500 µs |
| vh = Vh·sin φh（3-4） | `g_hfi_vd_inject_dbg = s_hfi_exc_mag_actual_V * sinf(s_hfi_phase)` |
| vα* = vα,FOC + vh·cos θh；vβ* = vβ,FOC + vh·sin θh（3-5、3-6） | `control_foc.c` 約 L25235：`valpha += hfi_vd_inj*cos(hfi_theta_inj)`；`vbeta += hfi_vd_inj*sin(hfi_theta_inj)` |
| fh = 1.0 kHz、Vh = 1.2 V（表 4.10） | `g_hfi_exc_freq_Hz = 1000`（限 10–2000）、`g_hfi_exc_mag_V = 1.2`（限 ≤ 1.5 V） |

程式另外做了幾件事：
- **啟用遲滯**：電頻率 ≤ `g_hfi_high_speed_Hz`（20 Hz）時開；> 25 Hz 並連續 200 個樣本才關。
- **振幅斜坡**：開啟時以約 10 ms、強制關閉時以約 20 ms 的時間常數做一階淡入淡出。
- **注入比例**：`g_hfi_injection_scale_apply` 提供 0–1 的注入比例。論文第 5 章「HFI 注入比例 1→0」就是由它控制。
- **相位延遲處理**：本次 ISR 讀到的 ADC 電流對應上一週期的注入相位，所以解調用 `s_hfi_phase_for_demod`（上一拍相位），之後才把相位推進到下一拍。

> 5 kHz 中斷配 1 kHz 載波，**每個載波週期只有 5 個點**，注入電壓是 5 階的階梯狀正弦。解調結果對延遲很敏感，這也是為什麼需要 −60° 的解調相位補償。

### 2.3 同步解調（式 3-7～3-10 ↔ `updateHfiAngleTracking()`，約 L622–L1289）

1. **轉到注入軸**：`id = iα·cosθinj + iβ·sinθinj`；`iq = −iα·sinθinj + iβ·cosθinj`。
2. **取出高頻成分**：`id_hf = id − LPF_slow(id)`，`iq_hf` 同理。慢速 LPF 的 alpha = `g_hfi_demod_lpf_alpha × 0.1` ≈ 0.008，效果等於高通。
3. **同步解調（對應 3-7、3-8）**
   - D = LPF[id_hf·sin(φh + φd)]，Q = LPF[iq_hf·sin(φh + φd)]
   - φd = `g_hfi_demod_phase_deg = −60°`（論文的「解調相位補償角」）
4. **角度誤差**
   - 論文（3-9）：εHFI ≈ kh·sin(2Δθ)
   - 程式：`theta_err = HFI_QERR_TO_RAD_GAIN(5) · atan2(Q, |D|)`，限制在 ±π/2
   - 程式除以 |D| 做了振幅正規化，結果不受 Vh、fh、L 絕對值影響。
   - 理論上 Q/D ≈ ΔL·sin2Δθ / (ΣL − ΔL·cos2Δθ)。在 S ≈ 0.1 時比值很小，用增益 5 拉回接近 rad 的尺度。**論文沒有提到這個 5**，它和凸極率綁在一起。
5. **量測角（對應 3-10）**：`theta_axis_meas = wrap(θused − θerr)`。

輔助路徑：程式另有「αβ 正、負半週平均相減」的 `ab_*` 路徑（註解寫 VESC-like）。這條路徑**只用於除錯觀察**，不參與角度輸出。論文 3.2.2 明確說最終採用正弦載波，而不是方波，與此一致。

### 2.4 Carrier Readiness 與 PLL（論文 3.2.2 末段）

論文提到「Carrier Readiness、Confidence 與連續有效計數，用來防止暫態雜訊立即取得角度控制權」。程式的對應做法：

- **ready 判定**
  - 載波幅值 `s_hfi_carrier_mag_lpf ≥ g_hfi_ready_carrier_A`（0.030 A）時，ready 計數加 1。
  - 計數 ≥ `g_hfi_ready_count_min`（240 次，在 5 kHz 下約 48 ms）才視為 ready。
  - 幅值低於門檻的 75% 並持續一段時間，計數才開始遞減（遲滯）。
- **PLL**
  - 誤差先折到 [−π/2, π/2]，避免 0／180° 分支跳動時把 ±π 打進 PLL。
  - PI 參數 `g_hfi_pll_kp = 60`、`g_hfi_pll_ki = 900`。
  - 積分有條件式防飽和：|err| ≥ 0.5 rad 時只允許積分往縮小的方向走。
  - ω 上限 = 2π·fh。
- **重新鎖定**：`HfiObserver_prepareReacquire()` 會帶入種子角與種子速度（論文 5.6 回交時，HFI 重新鎖定用的就是這個）。
- 程式有大量 hold、streak 計數器，目的是短暫失效時凍結狀態，而不是立刻重置。

### 2.5 180° 磁極歧義（論文 3.2.3）

- sin(2Δθ) 只能辨識轉子「磁軸」，θ 和 θ + π 的解調結果相同。
- **候選角**：`updateHfiThetaForFocAlignment()`（約 L272）建立 cand0 = θcorr、cand1 = wrap(θcorr + π)。
- **有 Hall 時**：選離 Hall 角度較近的候選角，並套用遲滯，連續 `HFI_BRANCH_SWITCH_CONFIRM_SAMPLES`（60）個樣本確認才切換。
- **論文最終實驗走 Hall-Independent 路徑**，Hall 不參與控制角或分支判定。起轉預設用 cand0，接著做「**運動方向驗證 + π 分支重試**」：
  - 起轉 800 ms 內，若 |轉速命令| ≥ 20 rpm、|HFI 量測速度| ≥ 3.5 rpm，且量測方向與命令方向持續相反 60 ms：
    1. 轉矩歸零
    2. 重置 HFI PLL 與速度狀態
    3. 翻轉分支後重新取得角度
  - 程式位置：`control_foc.c` 約 L5517 的 `reverse_start_check`（800 ms、20 rpm、3.5 rpm）。
  - 相關參數：`g_esmo_hall_free_hfi_dir_check_rpm = 8`、`g_esmo_hall_free_hfi_dir_retry_rest_ms = 150`。
  - 後段保護：以 8 rpm、60 ms 偵測持續反向。若已達命令速度的 60% 且 ≥ 20 rpm，短暫的速度符號雜訊不再觸發翻轉。
- 論文自己的定位：這是「起轉後的錯向分支校正」，**不是靜止時的絕對磁極辨識**。沒有實作 N/S 脈衝辨識，起轉時有機率先往反方向小幅轉動，才被修正。

---

## 3. ESMO 增強型滑模觀測器（論文 3.3、6.1、6.2 ↔ `cpu2/control/control_esmo_observer.c`）

論文定義：ESMO 不是另一套物理模型，而是在 SMO 上加入邊界層飽和、電壓電流同步匹配濾波、EMF 濾波、PLL 與有效性判定。

### 3.1 電流模型與滑動項（式 3-11～3-13 ↔ `EsmoObserver_update()`，約 L579）

| 論文 | 程式 |
|---|---|
| L·dî/dt = v − R·î + z（3-11，依 CPU2 符號定義） | `ihat_cand = (ihat + dt/L·(v + k_lin·i)) / (1 + dt/L·(R + k_lin))` |
| ierr = i − î（3-12） | `ierr_alpha = ialpha - s_ihat_alpha` |
| z = Kslide·sat(ierr/φ)（3-13） | 先假設在線性區求 î；若 \|ierr\| > boundary，改用 ±Kslide 的飽和公式重算 |
| Backward-Euler 提高 2.5 kHz 下的穩定裕度 | 隱式解。註解說明 K/φ ≈ 42 Ω ≫ R，前向 Euler 會發散 |
| Rs = 0.26 Ω、Ls = 0.650 mH、Kslide = 25、φ = 0.60 A（表 4.2、4.10） | `g_esmo_Rs_ohm = 0.26`、`g_esmo_Ls_H = 0.00065`、`g_esmo_Kslide = 25`、`g_esmo_boundary_A = 0.60` |

- 論文 4.3.1 量得線對線電阻平均 0.51977 Ω，換算相電阻 0.25988 Ω，與 Rs = 0.26 Ω 一致。
- 表 4.2 註明 Ls = 0.650 mH 是「實機辨識採用值」，不是直接量測，也不等同 Ld、Lq。

### 3.2 反電動勢、角度與 PLL（式 3-14、3-15）

- **反電動勢**：êαβ = LPF(−zαβ)（3-14）。程式為 `s_ealpha += a·(−zalpha − s_ealpha)`，`g_esmo_emf_lpf_hz = 300`。
- **角度**：θEMF = atan2(−êα, êβ)（3-15）。
  - 程式為 `atan2(-dir·eα, dir·eβ) + g_esmo_theta_offset_deg(180°)`。
  - dir 是鎖存的轉向，避免反轉時跳 180°。論文提到「依鎖存轉向修正兩分量符號」。
- **PLL**：`g_esmo_pll_kp = 240`、`g_esmo_pll_ki = 14400`。程式額外加了兩道保護，論文沒有細述：
  - **innovation gate**：|err| > 0.6 rad 的樣本丟棄，只靠積分項外推。
  - 每步轉速變化限制在 1.5–5 rpm。
- **相位補償**：EMF LPF 和電流 LPF 各造成 `atan(fe/fc)` 的落後，加總後補回，上限 45°。對應論文「濾波截止、PLL 頻寬與角度補償須共同整定」。
- **HFI seed**：低速（≤ 105 rpm）且 HFI 有效時，若 ESMO 與參考角相差 ≥ 90°，直接把角度與 ω 設成參考值。對應論文 5.2「ESMO 背景觀測」與「HFI 初始角度狀態」。
- **有效性判定**（3.3.3）：論文列出電流殘差、EMF 幅值、PLL 誤差、速度範圍、連續有效時間。程式的判定散在 `control_foc.c` 的 `g_esmo_*` 監控與品質計數中。

### 3.3 輸入一致性：5 點同步 FIR + 匹配 LPF（論文 6.1）

- `applyMatchedInputSyncFir()`（約 L290），`ESMO_INPUT_SYNC_FIR_LEN = 5`。iα、iβ、vα、vβ 四個通道共用同一個索引。
- 在 2.5 kHz 下，5 點平均的零點在 500 Hz、1 kHz，**正好消掉 1 kHz HFI 載波**。
  - 對 33.3 Hz 基頻保留約 0.993 的幅值。
  - 群延遲 2 個樣本，即 0.8 ms，相當於 20 極對、100 rpm 時約 9.6° 電氣角。
- 首拍用當下樣本填滿，避免從 0 開始累積造成的啟動暫態。
- FIR 之後，電流和電壓都再過**同樣**的 LPF：平時 500 Hz，HFI Cleanup 時切成 150 Hz（`g_esmo_hf_current_lpf_hz = 150`，`control_foc.c` L1039）。
- 程式註解說明原因：如果只濾電流不濾電壓，模型會被 1 kHz 載波驅動，ierr 就會被載波雜訊填滿。

### 3.4 殘餘電壓損耗補償（論文 6.2）

- PWM 路徑原本就有死區補償，論文寫實機用 Enable = 1、0.10 V、sign = −1。
- ESMO 另外有專用的補償：依三相電流符號（帶遲滯）決定每相方向，經 Clarke 轉換後**只加到送往 ESMO 的模型電壓**，不改變 PWM。
  - 程式：`control_foc.c` L439 `g_esmo_vloss_residual_V = 0.5f`，重設路徑 L16156 也設為 0.5。相電流符號狀態為 `s_esmo_vloss_phase_sign_u/v/w`。
- A/B 試驗（7.9）：0 V 兩次正向接棒都沒有完成；0.5 V 五次正、反向接棒都完成。論文強調 0.5 V 只是這個平台（約 29 V 母線）的工作點，不能直接套到其他條件。

---

## 4. HFI ↔ ESMO 接棒（論文 3.4、第 5 章 ↔ `control_foc.c`）

### 4.1 角度融合（式 3-16）

θused = wrap[θHFI + w·wrap(θESMO − θHFI)]，沿最短角距離融合。

- 角度權重 w、速度回授權重 β、HFI 注入比例**是三個獨立狀態量**（圖 3.4）。
- 相關參數：`g_fusion_w_hi_rpm = 90`（L1431）、`g_fusion_w_max`、`g_esmo_blend_nlow_rpm = 60`、`g_esmo_blend_nhigh_rpm = 100`。
- 角度零點校正：FOC 電角零點約 181°、ESMO 偏移約 180°、HFI 方向旗標。論文提醒這些偏移屬於不同層級，**不可直接相加**，也不要把 `g_hfi_theta_offset_deg`（程式預設 105°）解讀成機械安裝角。

### 4.2 狀態代碼（表 5.1 ↔ `g_esmo_blend_reason_dbg`，`control_foc.c` 約 L20660–L20710）

| 代碼 | 階段 | 內容 |
|---|---|---|
| 60 | HFI 主控／回交完成 | 純 HFI |
| 69 | 角度對齊 | 校正 HFI 與 ESMO 的角度關係 |
| 70 | 角度轉移 | w：0→1，HFI 速度回授與注入保留 |
| 62 | 角度驗證 | 角度由 ESMO 控制，HFI 速度回授與注入仍保留 |
| 66 | 速度回授融合 | β：0→1，速度 PI 用輸出追蹤保持連續 |
| 67 | ESMO 完整接管 | HFI 注入比例 1→0 |
| 63 | 回交：恢復 HFI | 注入恢復到 1，等待 HFI 重新鎖定 |
| 64 | 速度回交 | β：1→0，速度來源 49→2 |
| 65 | 角度回交 | w：1→0，角度來源 49→48→2 |
| 68 | 異常快速退回 | ESMO 失效或失步時走這條 |

- 角度來源代碼：**2** = HFI、**48** = 融合中、**49** = ESMO（`g_foc_theta_source_dbg`）。
- 判定「完整 ESMO」要同時滿足：來源 49、w = 1、β = 1、HFI 注入比例 = 0、狀態 67。
- 接棒條件（表 4.10）：
  - 融合起始／完成 65／90 rpm
  - 角度差 ≤ 10°（電氣角）、速度差 ≤ 8 rpm，持續 300 ms
  - HFI 注入下降／恢復斜率 0.20／2.5 s⁻¹
  - 低速回交約 60 rpm，持續 150 ms
- 實測結果（7.3、8.1）：
  - 升速：60 rpm 純 HFI → 70、80 rpm 角度融合 → 90 rpm 完成角度與速度接棒 → 100 rpm HFI 注入降到 0。
  - 可在 120–170 rpm 維持純 ESMO。
  - 降速：150→30 rpm、每階 10 rpm，回交狀態依序為 63→64→65→60。

> 程式裡另有一組 `g_esmo_hall_free_*` 參數（HFI → 開環 100 rpm → ESMO ≥ 60 rpm 等），是較早期的「Hall-free 開環過渡」路徑。**論文第 5 章描述的是狀態 60–70 這套接棒流程**，兩者不要混淆。

### 4.3 速度 PI 輸出追蹤與電子阻尼（論文 6.4）

- **輸出追蹤**：`SpeedPI_applyOutputTracking()`（`cpu1/control/control_speed_pi.c` L122，呼叫點在 `control_foc.c` 約 L7168）。
  - 用「經下游限制後的實際命令」回推修正積分器，時間常數約 0.15 s。
  - 只在以下條件**全部**成立時作用：ESMO 已取得速度權、β ≈ 1、HFI 注入 ≤ 0.02、轉速超過目標且 PI 命令高於實際命令。
- **電子阻尼**：在 EMF_RUN 區，`Δiq = −0.015 A/rpm ×（瞬時速度 − LPF 速度）`，限制 ±0.25 A。這是固定路徑，與可調的 `g_esmo_damp_gain`（預設 0）是兩回事。

### 4.4 即時性優化（論文 6.3）

合併互斥狀態的判定、拆開角度與速度的快速路徑、共用 ESMO 快照。完整融合時的 ISR 最大時間從約 193 µs 降到 137.85 µs。

---

## 5. 參數對照總表（論文表 4.10 ↔ 程式預設值）

| 項目 | 論文 | 程式 | 位置 |
|---|---|---|---|
| PWM／CPU1／CPU2 | 20 kHz／5 kHz／2.5 kHz | 20000／5000（相容時基 10000）／0.0004 s | `system_parameters.h`、`control_esmo_observer.c` |
| HFI 頻率、幅值 | 1.0 kHz、1.2 V | 1000 Hz、1.2 V | `control_hfi_observer.c` L42–43 |
| HFI 解調相位 | 未給數值 | −60° | L47 |
| HFI 角度偏移／方向 | 未給定值（強調不可當作機械角） | 105°／−1 | L52–53 |
| HFI PLL | 未給數值 | Kp 60、Ki 900 | L58–59 |
| HFI ready | 「Carrier Readiness、連續有效計數」 | 0.030 A、240 次 | L54–55 |
| ESMO Rs／Ls | 0.26 Ω／0.650 mH | 0.26／0.00065 | `initDefaults()` |
| Kslide／邊界層 | 25／0.60 A | 25／0.60 | 同上 |
| ESMO 電流 LPF | 150 Hz（Cleanup 時） | 平時 500 Hz，Cleanup 時 150 Hz | `control_foc.c` L1039 |
| ESMO EMF LPF／PLL | 未給數值 | 300 Hz／Kp 240、Ki 14400 | `initDefaults()` |
| 殘餘電壓補償 | 0.5 V | 0.5 V | `control_foc.c` L439 |
| 融合速度 | 65／90 rpm | `g_fusion_w_hi_rpm = 90`、`g_esmo_blend_nlow_rpm = 60` | `control_foc.c` |
| 電流命令限制 | ±2.5 A、25 A·s⁻¹ | — | — |
| 電壓限制 | min(18.5 V, 0.55 Vdc)，duty 2%–98% | — | — |

---

## 6. 論文與程式的差異、注意事項

1. **控制時基**：硬體 5 kHz、相容時基 10 kHz 並存（見第 0 節）。以樣本數計算的 hold／timeout 實際時間是設計值的 2 倍。論文只寫 5 kHz。
2. **HFI 誤差公式**：論文寫 ε ≈ kh·sin(2Δθ)；程式是 `5·atan2(Q, |D|)`。後者有振幅正規化，但增益 5 是經驗值，換馬達（凸極率不同）要重調。
3. **每個載波週期的點數**：5 kHz／1 kHz = 5 點，解調非常依賴 −60° 這類延遲補償。若要提高 HFI 品質，可以考慮把控制頻率拉回 10 kHz，或把注入頻率降到 500 Hz（但要重新確認 ESMO 的 FIR 零點，500 Hz 剛好也是零點）。
4. **CPU1 殘留的 EMF 參數**：`control_hfi_observer.c` 的 `g_sensorless_rs_ohm = 0.70`、`g_sensorless_ls_H = 0.6 mH` 已不使用（`HfiObserver_run()` 內 `s_emf_valid_cnt = 0`），和 CPU2 的 0.26 Ω／0.65 mH 不一致，容易誤會。
5. **磁極辨識**：只有「起轉後的錯向分支校正」，沒有靜止時的 N/S 辨識（論文自己也承認）。如果應用不允許起轉時反轉，就要另外加脈衝式極性辨識（論文引用的 Jin 等人 [19]）。
6. **極低速精度**：30 rpm 命令時實測約 24.16 rpm（−19.5%），論文列為待改善。60、80、150 rpm 的誤差都在 −1.7% 以內。
7. **可重現性**：多數常數（−60°、105°、181°、180°、0.5 V、增益 5）都綁定這顆馬達、這塊逆變器和約 29 V 母線，論文也一再強調不能推廣。

---

## 7. 與 STM32 HY_MOD 的關係

這個備份是 TI C2000 專案，與 `HY_MCU_MOD/STM32/Src/HY_MOD/motor/`（STM32G431、Hall 感測 FOC）是兩套程式。目前 HY_MOD 的 `rotor.c` 還是以 Hall 推算角度。若要移植 HFI 或 ESMO，需要注意：

- G431 有 CORDIC，可以加速 sin、cos、atan2。
- 電流取樣要與 PWM 同步。現在是 TIM1 CH4 觸發 ADC injected，可以沿用。
- ESMO 若放在同一顆核心，要評估 ISR 負載。論文的 CPU1 已經用到 137–164 µs／200 µs。
- 馬達：HY_MOD 的 `motor_agv`（`.pole = 20`、減速比 4.4、額定 36 V）和論文的輪轂馬達（40 極、20 極對、直驅）規格不同。移植前要確認 `.pole` 指的是極數還是極對數，並重新量測凸極率，才能判斷 HFI 是否可行。
