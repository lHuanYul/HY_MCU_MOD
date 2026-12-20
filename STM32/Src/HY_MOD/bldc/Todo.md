# Todo

## 電流環 Kp 少乘 I_base

- 位置: `ctrl_foc.c` `motor_foc_init` 電流環 PI
  ```c
  const float32_t cur_Kp = model->ll * bw / sys->V_base;
  ```
- 問題: 電流以 pu 計算 (基準 `rated_current`, 見 `main.c` `I_base_inv`)，輸出為電壓 pu (基準 `V_base = Vbus/√3`)。
  - 實際單位: V = L·bw·I  →  V_pu = L·bw·I_base / V_base · I_pu
  - 正確應為 `cur_Kp = model->ll * bw * model->rated_current / sys->V_base`
  - 目前少乘 `I_base` (motor_agv 為 8 A)，Kp 只有設計值的 1/8，電流環實際頻寬遠低於 `MOTOR_I_BW_INDEX` 的設定。
- Ki (= Ts / tau) 為串聯式積分時間，不受影響。
- 注意:
  - 修改會影響所有使用 HY_MOD motor 的專案，需各自實機確認無振盪。
  - motor_FOC 已於 2026-12-19 將電流換算模型由 `adc_I_amc3302_R4m` 改為 `adc_I_amc3302_R1m2` (電流讀數變為原本約 3.3 倍)，電流環增益已因此放大 3.3 倍，修此問題前先確認該變更的實機結果。
  - 修正後速度環 `foc_spd_Kp` / `foc_spd_Ki` 需重新調整。
