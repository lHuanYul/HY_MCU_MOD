/**
 * CORDIC 直接暫存器操作 (cordic_ll.h) 主機端模擬
 *
 * 以 C++ 運算子多載模擬 CORDIC 的 CSR / WDATA / RDATA 暫存器行為:
 *   - CSR 寫入: 檢查是否在參數寫到一半時改設定
 *   - WDATA 寫入: 依 CSR.NARGS 收齊參數後開始計算; 檢查是否有未讀結果被覆蓋
 *   - RDATA 讀取: 依 CSR.NRES 依序回傳結果; 檢查是否在無結果時讀取
 *   - 計算: 以 double 理想值量化成 q1.31, 並加入 ±2^-19 誤差模擬 7 週期精度
 *   - 參數範圍: SINE 模長 <= 1, PHASE 輸入模長 < 1 (RM0440 限制)
 *
 * 編譯: g++ -O2 -std=c++17 -I../../../.. cordic_sim.cpp -o cordic_sim
 * (include 路徑指向 STM32/Inc)
 */
#define _USE_MATH_DEFINES
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <random>
#include <vector>

/* ---------- CSR 位元定義 (取自 stm32g431xx.h) ---------- */
#define CORDIC_CSR_FUNC_Pos      (0U)
#define CORDIC_CSR_FUNC          (0xFUL << CORDIC_CSR_FUNC_Pos)
#define CORDIC_CSR_PRECISION_Pos (4U)
#define CORDIC_CSR_PRECISION     (0xFUL << CORDIC_CSR_PRECISION_Pos)
#define CORDIC_CSR_SCALE_Pos     (8U)
#define CORDIC_CSR_SCALE         (0x7UL << CORDIC_CSR_SCALE_Pos)
#define CORDIC_CSR_NRES          (0x1UL << 19U)
#define CORDIC_CSR_NARGS         (0x1UL << 20U)
#define CORDIC_CSR_RESSIZE       (0x1UL << 21U)
#define CORDIC_CSR_ARGSIZE       (0x1UL << 22U)
#define CORDIC_CSR_RRDY          (0x1UL << 31U)

/* ---------- 暫存器 mock ---------- */
struct MockState {
    uint32_t csr = 0;
    int32_t  args[2] = {0, 0};
    int      nargs_written = 0;
    int32_t  res[2] = {0, 0};
    int      nres_avail = 0, nres_read = 0;
    // 統計 / 錯誤
    long csr_writes = 0, calcs = 0;
    long err_csr_mid_args = 0, err_unread_overwrite = 0, err_read_empty = 0;
    long err_bad_size = 0, err_bad_func = 0, err_sine_mod = 0, err_phase_mod = 0;
    std::mt19937 rng{12345};
} g;

static int32_t q31_sat(double v)
{
    double q = std::nearbyint(v * 2147483648.0);
    if (q > 2147483647.0) q = 2147483647.0;
    if (q < -2147483648.0) q = -2147483648.0;
    return (int32_t)q;
}

static double prec_noise()
{
    std::uniform_real_distribution<double> d(-1.0, 1.0);
    return d(g.rng) * std::ldexp(1.0, -19);
}

static void compute()
{
    g.calcs++;
    if (g.nres_avail && g.nres_read < g.nres_avail) g.err_unread_overwrite++;
    const uint32_t func = (g.csr & CORDIC_CSR_FUNC) >> CORDIC_CSR_FUNC_Pos;
    if (g.csr & (CORDIC_CSR_RESSIZE | CORDIC_CSR_ARGSIZE)) g.err_bad_size++;
    const double a1 = g.args[0] / 2147483648.0;
    const double a2 = g.args[1] / 2147483648.0;
    switch (func)
    {
        case 1: // SINE: res1 = m sin, res2 = m cos
        {
            if (a2 < 0.0 || a2 > 1.0) g.err_sine_mod++;
            const double th = a1 * M_PI;
            g.res[0] = q31_sat(a2 * std::sin(th) + prec_noise());
            g.res[1] = q31_sat(a2 * std::cos(th) + prec_noise());
            break;
        }
        case 2: // PHASE: res1 = atan2(y, x)/π, res2 = 模長
        {
            const double m = std::hypot(a1, a2);
            if (m >= 1.0) g.err_phase_mod++;
            g.res[0] = q31_sat(std::atan2(a2, a1) / M_PI + prec_noise());
            g.res[1] = q31_sat(m);
            break;
        }
        default: g.err_bad_func++; break;
    }
    g.nres_avail = (g.csr & CORDIC_CSR_NRES) ? 2 : 1;
    g.nres_read  = 0;
}

struct CSRReg {
    operator uint32_t() const { return g.csr | (g.nres_read < g.nres_avail ? CORDIC_CSR_RRDY : 0); }
    CSRReg &operator=(uint32_t v)
    {
        g.csr_writes++;
        if (g.nargs_written != 0) g.err_csr_mid_args++;
        g.csr = v & ~CORDIC_CSR_RRDY;
        return *this;
    }
};
struct WReg {
    WReg &operator=(uint32_t v)
    {
        g.args[g.nargs_written++] = (int32_t)v;
        const int need = (g.csr & CORDIC_CSR_NARGS) ? 2 : 1;
        if (g.nargs_written >= need) { g.nargs_written = 0; compute(); }
        return *this;
    }
};
struct RReg {
    operator uint32_t()
    {
        if (g.nres_read >= g.nres_avail) { g.err_read_empty++; return 0; }
        return (uint32_t)g.res[g.nres_read++];
    }
};
struct CORDIC_TypeDef { CSRReg CSR; WReg WDATA; RReg RDATA; };
static CORDIC_TypeDef cordic_mock;
#define CORDIC (&cordic_mock)

#define CORDIC_LL_HOST_TEST
// 直接編譯韌體用的同一份實作
#include "../../../../../Src/HY_MOD/motor/math/cordic_ll.c"

/* ---------- 測試 ---------- */
static int fails = 0;
static void check(bool ok, const char *name, double val, double lim)
{
    std::printf("  [%s] %-46s %.3e (limit %.1e)\n", ok ? " OK " : "FAIL", name, val, lim);
    if (!ok) fails++;
}

static double ang_diff(double a, double b) { double d = std::fmod(a - b, 2 * M_PI); if (d > M_PI) d -= 2 * M_PI; if (d < -M_PI) d += 2 * M_PI; return std::fabs(d); }

int main()
{
    std::mt19937 rng(1);
    std::uniform_real_distribution<double> U(-1.0, 1.0);

    std::printf("1. sin/cos\n");
    {
        auto run = [](const std::vector<double> &th) {
            double e = 0;
            for (double t : th)
            {
                float s, c;
                cordic_ll_sin_cos((float)t, &s, &c);
                // 參考值以 float 角度計算 (與韌體輸入相同)
                const double tf = (double)(float)t;
                e = std::fmax(e, std::fmax(std::fabs(s - std::sin(tf)), std::fabs(c - std::cos(tf))));
            }
            return e;
        };
        std::vector<double> th = {0, M_PI, -M_PI, 2 * M_PI, -2 * M_PI, M_PI / 2, -M_PI / 2,
            2 * M_PI - 1e-7, -1e-9, 1e-9, M_PI - 1e-7, -M_PI + 1e-7};
        for (int i = 0; i < 200000; i++) th.push_back(U(rng) * 4 * M_PI);
        double e = run(th);
        check(e < 5e-6, "max |err| sin/cos, |θ| <= 4π (含 ±π, 2π-ε)", e, 5e-6);
        // 大角度: float 本身解析度 (12345 rad 的 ulp ≈ 1e-3) 主導, FOC 角度皆已 wrap 至 [0, 2π)
        e = run({1000.0, -1000.0, 12345.678});
        check(e < 2e-3, "大角度 (1e3 ~ 1.2e4 rad, float 解析度限制)", e, 2e-3);
        float s = 9, c = 9;
        cordic_ll_sin_cos(0.3f, &s, nullptr);
        cordic_ll_sin_cos(0.3f, nullptr, &c);
        check(std::fabs(s - std::sin(0.3)) < 2e-6 && std::fabs(c - std::cos(0.3)) < 2e-6,
              "NULL 輸出參數 (仍讀完兩個結果)", std::fabs(s - std::sin(0.3)), 2e-6);
    }

    std::printf("2. rad -> q31 轉換 (θ/π, [-π, π))\n");
    {
        double e = 0; long overflow = 0;
        for (int i = 0; i < 200000; i++)
        {
            const float t = (float)(U(rng) * 50.0);
            const int32_t q = cordic_ll_rad_to_q31(t);
            const double back = q / 2147483648.0 * M_PI;
            e = std::fmax(e, ang_diff(back, (double)t));
            if (back < -M_PI - 1e-9 || back >= M_PI) overflow++;
        }
        check(e < 1e-5, "角度誤差 |50 rad| 以內", e, 1e-5);
        check(overflow == 0, "超出 [-π, π) 次數", (double)overflow, 0);
        const float edge[] = {(float)M_PI, -(float)M_PI, 3.1415925f, -3.1415925f, 6.2831850f, 0.0f};
        bool ok = true;
        for (float t : edge) { const int32_t q = cordic_ll_rad_to_q31(t); ok &= ang_diff(q / 2147483648.0 * M_PI, t) < 1e-6; }
        check(ok, "邊界 ±π, 2π-ε", 0, 0);
    }

    std::printf("3. atan2 -> [0, 2π)\n");
    {
        double e = 0; long range = 0;
        const double mags[] = {1e-6, 1e-3, 0.5, 1.0, 1.5, 100.0, 1e4};
        for (double m : mags)
            for (int i = 0; i < 40000; i++)
            {
                const double a = (U(rng) + 1.0) * M_PI;
                const float x = (float)(m * std::cos(a)), y = (float)(m * std::sin(a));
                float r = -1;
                if (!cordic_ll_atan2(x, y, &r)) { range++; continue; }
                e = std::fmax(e, ang_diff(r, std::atan2((double)y, (double)x)));
                if (r < 0.0f || r >= (float)(2 * M_PI)) range++;
            }
        check(e < 1e-5, "max 角度誤差 (模長 1e-6 ~ 1e4)", e, 1e-5);
        check(range == 0, "結果超出 [0, 2π) 或誤判零向量", (double)range, 0);

        struct { float x, y; double ref; } ax[] = {
            {1, 0, 0}, {0, 1, M_PI / 2}, {-1, 0, M_PI}, {0, -1, 3 * M_PI / 2},
            {-1, -1e-30f, M_PI}, {1, -1e-30f, 0}, {1, 1, M_PI / 4}, {-3, 3, 3 * M_PI / 4}};
        bool ok = true; double em = 0;
        for (auto &p : ax) { float r; ok &= cordic_ll_atan2(p.x, p.y, &r); em = std::fmax(em, ang_diff(r, p.ref)); ok &= (r >= 0 && r < (float)(2 * M_PI)); }
        check(ok && em < 1e-5, "座標軸 / 對角 / 負零附近", em, 1e-5);

        float keep = 1.234f;
        const bool z = cordic_ll_atan2(0.0f, 0.0f, &keep);
        const bool n = cordic_ll_atan2(NAN, 1.0f, &keep);
        check(!z && !n && keep == 1.234f, "零向量 / NaN 回傳 false 且不改輸出", 0, 0);
    }

    std::printf("4. FOC 週期呼叫順序 (park sin/cos -> BEMF atan x2 -> 扇區法 atan + sin/cos)\n");
    {
        { float s, c; cordic_ll_sin_cos(0.0f, &s, &c); }  // 先切到週期起點的設定
        const long w0 = g.csr_writes, c0 = g.calcs;
        const int N = 20000;
        for (int k = 0; k < N; k++)
        {
            float s, c, r;
            cordic_ll_sin_cos(k * 0.001f, &s, &c);   // park
            cordic_ll_atan2(0.3f, 0.4f, &r);         // BEMF 角度
            cordic_ll_atan2(50.0f, 3.0f, &r);        // BEMF 相位補償
            cordic_ll_atan2(0.2f, -0.6f, &r);        // 扇區法電壓角
            cordic_ll_sin_cos(r, &s, &c);            // 扇區法 T1/T2
        }
        const double per = (double)(g.csr_writes - w0) / N;
        std::printf("  每週期 CSR 寫入 %.2f 次, CORDIC 計算 %.2f 次\n", per, (double)(g.calcs - c0) / N);
        check(per <= 2.0 + 1e-9, "CSR 寫入次數 (僅函式切換時)", per, 2.0);
    }

    std::printf("5. 暫存器使用規則\n");
    check(g.err_csr_mid_args == 0,     "參數寫到一半改 CSR", (double)g.err_csr_mid_args, 0);
    check(g.err_unread_overwrite == 0, "未讀完結果就開始下一次計算", (double)g.err_unread_overwrite, 0);
    check(g.err_read_empty == 0,       "無結果時讀 RDATA", (double)g.err_read_empty, 0);
    check(g.err_bad_size == 0,         "ARGSIZE/RESSIZE 非 32 bit", (double)g.err_bad_size, 0);
    check(g.err_bad_func == 0,         "未定義 FUNC", (double)g.err_bad_func, 0);
    check(g.err_sine_mod == 0,         "SINE 模長超出 [0, 1]", (double)g.err_sine_mod, 0);
    check(g.err_phase_mod == 0,        "PHASE 輸入模長 >= 1", (double)g.err_phase_mod, 0);

    std::printf("6. 對照: 舊版 atan 正規化 (max(|x|,|y|) = 1, 無 0.5 縮放) 的 PHASE 輸入模長\n");
    {
        long bad = 0;
        for (int i = 0; i < 100000; i++)
        {
            const double a = (U(rng) + 1.0) * M_PI;
            double x = std::cos(a), y = std::sin(a);
            const double n = std::fmax(std::fabs(x), std::fabs(y));
            if (std::hypot(x / n, y / n) >= 1.0) bad++;
        }
        std::printf("  舊版輸入模長 >= 1 的比例: %.1f%% (新版已乘 0.5 避免)\n", 100.0 * bad / 100000);
    }

    std::printf("\n%s (%d 項失敗)\n", fails ? "有測試失敗" : "全部通過", fails);
    return fails ? 1 : 0;
}
