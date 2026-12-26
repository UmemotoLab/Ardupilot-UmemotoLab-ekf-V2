#define AP_OBSERVER_REPLAY_TEST 1
#include "AP_Observer.h"
#include <SRV_Channel/SRV_Channel.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_ESC_Telem/AP_ESC_Telem.h>
#include <AP_AHRS/AP_AHRS.h>

extern const AP_HAL::HAL& hal;

// パラメータテーブル定義
const AP_Param::GroupInfo AP_Observer::var_info[] = {
    // @Param: CORR_GAIN
    // @DisplayName: Observer Correction Gain
    // @Description: Gain for attitude correction based on external force estimation
    // @Range: 0.0 1.0
    // @User: Advanced
    AP_GROUPINFO("CORR_GAIN", 0, AP_Observer, _correction_gain, 0.0f),

    // @Param: EKF_Q_D
    // @DisplayName: EKF Process Noise D
    // @Description: Process noise variance for disturbance state d
    // @Range: 0.0 100.0
    // @User: Advanced
    AP_GROUPINFO("EKF_Q_D", 4, AP_Observer, _ekf_q_d, 9.5367432e-12f),

    // @Param: EKF_Q_DD
    // @DisplayName: EKF Process Noise DDot
    // @Description: Process noise variance for disturbance velocity state d_dot
    // @Range: 0.0 100.0
    // @User: Advanced
    AP_GROUPINFO("EKF_Q_DD", 5, AP_Observer, _ekf_q_d_dot, 2.3841858e-11f),

    // @Param: EKF_Q_C
    // @DisplayName: EKF Process Noise Offset
    // @Description: Process noise variance for DC offset state c
    // @Range: 0.0 100.0
    // @User: Advanced
    AP_GROUPINFO("EKF_Q_C", 6, AP_Observer, _ekf_q_c, 4.7683716e-13f),

    // @Param: EKF_Q_W
    // @DisplayName: EKF Process Noise Omega
    // @Description: Process noise variance for frequency state omega
    // @Range: 0.0 100.0
    // @User: Advanced
    AP_GROUPINFO("EKF_Q_W", 7, AP_Observer, _ekf_q_omega, 0.0005f),

    // @Param: EKF_R_MEAS
    // @DisplayName: EKF Measurement Noise
    // @Description: Measurement noise variance for payload force observations
    // @Range: 0.0001 1000.0
    // @User: Advanced
    AP_GROUPINFO("EKF_R_MEAS", 8, AP_Observer, _ekf_r_meas, 46.0f),

    // @Param: EKF_W_INIT
    // @DisplayName: EKF Initial Omega
    // @Description: Initial angular frequency [rad/s]
    // @Range: 1.0 20.0
    // @User: Advanced
    AP_GROUPINFO("EKF_W_INIT", 9, AP_Observer, _ekf_omega_init, 3.7699f),

    // @Param: EKF_W_MIN
    // @DisplayName: EKF Minimum Omega
    // @Description: Minimum angular frequency [rad/s]
    // @Range: 1.0 20.0
    // @User: Advanced
    AP_GROUPINFO("EKF_W_MIN", 10, AP_Observer, _ekf_omega_min, 2.1991f),

    // @Param: EKF_W_MAX
    // @DisplayName: EKF Maximum Omega
    // @Description: Maximum angular frequency [rad/s]
    // @Range: 1.0 20.0
    // @User: Advanced
    AP_GROUPINFO("EKF_W_MAX", 11, AP_Observer, _ekf_omega_max, 5.7180f),

    // @Param: PHASE_RLL
    // @DisplayName: Roll Phase Advance
    // @Description: Phase advance applied to the roll-axis harmonic force estimate
    // @Range: -180 180
    // @Units: deg
    // @User: Advanced
    AP_GROUPINFO("PHASE_RLL", 31, AP_Observer, _phase_roll, 0.0f),

    // @Param: PHASE_PIT
    // @DisplayName: Pitch Phase Advance
    // @Description: Phase advance applied to the pitch-axis harmonic force estimate
    // @Range: -180 180
    // @Units: deg
    // @User: Advanced
    AP_GROUPINFO("PHASE_PIT", 32, AP_Observer, _phase_pitch, 0.0f),

    // @Param: MAX_CORR_ANG
    // @DisplayName: Maximum Correction Angle
    // @Description: Maximum attitude correction angle for roll and pitch [rad]
    // @Range: 0.0 1.0
    // @User: Advanced
    AP_GROUPINFO("MAX_CORR_ANG", 19, AP_Observer, _max_correction_angle, 0.5f),

    // @Param: EKF_INN_MAX
    // @DisplayName: EKF Innovation Maximum
    // @Description: Maximum absolute innovation for including axis in fused frequency update [N]
    // @Range: 0.01 20.0
    // @User: Advanced
    AP_GROUPINFO("EKF_INN_MAX", 24, AP_Observer, _ekf_innov_max, 0.70f),

    // @Param: FADE_TH
    // @DisplayName: Output Fade Amplitude Threshold
    // @Description: Amplitude threshold [N] to reset the fade timer
    // @Range: 0.0 10.0
    // @User: Advanced
    AP_GROUPINFO("FADE_TH", 26, AP_Observer, _out_fade_th, 1.0f),

    // @Param: FADE_DLY
    // @DisplayName: Output Fade Delay
    // @Description: Time [s] below threshold before starting to fade out
    // @Range: 0.0 5.0
    // @User: Advanced
    AP_GROUPINFO("FADE_DLY", 27, AP_Observer, _out_fade_dly, 2.0f),

    // @Param: FADE_IN_T
    // @DisplayName: Output Fade In Time Constant
    // @Description: Time constant [s] when fading in (typically fast)
    // @Range: 0.01 2.0
    // @User: Advanced
    AP_GROUPINFO("FADE_IN_T", 28, AP_Observer, _out_fade_in_t, 0.1f),

    // @Param: FADE_OUT_T
    // @DisplayName: Output Fade Out Time Constant
    // @Description: Time constant [s] when fading out (typically slow)
    // @Range: 0.01 5.0
    // @User: Advanced
    AP_GROUPINFO("FADE_OUT_T", 29, AP_Observer, _out_fade_out_t, 1.0f),

    // @Param: W_FREEZE
    // @DisplayName: EKF Omega Freeze
    // @Description: Freeze omega state to initial value (0=disabled, 1=enabled)
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("W_FREEZE", 30, AP_Observer, _ekf_w_freeze, 0),

    // @Param: ESC_THR_K
    // @DisplayName: ESC Thrust Coefficient
    // @Description: Common thrust coefficient for all four motors in N/RPM^2; nonpositive disables thrust, payload-mass and gain estimates
    // @Range: 0.0 1.0
    // @User: Advanced
    AP_GROUPINFO("ESC_THR_K", 40, AP_Observer, _esc_thrust_coefficient, 1.7866939e-8f),

    // @Param: MASS_EN
    // @DisplayName: Enable Payload Mass Gain Correction
    // @Description: Use estimated payload mass to scale the Observer correction gain; payload-mass estimation and logging remain active when disabled
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("MASS_EN", 41, AP_Observer, _mass_enable, 1),

    // @Param: PLAT_MASS
    // @DisplayName: Platform Mass
    // @Description: Platform mass without payload used in the RPM payload-mass estimate
    // @Range: 0.0 100.0
    // @Units: kg
    // @User: Advanced
    AP_GROUPINFO("PLAT_MASS", 42, AP_Observer, _platform_mass, 1.658f),

    AP_GROUPEND
};

AP_Observer::AP_Observer()
{
    AP_Param::setup_object_defaults(this, var_info);
}

void AP_Observer::init()
{
    // フィルタ初期化
    float sample_freq = 100.0f; // サンプリング周波数 [Hz]
    _energy_bandpass_fast.set_cutoff_frequency(sample_freq, 0.80f);
    _energy_bandpass_slow.set_cutoff_frequency(sample_freq, 0.25f);

    // 基本変数初期化
    current_filtered_force = Vector3f();
    current_correction_quat = Quaternion(1, 0, 0, 0);
    last_update_ms = 0;
    _payload_filtered = Vector3f();
    _energy_band_proxy = Vector3f();
    filter_initialized = true;
    _control_enabled = true;
    observer_esc_log_last_ms = 0;

    // EKF初期化
    ekf_init();

}

void AP_Observer::ekf_init()
{
    const float init_cov = EKF_INIT_COVARIANCE;
    const float init_omega = constrain_value(_ekf_omega_init.get(), _ekf_omega_min.get(), _ekf_omega_max.get());

    for (uint8_t axis = 0; axis < EKF_NUM_AXES; axis++) {
        ekf_state[axis][0] = 0.0f;
        ekf_state[axis][1] = 0.0f;
        ekf_state[axis][2] = 0.0f;
        ekf_state[axis][3] = init_omega;
        ekf_axis_innovation[axis] = 0.0f;
        ekf_axis_nis[axis] = 0.0f;
        ekf_axis_amp[axis] = 0.0f;
        ekf_axis_force_abs[axis] = 0.0f;
        ekf_axis_energy_power[axis] = 0.0f;
        ekf_axis_energy_trusted[axis] = 0U;
        ekf_axis_omega_updated[axis] = 0U;
        ekf_axis_hold_omega[axis] = 0U;
        ekf_axis_p00[axis] = 0.0f;
        ekf_axis_p22[axis] = 0.0f;
        ekf_axis_s[axis] = 0.0f;
        ekf_axis_k0[axis] = 0.0f;
        ekf_axis_k2[axis] = 0.0f;
        ekf_axis_dbg_valid[axis] = 0U;
        ekf_axis_phase_rad[axis] = 0.0f;

        for (uint8_t i = 0; i < EKF_STATE_SIZE; i++) {
            for (uint8_t j = 0; j < EKF_STATE_SIZE; j++) {
                ekf_P[axis][i][j] = (i == j) ? init_cov : 0.0f;
            }
        }
    }

    ekf_sample_count = 0;
    ekf_start_time_ms = get_current_time_ms();
    ekf_initialized = true;
}

void AP_Observer::reset_frequency_estimation()
{
    // 周波数推定のみをリセット（EKF本体は再初期化）
#if HAL_GCS_ENABLED
    gcs().send_text(MAV_SEVERITY_INFO, "AP_Observer: Resetting frequency estimation only");
#endif

    ekf_init();

#if HAL_GCS_ENABLED
    gcs().send_text(MAV_SEVERITY_INFO, "AP_Observer: Frequency reset to %.3fHz (EKF)", (double)(_ekf_omega_init.get() / (2.0f * M_PI)));
#endif
}

void AP_Observer::set_control_enabled(bool enabled)
{
    _control_enabled = enabled;
}

void AP_Observer::reset_ekf_to_initial_state()
{
    const float init_cov = EKF_INIT_COVARIANCE;
    const float init_omega = constrain_value(_ekf_omega_init.get(), _ekf_omega_min.get(), _ekf_omega_max.get());

    for (uint8_t axis = 0; axis < EKF_NUM_AXES; axis++) {
        // Reset all states: d(0), d_dot(1), c(2) to zero, omega(3) to init_omega
        ekf_state[axis][0] = 0.0f;
        ekf_state[axis][1] = 0.0f;
        ekf_state[axis][2] = 0.0f;
        ekf_state[axis][3] = init_omega;

        // Reset covariance matrix to diag(EKF_INIT_COVARIANCE)
        for (uint8_t i = 0; i < EKF_STATE_SIZE; i++) {
            for (uint8_t j = 0; j < EKF_STATE_SIZE; j++) {
                ekf_P[axis][i][j] = (i == j) ? init_cov : 0.0f;
            }
        }

        // Reset per-axis diagnostic variables
        ekf_axis_innovation[axis] = 0.0f;
        ekf_axis_nis[axis] = 0.0f;
        ekf_axis_amp[axis] = 0.0f;
        ekf_axis_force_abs[axis] = 0.0f;
        ekf_axis_energy_power[axis] = 0.0f;
        ekf_axis_energy_trusted[axis] = 0U;
        ekf_axis_omega_updated[axis] = 0U;
        ekf_axis_hold_omega[axis] = 0U;
        ekf_axis_p00[axis] = 0.0f;
        ekf_axis_p22[axis] = 0.0f;
        ekf_axis_s[axis] = 0.0f;
        ekf_axis_k0[axis] = 0.0f;
        ekf_axis_k2[axis] = 0.0f;
        ekf_axis_dbg_valid[axis] = 0U;
        ekf_axis_phase_rad[axis] = 0.0f;

        // Reset fade control variables
        _fade_timer[axis] = 0.0f;
        _fade_gain[axis] = 1.0f;
    }

    // Mark reset triggered for logging
    _ekf_reset_triggered = true;

    // Maintain ekf_initialized state (do not change it)

#if HAL_GCS_ENABLED
    gcs().send_text(MAV_SEVERITY_INFO, "AP_Observer: EKF reset to frequency %.3fHz",
                    (double)(init_omega / (2.0f * M_PI)));
#endif
}



void AP_Observer::ekf_update(const Vector3f& y_output, float dt)
{
    if (!ekf_initialized) {
#if HAL_GCS_ENABLED
        gcs().send_text(MAV_SEVERITY_WARNING, "EKF: not initialized!");
#endif
        return;
    }

    dt = constrain_value(dt, 0.001f, 0.05f);

    const Vector3f energy_fast = _energy_bandpass_fast.apply(y_output);
    const Vector3f energy_slow = _energy_bandpass_slow.apply(y_output);
    _energy_band_proxy = energy_fast - energy_slow;

    for (uint8_t axis = 0; axis < EKF_NUM_AXES; axis++) {
        if (axis == 2) {
            continue; // Skip Z-axis entirely to save CPU and prevent divergence
        }
        float measurement = 0.0f;
        switch (axis) {
        case 0: measurement = y_output.x; break;
        case 1: measurement = y_output.y; break;
        case 2: measurement = y_output.z; break;
        }
        ekf_update_axis(axis, measurement, dt);
    }

    // 各軸独立推定: 軸間の周波数融合は行わない。
    // 各軸のEKFが独立して周波数を推定し、互いに干渉しない。
    ekf_sample_count++;
}

void AP_Observer::ekf_update_axis(uint8_t axis, float measurement, float dt)
{
    float* x = ekf_state[axis];
    float (*P)[EKF_STATE_SIZE] = ekf_P[axis];
    const float force_abs = fabsf(measurement);
    ekf_axis_force_abs[axis] = force_abs;

    const float omega = constrain_value(x[3], _ekf_omega_min.get(), _ekf_omega_max.get());
    const float d = x[0];
    const float d_dot = x[1];
    const float c = x[2];

    float x_pred[EKF_STATE_SIZE];
    x_pred[1] = d_dot + dt * (-(omega * omega) * d);
    x_pred[0] = d + dt * x_pred[1];
    x_pred[2] = c;
    x_pred[3] = omega;
    x_pred[3] = constrain_value(x_pred[3], _ekf_omega_min.get(), _ekf_omega_max.get());

    float F[EKF_STATE_SIZE][EKF_STATE_SIZE] = {
        {1.0f, dt, 0.0f, 0.0f},
        {-dt * omega * omega, 1.0f, 0.0f, -2.0f * dt * omega * d},
        {0.0f, 0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 0.0f, 1.0f}
    };

    float FP[EKF_STATE_SIZE][EKF_STATE_SIZE];
    for (uint8_t i = 0; i < EKF_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < EKF_STATE_SIZE; j++) {
            float sum = 0.0f;
            for (uint8_t k = 0; k < EKF_STATE_SIZE; k++) {
                sum += F[i][k] * P[k][j];
            }
            FP[i][j] = sum;
        }
    }

    float P_pred[EKF_STATE_SIZE][EKF_STATE_SIZE];
    for (uint8_t i = 0; i < EKF_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < EKF_STATE_SIZE; j++) {
            float sum = 0.0f;
            for (uint8_t k = 0; k < EKF_STATE_SIZE; k++) {
                sum += FP[i][k] * F[j][k];
            }
            P_pred[i][j] = sum;
        }
    }

    P_pred[0][0] += _ekf_q_d.get();
    P_pred[1][1] += _ekf_q_d_dot.get();
    P_pred[2][2] += _ekf_q_c.get();
    P_pred[3][3] += _ekf_q_omega.get();

    ekf_axis_p00[axis] = P_pred[0][0];
    ekf_axis_p22[axis] = P_pred[2][2];
    ekf_axis_s[axis] = 0.0f;
    ekf_axis_k0[axis] = 0.0f;
    ekf_axis_k2[axis] = 0.0f;
    ekf_axis_dbg_valid[axis] = 0U;

    const float y_pred = x_pred[0] + x_pred[2];
    const float innov_raw = measurement - y_pred;

    const float innov_max = MAX(1.0e-3f, _ekf_innov_max.get());
    float innov_used = constrain_value(innov_raw, -innov_max, innov_max);

    float R = MAX(1.0e-6f, _ekf_r_meas.get());
    float PHt[EKF_STATE_SIZE];
    for (uint8_t i = 0; i < EKF_STATE_SIZE; i++) {
        PHt[i] = P_pred[i][0] + P_pred[i][2];
    }

    float S = PHt[0] + PHt[2] + R;
    ekf_axis_s[axis] = S;
    if (!isfinite(S) || fabsf(S) < 1.0e-6f) {
        ekf_axis_innovation[axis] = innov_raw;
        const float omega_safe = MAX(1.0e-3f, x[3]);
        const float velocity_term = x[1] / omega_safe;
        ekf_axis_amp[axis] = sqrtf(x[0] * x[0] + velocity_term * velocity_term);
        ekf_axis_phase_rad[axis] = atan2f(-velocity_term, x[0]);
        return;
    }

    float K[EKF_STATE_SIZE];
    for (uint8_t i = 0; i < EKF_STATE_SIZE; i++) {
        K[i] = PHt[i] / S;
    }

    ekf_axis_k0[axis] = K[0];
    ekf_axis_k2[axis] = K[2];
    ekf_axis_dbg_valid[axis] = 1U;
    ekf_axis_innovation[axis] = innov_raw;

    for (uint8_t i = 0; i < EKF_STATE_SIZE; i++) {
        x[i] = x_pred[i] + K[i] * innov_used;
    }

    // Freeze omega state to initial value if W_FREEZE is enabled
    if (_ekf_w_freeze.get() != 0) {
        x[3] = constrain_value(_ekf_omega_init.get(), _ekf_omega_min.get(), _ekf_omega_max.get());
    }

    float KH[EKF_STATE_SIZE][EKF_STATE_SIZE];
    for (uint8_t i = 0; i < EKF_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < EKF_STATE_SIZE; j++) {
            KH[i][j] = K[i] * ((j == 0 || j == 2) ? 1.0f : 0.0f);
        }
    }

    float I_KH[EKF_STATE_SIZE][EKF_STATE_SIZE];
    for (uint8_t i = 0; i < EKF_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < EKF_STATE_SIZE; j++) {
            I_KH[i][j] = (i == j ? 1.0f : 0.0f) - KH[i][j];
        }
    }

    float P_new[EKF_STATE_SIZE][EKF_STATE_SIZE];
    for (uint8_t i = 0; i < EKF_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < EKF_STATE_SIZE; j++) {
            float sum = 0.0f;
            for (uint8_t k = 0; k < EKF_STATE_SIZE; k++) {
                sum += I_KH[i][k] * P_pred[k][j];
            }
            P_new[i][j] = sum;
        }
    }

    for (uint8_t i = 0; i < EKF_STATE_SIZE; i++) {
        for (uint8_t j = 0; j < EKF_STATE_SIZE; j++) {
            P[i][j] = 0.5f * (P_new[i][j] + P_new[j][i]);
        }
        P[i][i] = MAX(P[i][i], 0.0f);
    }

    // フェード処理
    const float new_omega = MAX(1e-3f, x[3]);
    const float term = x[1] / new_omega;
    const float A = sqrtf(x[0]*x[0] + term*term);
    ekf_axis_amp[axis] = A;
    ekf_axis_phase_rad[axis] = atan2f(-term, x[0]);

    const float fade_th = _out_fade_th.get();
    if (A < fade_th) {
        _fade_timer[axis] += dt;
    } else {
        _fade_timer[axis] = 0.0f;
    }

    const float target_gain = (_fade_timer[axis] > _out_fade_dly.get()) ? 0.0f : 1.0f;
    const float tau = (target_gain > _fade_gain[axis]) ? MAX(1e-3f, _out_fade_in_t.get()) : MAX(1e-3f, _out_fade_out_t.get());
    const float alpha = constrain_value(dt / (dt + tau), 0.0f, 1.0f);
    _fade_gain[axis] += alpha * (target_gain - _fade_gain[axis]);

    ekf_axis_omega_updated[axis] = 1U;
}

void AP_Observer::update(bool armed, bool landed)
{
    // モータポインタの安全チェック
    AP_Motors* motors = AP::motors();
    if (!motors) {
        return;  // エラーメッセージは出さずに静かに終了
    }

    // スラスト計算
    float throttle = motors->get_throttle_out();
    float thrust = -(THRUST_SCALE * throttle + THRUST_OFFSET) * g;

    const float platform_mass = get_platform_mass_kg();

    // ペイロード力計算
    Vector3f payload;
    Vector3f accel = AP::ins().get_accel();
    payload.x = platform_mass * accel.x;
    payload.y = platform_mass * accel.y;
    payload.z = platform_mass * accel.z - thrust;

    // フィルタ適用（無効化）
    // _payload_filtered = _payload_filter.apply(payload);
    _payload_filtered = payload; // フィルタなしで生データを使用

    const uint32_t now_ms = get_current_time_ms();
    float dt = 0.01f;
    if (last_update_ms != 0) {
        dt = 0.001f * (float)(now_ms - last_update_ms);
    }

    if (ekf_initialized) {
        ekf_update(_payload_filtered, dt);
    }

    // EKFによる調和外力へ軸別位相進みを適用
    current_filtered_force = get_phase_advanced_force();

    // Estimate payload mass before applying the correction so disarm/land
    // transitions cannot use the previous cycle's confirmed payload mass.
    // Mass estimation and logging run even when gain correction is disabled.
    update_payload_mass_estimator(armed, landed, now_ms);

    if (!_control_enabled) {
        // When control is disabled, output identity correction (no attitude change)
        current_correction_quat = Quaternion(1, 0, 0, 0);
        current_correction_euler = Vector3f(0, 0, 0);
    } else {
        const Vector3f harmonic_force = get_phase_advanced_harmonic_force();
        const float mass_gain_scale = get_payload_mass_gain_scale(armed, landed);
        current_correction_quat = calculate_correction_from_force(harmonic_force, mass_gain_scale);
        current_correction_euler = calculate_correction_euler_from_force(harmonic_force, mass_gain_scale);
    }
    last_update_ms = get_current_time_ms();

    // ログをSDカードに記録（毎回記録）
    Write_Observer_Log();

}

Quaternion AP_Observer::calculate_correction_from_force(const Vector3f& harmonic_force, float mass_gain_scale) const
{
    const Vector3f euler = calculate_correction_euler_from_force(harmonic_force, mass_gain_scale);
    Quaternion q;
    q.from_euler(euler.x, euler.y, 0.0f);
    q.normalize();
    return q;
}

// オイラー角形式で補正値を計算（ヨー角は常に0）
Vector3f AP_Observer::calculate_correction_euler_from_force(const Vector3f& harmonic_force, float mass_gain_scale) const
{
    float correction_gain = _correction_gain.get();
    if (!isfinite(correction_gain) || !isfinite(mass_gain_scale)) {
        correction_gain = 0.0f;
    } else {
        correction_gain *= mass_gain_scale;
        if (!isfinite(correction_gain)) {
            correction_gain = 0.0f;
        }
    }

    const float force_y = isfinite(harmonic_force.y) ? harmonic_force.y : 0.0f;
    const float force_x = isfinite(harmonic_force.x) ? harmonic_force.x : 0.0f;
    const float fade_roll = isfinite(_fade_gain[1]) ? _fade_gain[1] : 0.0f;
    const float fade_pitch = isfinite(_fade_gain[0]) ? _fade_gain[0] : 0.0f;
    const float platform_mass = get_platform_mass_kg();
    float roll  =  force_y * correction_gain * fade_roll / platform_mass;
    float pitch = -force_x * correction_gain * fade_pitch / platform_mass;

    float max_angle = _max_correction_angle.get();
    if (!isfinite(max_angle)) {
        max_angle = 0.0f;
    }
    roll = constrain_value(roll, -max_angle, max_angle);
    pitch = constrain_value(pitch, -max_angle, max_angle);

    // ヨー角は常に0.0fに固定
    return Vector3f(roll, pitch, 0.0f);
}

Vector3f AP_Observer::get_harmonic_sin_coeff() const
{
    return Vector3f(ekf_state[0][0], ekf_state[1][0], ekf_state[2][0]);
}

Vector3f AP_Observer::get_harmonic_cos_coeff() const
{
    return Vector3f(ekf_state[0][1], ekf_state[1][1], ekf_state[2][1]);
}

Vector3f AP_Observer::get_dc_offset() const
{
    return Vector3f(ekf_state[0][2], ekf_state[1][2], ekf_state[2][2]);
}

Vector3f AP_Observer::get_phase_advanced_harmonic_force() const
{
    if (!ekf_initialized) {
        return Vector3f();
    }
    Vector3f harmonic;
    for (uint8_t axis = 0; axis < EKF_NUM_AXES; axis++) {
        const float* state = ekf_state[axis];
        const float omega = MAX(1.0e-3f, constrain_value(state[3], _ekf_omega_min.get(), _ekf_omega_max.get()));
        const float phase = get_axis_phase_command_rad(axis);
        harmonic[axis] = state[0] * cosf(phase) + (state[1] / omega) * sinf(phase);
    }
    return harmonic;
}

Vector3f AP_Observer::get_phase_advanced_force() const
{
    if (!ekf_initialized) {
        return _payload_filtered;  // 初期化前は通常の外力を返す
    }
    Vector3f phase_advanced = get_phase_advanced_harmonic_force();
    for (uint8_t axis = 0; axis < EKF_NUM_AXES; axis++) {
        phase_advanced[axis] += ekf_state[axis][2];
    }
    return phase_advanced;
}

float AP_Observer::get_payload_mass_gain_scale(bool armed, bool landed) const
{
    if (_mass_enable.get() == 0) {
        return 1.0f;
    }
    if (!armed || landed) {
        return 1.0f;
    }
    const bool confirmed = payload_state == PayloadMassState::VALID ||
                           (payload_state == PayloadMassState::HOLD && payload_last_confirm_us != 0);
    if (!confirmed) {
        return 1.0f;
    }
    const float mass_kg = payload_mass_kg;
    if (!isfinite(mass_kg) || !(mass_kg > 0.0f)) {
        return 1.0f;
    }
    const float scale = PAYLOAD_REF_MASS_KG / mass_kg;
    if (!isfinite(scale)) {
        return PAYLOAD_GAIN_SCALE_MAX;
    }
    return (scale < PAYLOAD_GAIN_SCALE_MAX) ? scale : PAYLOAD_GAIN_SCALE_MAX;
}

float AP_Observer::get_platform_mass_kg() const
{
    const float platform_mass = _platform_mass.get();
    return (isfinite(platform_mass) && platform_mass > 0.0f)
        ? platform_mass
        : DEFAULT_PLATFORM_MASS_KG;
}

float AP_Observer::get_axis_estimated_amplitude(uint8_t axis) const
{
    return axis < EKF_NUM_AXES ? ekf_axis_amp[axis] : 0.0f;
}

float AP_Observer::get_axis_estimated_phase_rad(uint8_t axis) const
{
    return axis < EKF_NUM_AXES ? ekf_axis_phase_rad[axis] : 0.0f;
}

float AP_Observer::get_axis_phase_command_rad(uint8_t axis) const
{
    if (axis == 0) {
        return radians(_phase_pitch.get());
    }
    if (axis == 1) {
        return radians(_phase_roll.get());
    }
    return 0.0f;
}

bool AP_Observer::get_payload_motor_outputs(uint16_t pwm[4]) const
{
    if (hal.rcout == nullptr) {
        return false;
    }

    uint32_t seen_mask = 0;
    for (uint8_t i = 0; i < 4; i++) {
        const auto func = static_cast<SRV_Channel::Function>(SRV_Channel::k_motor1 + i);
        const uint32_t mask = SRV_Channels::get_output_channel_mask(func);
        if (mask == 0 || (mask & (mask - 1U)) != 0U || (seen_mask & mask) != 0U) {
            return false;
        }
        uint8_t chan = 0;
        if (!SRV_Channels::find_channel(func, chan) || ((1U << chan) != mask)) {
            return false;
        }
        seen_mask |= mask;
        pwm[i] = hal.rcout->read(chan);
    }
    return true;
}

bool AP_Observer::get_payload_esc_rpm_samples(float rpm[4], uint8_t valid[4],
                                               double &rpm_squared_sum) const
{
    const float invalid_rpm = AP_Logger::quiet_nanf();
    for (uint8_t i = 0; i < 4; i++) {
        rpm[i] = invalid_rpm;
        valid[i] = 0;
    }
    rpm_squared_sum = 0.0;

#if HAL_WITH_ESC_TELEM
    bool inputs_valid = true;
    uint32_t motor_channel_mask = 0;

    for (uint8_t i = 0; i < 4; i++) {
        const auto function = static_cast<SRV_Channel::Function>(SRV_Channel::k_motor1 + i);
        const uint32_t channel_mask = SRV_Channels::get_output_channel_mask(function);
        uint8_t channel = 0;
        const bool have_channel = SRV_Channels::find_channel(function, channel);
        const bool unique_channel =
            have_channel &&
            channel_mask != 0 &&
            (channel_mask & (channel_mask - 1U)) == 0U &&
            (motor_channel_mask & channel_mask) == 0U &&
            (1U << channel) == channel_mask;
        if (!unique_channel) {
            inputs_valid = false;
        } else {
            motor_channel_mask |= channel_mask;
        }
        if (!have_channel || !AP::esc_telem().get_rpm(channel, rpm[i])) {
            inputs_valid = false;
            continue;
        }
        valid[i] = 1;
        if (!isfinite(rpm[i]) || rpm[i] < 0.0f) {
            inputs_valid = false;
            continue;
        }
        rpm_squared_sum += static_cast<double>(rpm[i]) * static_cast<double>(rpm[i]);
    }

    return inputs_valid && isfinite(rpm_squared_sum);
#else
    return false;
#endif
}

bool AP_Observer::get_payload_battery_voltage(float &voltage, uint32_t now_ms, uint32_t max_age_ms) const
{
    voltage = AP_Logger::quiet_nanf();
#if AP_BATTERY_ENABLED
    AP_BattMonitor &battery = AP::battery();
    voltage = battery.voltage(0);
    if (!battery.healthy(0) || !isfinite(voltage) || !(voltage > 0.0f)) {
        return false;
    }
    const uint32_t last_healthy_ms = battery.get_last_healthy_ms(0);
    return max_age_ms == 0 || (last_healthy_ms != 0 && now_ms - last_healthy_ms <= max_age_ms);
#else
    return false;
#endif
}

void AP_Observer::clear_payload_samples()
{
    payload_sample_count = 0;
    payload_sample_head = 0;
    payload_mean_rpm_squared = 0.0f;
    payload_stddev_rpm_squared = 0.0f;
}

void AP_Observer::append_payload_sample(uint32_t now_ms, float rpm_squared_sum)
{
    payload_samples[payload_sample_head] = {now_ms, rpm_squared_sum};
    payload_sample_head = (payload_sample_head + 1U) % PAYLOAD_WINDOW_SAMPLES;
    if (payload_sample_count < PAYLOAD_WINDOW_SAMPLES) {
        payload_sample_count++;
    }
    calculate_payload_window_statistics();
}

void AP_Observer::calculate_payload_window_statistics()
{
    if (payload_sample_count == 0) {
        payload_mean_rpm_squared = 0.0f;
        payload_stddev_rpm_squared = 0.0f;
        return;
    }

    const uint8_t oldest = (payload_sample_head + PAYLOAD_WINDOW_SAMPLES - payload_sample_count) % PAYLOAD_WINDOW_SAMPLES;
    double sum = 0.0;
    for (uint8_t i = 0; i < payload_sample_count; i++) {
        const uint8_t index = (oldest + i) % PAYLOAD_WINDOW_SAMPLES;
        sum += payload_samples[index].rpm_squared_sum;
    }
    payload_mean_rpm_squared = static_cast<float>(sum / payload_sample_count);

    const uint8_t stddev_count = (payload_sample_count < PAYLOAD_STDDEV_SAMPLES)
        ? payload_sample_count
        : static_cast<uint8_t>(PAYLOAD_STDDEV_SAMPLES);
    const uint8_t stddev_oldest = (payload_sample_head + PAYLOAD_WINDOW_SAMPLES - stddev_count) % PAYLOAD_WINDOW_SAMPLES;
    double recent_sum = 0.0;
    for (uint8_t i = 0; i < stddev_count; i++) {
        const uint8_t index = (stddev_oldest + i) % PAYLOAD_WINDOW_SAMPLES;
        recent_sum += payload_samples[index].rpm_squared_sum;
    }
    const double recent_mean = recent_sum / stddev_count;
    double squared_deviation_sum = 0.0;
    for (uint8_t i = 0; i < stddev_count; i++) {
        const uint8_t index = (stddev_oldest + i) % PAYLOAD_WINDOW_SAMPLES;
        const double deviation = payload_samples[index].rpm_squared_sum - recent_mean;
        squared_deviation_sum += deviation * deviation;
    }
    payload_stddev_rpm_squared = (stddev_count > 1U)
        ? static_cast<float>(sqrt(squared_deviation_sum / (stddev_count - 1U)))
        : 0.0f;
}

bool AP_Observer::confirm_payload_mass(uint32_t now_ms)
{
    const float coefficient = _esc_thrust_coefficient.get();
    const float platform_mass = _platform_mass.get();
    const double mean_rpm_squared = static_cast<double>(payload_mean_rpm_squared);
    if (!isfinite(coefficient) || coefficient <= 0.0f ||
        !isfinite(platform_mass) || platform_mass <= 0.0f ||
        !isfinite(mean_rpm_squared) || mean_rpm_squared < 0.0) {
        return false;
    }

    const double mass =
        (static_cast<double>(coefficient) / static_cast<double>(MASS_GRAVITY)) * mean_rpm_squared -
        static_cast<double>(platform_mass);
    if (!isfinite(mass) || mass < 0.0) {
        return false;
    }

    payload_mass_kg = static_cast<float>(mass);
    if (!isfinite(payload_mass_kg) || payload_mass_kg < 0.0f) {
        payload_mass_kg = 0.0f;
        return false;
    }
    payload_last_confirm_us = static_cast<uint64_t>(now_ms) * 1000ULL;
    payload_last_commit_ms = now_ms;
    payload_state = PayloadMassState::VALID;
    payload_stop_reason = PayloadStopReason::NONE;
    payload_collecting = true;
    return true;
}

void AP_Observer::reset_payload_mass_estimator(PayloadStopReason reason)
{
    clear_payload_samples();
    payload_state = PayloadMassState::UNINITIALIZED;
    payload_stop_reason = reason;
    payload_collecting = false;
    payload_last_commit_ms = 0;
    payload_last_confirm_us = 0;
    payload_mass_kg = 0.0f;
}

void AP_Observer::interrupt_payload_mass_estimator(PayloadStopReason reason)
{
    clear_payload_samples();
    payload_collecting = false;
    payload_last_commit_ms = 0;
    payload_stop_reason = reason;

    if (payload_state == PayloadMassState::VALID || payload_state == PayloadMassState::HOLD) {
        payload_state = PayloadMassState::HOLD;
    } else {
        payload_state = PayloadMassState::UNINITIALIZED;
        payload_last_confirm_us = 0;
        payload_mass_kg = 0.0f;
    }
}

void AP_Observer::update_payload_mass_estimator(bool armed, bool landed, uint32_t now_ms)
{
    if (!armed) {
        if (payload_state != PayloadMassState::UNINITIALIZED ||
            payload_stop_reason != PayloadStopReason::DISARMED ||
            payload_last_confirm_us != 0 ||
            !is_zero(payload_mass_kg)) {
            reset_payload_mass_estimator(PayloadStopReason::DISARMED);
        }
    }

    if (payload_last_attempt_ms != 0 && now_ms - payload_last_attempt_ms < PAYLOAD_SAMPLE_PERIOD_MS) {
        return;
    }
    const uint32_t attempt_delta_ms = (payload_last_attempt_ms == 0) ? 0 : now_ms - payload_last_attempt_ms;
    payload_last_attempt_ms = now_ms;

    if (!armed) {
        Write_Automatic_Payload_Mass_Log(now_ms);
        return;
    }

    if (attempt_delta_ms > PAYLOAD_MAX_SAMPLE_GAP_MS) {
        interrupt_payload_mass_estimator(PayloadStopReason::SAMPLE_GAP);
        Write_Automatic_Payload_Mass_Log(now_ms);
        return;
    }

    if (landed) {
        interrupt_payload_mass_estimator(PayloadStopReason::LANDED);
        Write_Automatic_Payload_Mass_Log(now_ms);
        return;
    }

    const float coefficient = _esc_thrust_coefficient.get();
    if (!isfinite(coefficient) || coefficient <= 0.0f) {
        interrupt_payload_mass_estimator(PayloadStopReason::THRUST_COEFFICIENT_INVALID);
        Write_Automatic_Payload_Mass_Log(now_ms);
        return;
    }

    const float platform_mass = _platform_mass.get();
    if (!isfinite(platform_mass) || platform_mass <= 0.0f) {
        interrupt_payload_mass_estimator(PayloadStopReason::PLATFORM_MASS_INVALID);
        Write_Automatic_Payload_Mass_Log(now_ms);
        return;
    }

    float rpm[4];
    uint8_t rpm_valid[4];
    double rpm_squared_sum = 0.0;
    if (!get_payload_esc_rpm_samples(rpm, rpm_valid, rpm_squared_sum)) {
        interrupt_payload_mass_estimator(PayloadStopReason::MOTORS_INVALID);
        Write_Automatic_Payload_Mass_Log(now_ms);
        return;
    }

    if (!payload_collecting) {
        // The first valid airborne four-RPM sample starts a fresh window.
        clear_payload_samples();
        payload_collecting = true;
        if (payload_state == PayloadMassState::UNINITIALIZED) {
            payload_state = PayloadMassState::COLLECTING;
            payload_stop_reason = PayloadStopReason::NONE;
        }
    }

    const float sample_rpm_squared_sum = static_cast<float>(rpm_squared_sum);
    if (!isfinite(sample_rpm_squared_sum)) {
        interrupt_payload_mass_estimator(PayloadStopReason::MOTORS_INVALID);
        Write_Automatic_Payload_Mass_Log(now_ms);
        return;
    }
    append_payload_sample(now_ms, sample_rpm_squared_sum);

    if (payload_sample_count == PAYLOAD_WINDOW_SAMPLES) {
        if (payload_state != PayloadMassState::VALID ||
            now_ms - payload_last_commit_ms >= PAYLOAD_UPDATE_PERIOD_MS) {
            if (!confirm_payload_mass(now_ms)) {
                interrupt_payload_mass_estimator(PayloadStopReason::MASS_INVALID);
            }
        }
    }

    Write_Automatic_Payload_Mass_Log(now_ms);
}

void AP_Observer::Write_Automatic_Payload_Mass_Log(uint32_t now_ms)
{
#if HAL_LOGGING_ENABLED
    AP_Logger *logger = AP_Logger::get_singleton();
    if (logger == nullptr) {
        return;
    }

    uint32_t window_ms = 0;
    if (payload_sample_count != 0) {
        const uint8_t oldest = (payload_sample_head + PAYLOAD_WINDOW_SAMPLES - payload_sample_count) % PAYLOAD_WINDOW_SAMPLES;
        window_ms = now_ms - payload_samples[oldest].time_ms + PAYLOAD_SAMPLE_PERIOD_MS;
    }
    const float stddev_rpm_squared = (payload_sample_count >= PAYLOAD_STDDEV_SAMPLES)
        ? payload_stddev_rpm_squared
        : AP_Logger::quiet_nanf();
    uint32_t confirm_age_ms = 0;
    if (payload_last_confirm_us != 0) {
        const uint64_t confirm_ms = payload_last_confirm_us / 1000ULL;
        confirm_age_ms = (now_ms >= confirm_ms) ? static_cast<uint32_t>(now_ms - confirm_ms) : 0;
    }
    const float mass_kg = (payload_state == PayloadMassState::UNINITIALIZED) ? 0.0f : payload_mass_kg;

    logger->Write("OBMA", "TimeUS,Mass,State,Stop,MeanR2,StdDev,N,WinMS,AgeMS,LastUS",
                  "s---------", "F---------", "QfBBffHIIQ",
                  get_current_time_us(),
                  mass_kg,
                  static_cast<uint8_t>(payload_state),
                  static_cast<uint8_t>(payload_stop_reason),
                  payload_mean_rpm_squared,
                  stddev_rpm_squared,
                  payload_sample_count,
                  window_ms,
                  confirm_age_ms,
                  payload_last_confirm_us);
#endif
}

// ログをSDカードに記録
void AP_Observer::Write_Observer_Log()
{
#if HAL_LOGGING_ENABLED
    AP_Logger *logger = AP_Logger::get_singleton();
    if (logger == nullptr) {
        return;
    }

    // ログメッセージをカスタムフォーマットで書き込み
    // OBSV: TimeUS, PLX, PLY, PLZ, PFX, PFY, PFZ, FX, FY, CR, CP, SW, CE, ER
    // PFX/PFY/PFZ = phase-advanced force from EKF
    // FX/FY = per-axis estimated frequency (Hz), no fused frequency field
    // CR/CP = correction Euler Roll/Pitch [rad]
    // CE = control enabled flag, ER = EKF reset triggered flag
    const Vector3f phase_advanced = get_phase_advanced_force();
    logger->Write("OBSV", "TimeUS,PLX,PLY,PLZ,PFX,PFY,PFZ,FX,FY,CR,CP,SW,CE,ER",
                  "s-------------", "F-------------",
                  "QffffffffffBBB",
                  AP_HAL::micros64(),
                  _payload_filtered.x,
                  _payload_filtered.y,
                  _payload_filtered.z,
                  phase_advanced.x,      // PFX: phase-advanced force X
                  phase_advanced.y,      // PFY: phase-advanced force Y
                  phase_advanced.z,      // PFZ: phase-advanced force Z
                  ekf_state[0][3] / (2.0f * M_PI), // FX: X-axis frequency
                  ekf_state[1][3] / (2.0f * M_PI), // FY: Y-axis frequency
                  current_correction_euler.x,       // CR: correction roll [rad]
                  current_correction_euler.y,       // CP: correction pitch [rad]
                  (uint8_t)1,                       // SW: 常にON
                  (uint8_t)_control_enabled,        // CE: control enabled
                  (uint8_t)_ekf_reset_triggered);   // ER: EKF reset triggered

    if ((ekf_sample_count % 10U) == 0U) {
        for (uint8_t axis = 0; axis < 2; axis++) {
            logger->Write("OBSD", "TimeUS,AX,D,DD,AMP,PSID,PHCD,OM,FD,VL",
                          "s---d--d--", "F---------", "QBfffffffB",
                          AP_HAL::micros64(),
                          axis,
                          ekf_state[axis][0],
                          ekf_state[axis][1],
                          get_axis_estimated_amplitude(axis),
                          degrees(get_axis_estimated_phase_rad(axis)),
                          degrees(get_axis_phase_command_rad(axis)),
                          ekf_state[axis][3],
                          _fade_gain[axis],
                          ekf_axis_omega_updated[axis]);
        }
    }

    // Clear reset trigger flag after logging
    _ekf_reset_triggered = false;

    for (uint8_t axis = 0; axis < 2; axis++) {
        logger->Write("OBEK", "TimeUS,AX,P00,P22,SS,K0,K2,DV",
                      "s-------", "F-------",
                      "QBfffffB",
                      AP_HAL::micros64(),
                      axis,
                      ekf_axis_p00[axis],
                      ekf_axis_p22[axis],
                      ekf_axis_s[axis],
                      ekf_axis_k0[axis],
                      ekf_axis_k2[axis],
                      ekf_axis_dbg_valid[axis]);
    }

    // Preserve legacy M3 raw inputs at the existing nominal 100 Hz rate.
    Write_Payload_Mass_Log();

    Write_Observer_ESC_Log();
#endif
}

// Legacy M3 raw-input log (logger-only). The field layout is unchanged so
// existing logs and offline analysis tooling remain compatible.
// M1..M4 mirror RCOU semantics: final PWM-equivalent outputs via
// hal.rcout->read on the unique physical channels for Motor1..Motor4 (resolved
// via SRV_Channels masks, never SRV_Channels::get_output_pwm(Function)), and
// Volt is raw AP_BattMonitor instance 0 voltage. The old PWM/voltage mass
// formula is intentionally absent; Mass is the current windowed RPM estimate
// in kg, or NaN until a valid window confirms. OBS_MASS_EN does not gate this
// logging or the estimate.
void AP_Observer::Write_Payload_Mass_Log()
{
#if HAL_LOGGING_ENABLED
    AP_Logger *logger = AP_Logger::get_singleton();
    if (logger == nullptr) {
        return;
    }

    uint16_t pwm[4] = {};
    get_payload_motor_outputs(pwm);
    float volt = AP_Logger::quiet_nanf();
    get_payload_battery_voltage(volt, AP_HAL::millis(), 0);

    double mass = AP_Logger::quiet_nan();
    if (payload_last_confirm_us != 0 &&
        (payload_state == PayloadMassState::VALID || payload_state == PayloadMassState::HOLD) &&
        isfinite(payload_mass_kg) && payload_mass_kg >= 0.0f) {
        mass = static_cast<double>(payload_mass_kg);
    }

    logger->Write("OBM3", "TimeUS,M1,M2,M3,M4,Volt,Mass",
                  "sYYYYv?", "F----00",
                  "QHHHHfd",
                  AP_HAL::micros64(),
                  pwm[0], pwm[1], pwm[2], pwm[3],
                  volt, mass);
#endif
}

// Diagnostic ESC telemetry log (logger-only, 10 Hz).  Motor functions 1-4
// resolve to their configured SRV channels, so FMU OUT1-4 / SERVO9-12 use
// AP_ESC_Telem channels 8-11 on hardware while SITL uses its default 0-3
// motor mapping.  V1..V4 record get_rpm() validity.  ThrN is the sum of
// four valid motor RPM^2 values times ESC_THR_K, and TV reports whether
// the mappings, RPM values, coefficient and total are valid.
void AP_Observer::Write_Observer_ESC_Log()
{
#if HAL_LOGGING_ENABLED && HAL_WITH_ESC_TELEM
    AP_Logger *logger = AP_Logger::get_singleton();
    if (logger == nullptr) {
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - observer_esc_log_last_ms < 100U) {
        return;
    }
    observer_esc_log_last_ms = now_ms;

    float rpm[4];
    uint8_t valid[4];
    double rpm_squared_sum = 0.0;
    bool estimate_valid = get_payload_esc_rpm_samples(rpm, valid, rpm_squared_sum);

    float thrust_total = AP_Logger::quiet_nanf();
    const float coefficient = _esc_thrust_coefficient.get();
    if (!estimate_valid || !isfinite(coefficient) || coefficient <= 0.0f) {
        estimate_valid = false;
    } else {
        const float total = static_cast<float>(rpm_squared_sum * static_cast<double>(coefficient));
        if (isfinite(total)) {
            thrust_total = total;
        } else {
            estimate_valid = false;
        }
    }

    logger->Write("OBER", "TimeUS,RPM1,RPM2,RPM3,RPM4,V1,V2,V3,V4,ThrN,TV",
                  "sqqqq------", "F0000----F-",
                  "QffffBBBBfB",
                  AP_HAL::micros64(),
                  rpm[0], rpm[1], rpm[2], rpm[3],
                  valid[0], valid[1], valid[2], valid[3],
                  thrust_total,
                  (uint8_t)(estimate_valid ? 1 : 0));
#endif
}

#ifdef AP_OBSERVER_REPLAY_TEST
void AP_Observer::force_frequency_estimation_update(const Vector3f& payload)
{
    _payload_filtered = payload;

    if (ekf_initialized) {
        ekf_update(_payload_filtered, 0.01f);
    }

}

void AP_Observer::set_params_for_replay(float freq, float gain)
{
    _correction_gain.set(gain);

    // Reinitialize frequency state for replay runs.
    const float omega = constrain_value(freq * 2.0f * float(M_PI), _ekf_omega_min.get(), _ekf_omega_max.get());
    _ekf_omega_init.set(omega);

    // Ensure EKF re-init uses the new frequency parameter.
    ekf_init();
}

void AP_Observer::set_ekf_w_init_hz_for_replay(float freq_hz)
{
    const float omega = freq_hz * 2.0f * M_PI;
    _ekf_omega_init.set(omega);
    ekf_init();
}

void AP_Observer::set_ekf_process_noises_for_replay(float q_d,
        float q_dd,
        float q_c)
{
    _ekf_q_d.set(MAX(0.0f, q_d));
    _ekf_q_d_dot.set(MAX(0.0f, q_dd));
    _ekf_q_c.set(MAX(0.0f, q_c));
}

void AP_Observer::set_ekf_q_w_for_replay(float q_w)
{
    _ekf_q_omega.set(q_w);
}

void AP_Observer::set_ekf_r_meas_for_replay(float r_meas)
{
    _ekf_r_meas.set(r_meas);
}

void AP_Observer::set_phase_for_replay(float roll_phase_deg, float pitch_phase_deg)
{
    _phase_roll.set(constrain_value(roll_phase_deg, -180.0f, 180.0f));
    _phase_pitch.set(constrain_value(pitch_phase_deg, -180.0f, 180.0f));
}

void AP_Observer::set_ekf_innovation_limits_for_replay(float innov_max)
{
    _ekf_innov_max.set(MAX(1.0e-3f, innov_max));
}






#endif
