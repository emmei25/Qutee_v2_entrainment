import numpy as np

# ==========================================
# ★歩容タイプの設定★
# ==========================================
GAIT_TYPE = "SPIDER"

def get_qutee_target_angles(phase, magnitude, leg_index):
    """
    後ろ足の引きずりを解消するために、
    Leg 2, 3 だけ足を高く上げるロジックを追加したバージョン。
    """

    # 1. 動作パラメータの定義
    # ----------------------------------------------------
    # デフォルトのパラメータ設定
    lift_amp_upper = 0.5 * magnitude
    bend_amp_lower = 0.2 # 足上げ時の膝の曲げ具合(デフォルト)

    if GAIT_TYPE == "SPIDER":
        # === クモ歩行 (Spider Gait) 設定 ===
        offset_base  = np.deg2rad(0.0)
        offset_upper = np.deg2rad(-15.0) 
        offset_lower = np.deg2rad(90.0) 

        swing_amp_base  = 0.4 * magnitude 

    else:
        # === 通常歩行 ===
        offset_base  = 0.0
        offset_upper = 0.0
        offset_lower = 0.0
        swing_amp_base  = 0.5 * magnitude
        lift_amp_upper  = 0.5 * magnitude

    # 2. 進行方向の符号
    # ----------------------------------------------------
    if GAIT_TYPE == "SPIN":
        if leg_index in [0, 2]: direction_sign = 1.0
        else: direction_sign = -1.0
    else:
        # 左右の方向反転 (Leg 0,3 vs Leg 1,2)
        if leg_index in [0, 3]:
            direction_sign = 1.0
        else:
            direction_sign = -1.0

    # 3. 軌道生成 (Trajectory Generation)
    # ----------------------------------------------------
    phi = phase % (2 * np.pi)
    swing_ratio = 0.5
    swing_limit = 2 * np.pi * swing_ratio
    
    # 初期化
    target_base  = offset_base
    target_upper = offset_upper
    target_lower = offset_lower

    if phi < swing_limit:
        # ==========================
        # Swing Phase (足を上げて前に出す)
        # ==========================
        t = phi / swing_limit 
        
        # --- Baseの制御 (台形: 移動 -> 待機) ---
        move_finish_time = 0.8 
        if t < move_finish_time:
            t_base = t / move_finish_time
            forward_motion = -np.cos(t_base * np.pi)
        else:
            forward_motion = 1.0 
            
        target_base = offset_base + (forward_motion * swing_amp_base * direction_sign)
        
        # --- Upper / Lower の制御 ---
        lift_signal = np.sin(t * np.pi) 
        
        if GAIT_TYPE == "SPIDER":
            # ここで、上で設定した「後ろ足用の値」が適用されます
            target_upper = offset_upper - (lift_signal * lift_amp_upper)
            
            # 膝下の制御: 後ろ足の場合は bend_amp_lower が大きくなっているので
            # グイッと曲がって地面を回避します
            target_lower = offset_lower - (lift_signal * bend_amp_lower)
        else:
            target_upper = offset_upper - (lift_signal * lift_amp_upper)
            target_lower = offset_lower + (lift_signal * lift_amp_upper)

    else:
        # ==========================
        # Stance Phase (足を着いて後ろに蹴る)
        # ==========================
        t = (phi - swing_limit) / (2 * np.pi - swing_limit)
        
        backward_motion = (1.0 - 2.0 * t)
        target_base = offset_base + (backward_motion * swing_amp_base * direction_sign)
        
        if GAIT_TYPE == "SPIDER":
            # 沈み込み防止
            support_bias_upper = 0.15 
            support_bias_lower = 0.05
            
            target_upper = offset_upper + support_bias_upper
            target_lower = offset_lower + support_bias_lower
        else:
            target_upper = offset_upper
            target_lower = offset_lower

    return [target_base, target_upper, target_lower]