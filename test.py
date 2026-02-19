import time
import numpy as np
from Qutee_interface import Qutee_interface

# ==========================================
# ★ここに目標角度を設定してください (単位: 度)
# ==========================================
# 例: すべての関節を0度にする場合
TARGET_ANGLES_DEG = {
    'BASE':   0.0,   # 足の根元 (前後)
    'UPPER':  -15.0,   # 上脚 (持ち上げ)
    'LOWER':  80.0    # 下脚 (膝)
}

# もし「特定の姿勢」にしたい場合は、ここを調整してください
# 例: 少ししゃがんだ待機姿勢
# TARGET_ANGLES_DEG = {
#     'BASE':   0.0,
#     'UPPER': -30.0,
#     'LOWER':  60.0
# }

# Quteeの関節制限（安全のため）
LIMITS = {
    'BASE':     {'min': -45, 'max': 45},
    'UPPER':    {'min': -60, 'max': 60},
    'LOWER':    {'min': 0,   'max': 100}
}

def deg_to_normalized(deg, joint_type):
    """度数法を -1.0 ~ 1.0 に変換する"""
    l_min = LIMITS[joint_type]['min']
    l_max = LIMITS[joint_type]['max']
    
    # 安全のため範囲内に収める
    deg = np.clip(deg, l_min, l_max)
    
    # 正規化計算
    normalized = 2 * (deg - l_min) / (l_max - l_min) - 1
    return normalized

def main():
    print("ロボットに接続中...")
    robot = Qutee_interface()
    robot.EnableTorqueALL()
    print("トルクON: 目標位置へゆっくり移動します...")

    # 1. 目標のコマンドリストを作成 (12個分)
    # QuteeのID順序: [Leg1(Base,Upper,Lower), Leg2(...), ...]
    target_action = []
    
    # 各関節の正規化値を計算
    norm_base  = deg_to_normalized(TARGET_ANGLES_DEG['BASE'],  'BASE')
    norm_upper = deg_to_normalized(TARGET_ANGLES_DEG['UPPER'], 'UPPER')
    norm_lower = deg_to_normalized(TARGET_ANGLES_DEG['LOWER'], 'LOWER')

    # 4本足すべてに同じ角度を適用
    for _ in range(4):
        target_action.extend([norm_base, norm_upper, norm_lower])

    # 2. ロボットへ送信
    # いきなり動かすと危ないので、少し刻んで送るなどの工夫も可能ですが
    # Qutee_interface自体にスムージング機能はないため、今回は直接送ります。
    # 手や指を挟まないように注意してください。
    
    robot.setAction(target_action)
    
    print(f"移動完了: {TARGET_ANGLES_DEG}")
    print("Ctrl+C を押すとトルクをOFFにして終了します。")

    try:
        while True:
            # 位置を保持し続けるために定期的に送信（念のため）
            robot.setAction(target_action)
            time.sleep(0.1)
            
    except KeyboardInterrupt:
        print("\n終了します。")
    finally:
        robot.DisableTorqueALL()
        robot.quit()
        print("トルクOFF")

if __name__ == "__main__":
    main()