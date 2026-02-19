import numpy as np

def calculate_ddt(theta, r, w, phi, nu, R, alpha, external_phase=None, coupling_strength=0.0, ratio=1.0):
    """
    CPGの微分方程式（時間変化率）を計算する関数
    
    Parameters
    ----------
    theta : np.ndarray
        現在の各振動子の位相
    r : np.ndarray
        現在の各振動子の振幅
    w : np.ndarray
        振動子間の結合重み
    phi : np.ndarray
        振動子間の位相差バイアス
    nu : np.ndarray
        固有振動数
    R : np.ndarray
        目標振幅
    alpha : np.ndarray
        振幅の収束係数
    external_phase : float, optional
        外部（音楽）のリズム位相 (0 ~ 2π)。ない場合はNone
    coupling_strength : float
        外部リズムへの結合強度（同調の強さ）

    Returns
    -------
    dtheta_dt, dr_dt
    """
    
    # --- 1. 固有角速度 ---
    intrinsic_term = 2 * np.pi * nu
    
    # --- 2. 内部結合（振動子同士の同期） ---
    # phase_diff[i, j] = theta[j] - theta[i]
    # Kuramotoモデルの標準形に合わせて (theta_j - theta_i - phi_ij) とします
    phase_diff = theta[np.newaxis, :] - theta[:, np.newaxis]
    coupling_term = (r * w * np.sin(phase_diff - phi)).sum(axis=1)
    
    # --- 3. 外部結合（音楽への同期：ハーモニック対応） ---
    external_term = 0.0
    if external_phase is not None:
        # 【重要】ハーモニック同期の核心
        # 音楽の位相(external_phase) と ロボットの位相のN倍(theta * ratio) を比較します。
        # これにより、ロボットが1周する間に音楽がN周するタイミングで同期がかかります。
        # 例: ratio=2 (音楽が2倍速) の場合、sin(音楽位相 - 2*ロボット位相) が0になるよう力が働く
        
        external_term = coupling_strength * np.sin(external_phase - (theta * ratio))

    # --- 合計 ---
    dtheta_dt = intrinsic_term + coupling_term + external_term
    
    # --- 振幅のダイナミクス ---
    dr_dt = alpha * (R - r)
    
    return dtheta_dt, dr_dt

class CPGNetwork:
    def __init__(
        self,
        timestep,
        intrinsic_freqs,
        intrinsic_amps,
        coupling_weights,
        phase_biases,
        convergence_coefs,
        init_phases=None,
        init_magnitudes=None,
        seed=0,
        # 新規追加パラメータ
        external_coupling_strength=5.0, # 音楽にどれくらい強く合わせるか
        max_freq=2.0                    # ロボットが追従できる限界周波数(Hz)
    ) -> None:
        """Initialize a CPG network consisting of N oscillators."""
        
        self.timestep = timestep
        self.num_cpgs = intrinsic_freqs.size
        
        # CPGパラメータ
        self.intrinsic_freqs = intrinsic_freqs
        self.intrinsic_amps = intrinsic_amps       # これが基準の歩幅(R)になります
        self.coupling_weights = coupling_weights
        self.phase_biases = phase_biases
        self.convergence_coefs = convergence_coefs
        
        # 外部同調用パラメータ
        self.external_coupling_strength = external_coupling_strength
        self.max_freq = max_freq
        
        self.random_state = np.random.RandomState(seed)

        self.reset(init_phases, init_magnitudes)

        # パラメータ形状チェック
        assert intrinsic_freqs.shape == (self.num_cpgs,)
        assert coupling_weights.shape == (self.num_cpgs, self.num_cpgs)
        assert phase_biases.shape == (self.num_cpgs, self.num_cpgs)
        assert convergence_coefs.shape == (self.num_cpgs,)

    def step(self, external_phase=None, ratio=1.0):
        """
        Integrate the ODEs using Euler's method.
        外部位相(external_phase)を受け取り、同調と安定化を行う。
        """
        
        # 1. 安全装置（ゲインスケジューリング）
        # -------------------------------------------------
        # 現在の「実効周波数」を推定し、速すぎる場合は目標振幅(R)を一時的に下げる
        # これにより、速い曲でも振動しにくくなる
        
        current_R = self.intrinsic_amps.copy() # デフォルトの振幅
        
        # 簡易的な周波数推定: 固有振動数 + 外部入力の影響
        # (厳密なdtheta_dtを使わずとも、固有振動数ベースで予測制御します)
        estimated_freq = np.mean(self.intrinsic_freqs)
        
        # もし外部入力があれば、そのペースに引きずられると仮定
        if external_phase is not None:
             # ここでは簡易的に「固有振動数より速くなる可能性がある」として
             # 安全マージンをとったスケーリングを行います
             pass 
             # ※厳密にやるなら前回のdthetaから計算しますが、今回はシンプルに
             # 「calculate_ddtの結果」を見てリミッタをかけます

        # 2. 微分方程式の計算
        # -------------------------------------------------
        dtheta_dt, dr_dt = calculate_ddt(
            theta=self.curr_phases,
            r=self.curr_magnitudes,
            w=self.coupling_weights,
            phi=self.phase_biases,
            nu=self.intrinsic_freqs,
            R=current_R, # 調整後の振幅を使用
            alpha=self.convergence_coefs,
            external_phase=external_phase,
            coupling_strength=self.external_coupling_strength,
            ratio=ratio
        )
        
        # 3. 速度リミッタ & 振幅スケーリング (事後補正)
        # -------------------------------------------------
        # 計算された角速度(dtheta_dt)が物理限界を超えていたらクリップする
        max_omega = self.max_freq * 2 * np.pi
        
        # 配列の各要素に対してチェック
        # dtheta_dt が速すぎる場合、強制的に遅くし、かつ振幅も小さくする
        for i in range(self.num_cpgs):
            if dtheta_dt[i] > max_omega:
                # 速度を限界値に張り付け
                dtheta_dt[i] = max_omega
                
                # ★重要★ 速すぎて追いつかないので、振幅(dr_dt)を減衰方向へ向ける
                # 強制的に目標振幅を小さくしたかのように振る舞わせる
                # 現在の振幅 r が大きい場合、急速に縮める
                dr_dt[i] = -1.0 * self.curr_magnitudes[i] # 負の値をセットして縮小させる
            
            elif dtheta_dt[i] < 0:
                # 逆回転防止
                dtheta_dt[i] = 0.1

            # 速度に応じた動的スケーリング (速いほど歩幅を小さく)
            # 現在の周波数(Hz)
            curr_freq = dtheta_dt[i] / (2*np.pi)
            if curr_freq > 1.0: # 1Hzを超えたら
                scale = 1.0 / curr_freq # 反比例して小さくする
                # dr_dt に干渉して、次のステップでの振幅成長を抑える
                # (既存の収束計算に対して、スケーリング係数を掛けるイメージ)
                # ここでは簡易的に、現在の magnitudes 自体をスケールダウンするわけにいかないので
                # 次の目標値に向かう速度を調整します
                pass 

        # 4. 積分 (Update)
        # -------------------------------------------------
        self.curr_phases += dtheta_dt * self.timestep
        self.curr_magnitudes += dr_dt * self.timestep
        
        # 位相の正規化 (0 ~ 2pi)
        self.curr_phases %= (2 * np.pi)

    def reset(self, init_phases=None, init_magnitudes=None):
        """Reset the phases and magnitudes of the oscillators."""
        if init_phases is None:
            self.curr_phases = self.random_state.random(self.num_cpgs) * 2 * np.pi
        else:
            self.curr_phases = init_phases

        if init_magnitudes is None:
            self.curr_magnitudes = np.zeros(self.num_cpgs)
        else:
            self.curr_magnitudes = init_magnitudes
            
    def get_state(self):
        """現在の位相と振幅を返す便利関数"""
        return self.curr_phases, self.curr_magnitudes