import tkinter as tk
import os
import math
import numpy as np
import threading
import signal
import sys
import time
import contextlib
import sounddevice as sd  # 停止用に必要
from collections import deque 
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

# === 自作モジュールのインポート ===
from music_processor import MusicDriver
from Qutee_interface import Qutee_interface
from cpgnet import CPGNetwork 
from kinematics import get_qutee_target_angles

# === 設定 ===
MUSIC_DIR = "./music"
DT = 0.02
PHASE_OFFSET = 1.5 + np.pi
GRAPH_LEN = 100 

# ★調整用パラメータ
IDLE_FREQ = 0.8           
FREQ_SMOOTHING = 0.02     
MAX_COUPLING = 40.0       
SYNC_THRESHOLD = 0.15     
DEFAULT_MAG = 1.0         

LIMITS = {
    'BASE':     {'min': -45, 'max': 45},
    'UPPER':    {'min': -60, 'max': 60},
    'LOWER':    {'min': 0,   'max': 100}
}

@contextlib.contextmanager
def suppress_stderr():
    with open(os.devnull, "w") as fnull:
        old_stderr = os.dup(2)
        try:
            os.dup2(fnull.fileno(), 2)
            yield
        finally:
            os.dup2(old_stderr, 2)
            os.close(old_stderr)

def rad_to_normalized(angle_rad, joint_type):
    deg = np.degrees(angle_rad)
    l_min = LIMITS[joint_type]['min']
    l_max = LIMITS[joint_type]['max']
    deg = np.clip(deg, l_min, l_max)
    return 2 * (deg - l_min) / (l_max - l_min) - 1

class MusicRobotApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Qutee Music Sync")
        
        self.drivers_cache = {} 
        self.current_driver = None
        self.is_system_running = True 
        self.last_update_time = time.time()

        # 内部状態
        self.current_freq = IDLE_FREQ
        self.current_coupling = 0.0

        # グラフデータ
        self.data_music = deque([0.0]*GRAPH_LEN, maxlen=GRAPH_LEN)
        self.data_robot = deque([0.0]*GRAPH_LEN, maxlen=GRAPH_LEN)
        self.update_counter = 0

        self.init_robot_system()
        self.create_widgets()
        self.root.after(200, self.start_loading_process)

    def init_robot_system(self):
        try:
            with suppress_stderr():
                self.robot = Qutee_interface()
                self.robot.EnableTorqueALL()
            
            # SPIDER GAIT の位相設定
            phases_vector = np.array([0.0, 1.5 * np.pi, 0.5 * np.pi, 1.0 * np.pi])
            phase_biases = (phases_vector[:, None] - phases_vector[None, :] + np.pi) % (2 * np.pi) - np.pi
            
            self.cpg = CPGNetwork(
                timestep=DT,
                intrinsic_freqs=np.ones(4) * self.current_freq,
                intrinsic_amps=np.ones(4) * DEFAULT_MAG,
                coupling_weights=(np.abs(phase_biases) > 0) * 10.0,
                phase_biases=phase_biases,
                convergence_coefs=np.ones(4) * 20.0,
                init_magnitudes=np.ones(4) * DEFAULT_MAG,
                # 最初は外部結合を0にしておく
                external_coupling_strength=0.0,
                max_freq=3.0
            )
        except: 
            print("Robot Init Failed")
            self.is_system_running = False

    def create_widgets(self):
        self.bpm_label = tk.Label(self.root, text="Ready", font=("Arial", 14, "bold"))
        self.bpm_label.pack(pady=5)
        self.music_listbox = tk.Listbox(self.root, width=50, height=6)
        self.music_listbox.pack(pady=5)
        
        btn_frame = tk.Frame(self.root)
        btn_frame.pack(pady=5)
        self.btn_play = tk.Button(btn_frame, text="▶ Play", width=10, command=self.start_music, state="disabled")
        self.btn_play.pack(side="left", padx=5)
        self.btn_stop = tk.Button(btn_frame, text="■ Stop", width=10, command=self.stop_music)
        self.btn_stop.pack(side="left", padx=5)

        self.fig = Figure(figsize=(5, 2.5)); self.ax = self.fig.add_subplot(111)
        self.ax.set_ylim(-1.2, 1.2); self.line_music, = self.ax.plot([], [], color='red')
        self.line_robot, = self.ax.plot([], [], color='blue')
        self.canvas_widget = FigureCanvasTkAgg(self.fig, master=self.root); self.canvas_widget.get_tk_widget().pack()

    def start_loading_process(self):
        # --- 1. 初期姿勢へ移動 ---
        print("初期姿勢へ移動中...")
        init_action = []
        for leg_i in range(4):
            # phase=0.0, magnitude=0.0 で初期姿勢の角度を取得
            angles = get_qutee_target_angles(phase=0.0, magnitude=0.0, leg_index=leg_i)
            init_action.extend([
                rad_to_normalized(angles[0], 'BASE'),
                rad_to_normalized(angles[1], 'UPPER'),
                rad_to_normalized(angles[2], 'LOWER')
            ])
        
        with suppress_stderr():
            self.robot.setAction(init_action)
        
        # --- 2. 1秒間待機 ---
        print("1秒間待機します...")
        time.sleep(1.0)
        
        # --- 3. その後、通常のロード処理とループを開始 ---
        if not os.path.exists(MUSIC_DIR): os.makedirs(MUSIC_DIR)
        files = [f for f in os.listdir(MUSIC_DIR) if f.endswith(".wav")]
        for f in files:
            self.drivers_cache[f] = MusicDriver(os.path.join(MUSIC_DIR, f))
            self.music_listbox.insert(tk.END, f)
        
        self.btn_play.config(state="normal")
        print("歩行ループ開始")
        self.control_step()

    def start_music(self):
        sel = self.music_listbox.curselection()
        if not sel: return
        self.stop_music() # 二重再生防止
        fname = self.music_listbox.get(sel[0])
        self.current_driver = self.drivers_cache[fname]
        threading.Thread(target=self.current_driver.play, daemon=True).start()

    def stop_music(self):
        if self.current_driver:
            self.current_driver.is_playing = False
            sd.stop() # ★音楽を強制停止
            self.current_driver = None

    def control_step(self):
        if not self.is_system_running: return
        try:
            now = time.time(); real_dt = now - self.last_update_time; self.last_update_time = now
            
            goal_freq = IDLE_FREQ
            target_coupling = 0.0
            music_phase_input = None

            if self.current_driver and self.current_driver.is_playing:
                bpm = getattr(self.current_driver, 'bpm_value', 120.0)
                goal_freq = bpm / 60.0
                raw_phase = self.current_driver.get_current_beat_phase()
                
                if abs(self.current_freq - goal_freq) < SYNC_THRESHOLD:
                    target_coupling = MAX_COUPLING
                    if raw_phase is not None:
                        music_phase_input = (raw_phase + PHASE_OFFSET) % (2 * np.pi)

            # パラメータ更新
            self.current_freq += FREQ_SMOOTHING * (goal_freq - self.current_freq)
            self.current_coupling += 0.05 * (target_coupling - self.current_coupling)

            # CPG更新（★Leg 0だけに外部結合を適用する）
            self.cpg.intrinsic_freqs[:] = self.current_freq
            # すべての足に同じ強さを与えるのではなく、配列として渡す
            # cpgnet.pyの仕様に合わせて external_coupling_strength を制御
            self.cpg.external_coupling_strength = np.zeros(4)
            self.cpg.external_coupling_strength[0] = self.current_coupling # 右前足のみ同期
            
            self.cpg.timestep = real_dt
            self.cpg.step(external_phase=music_phase_input)
            phases, mags = self.cpg.get_state()
            
            # 描画
            self.data_music.append(math.sin(music_phase_input) if music_phase_input is not None else 0.0)
            self.data_robot.append(math.sin(phases[0]))
            self.update_counter += 1
            if self.update_counter % 5 == 0:
                y_m, y_r = list(self.data_music), list(self.data_robot)
                self.line_music.set_data(range(len(y_m)), y_m)
                self.line_robot.set_data(range(len(y_r)), y_r)
                self.ax.set_xlim(0, len(y_m))
                self.canvas_widget.draw_idle()

            self.bpm_label.config(text=f"{self.current_freq:.2f}Hz ({'SYNC' if self.current_coupling > 5 else 'ADJ'})")

            actions = []
            for i in range(4):
                tgt = get_qutee_target_angles(phases[i], mags[i], i)
                actions.extend([rad_to_normalized(tgt[0],'BASE'), rad_to_normalized(tgt[1],'UPPER'), rad_to_normalized(tgt[2],'LOWER')])
            with suppress_stderr(): self.robot.setAction(actions)

        except Exception as e:
            print(f"Error in control loop: {e}")
        
        if self.is_system_running: self.root.after(20, self.control_step)

    def on_close(self):
        print("\n[Shutdown] Disabling Torque...")
        self.is_system_running = False
        self.stop_music()
        try:
            with suppress_stderr():
                for _ in range(5): # 念入りにトルクオフ
                    self.robot.DisableTorqueALL()
                    time.sleep(0.05)
                self.robot.quit()
        except: pass
        self.root.quit()
        self.root.destroy()
        print("Done.")

if __name__ == "__main__":
    root = tk.Tk()
    app = MusicRobotApp(root)
    
    # Ctrl+C ハンドラ
    def signal_handler(sig, frame):
        app.on_close()
        sys.exit(0)
    
    signal.signal(signal.SIGINT, signal_handler)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    
    try:
        root.mainloop()
    except KeyboardInterrupt:
        app.on_close()