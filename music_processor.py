import librosa # pyright: ignore[reportMissingImports]
import numpy as np
import sounddevice as sd
import time
import os
import traceback
import threading

class MusicDriver:
    def __init__(self, file_path, known_bpm=None):
        self.file_path = file_path
        self.is_playing = False
        self.is_analyzed = False
        self.start_time = 0
        self.beat_times = np.array([])
        
        # --- 1. 読み込み ---
        try:
            self.y, self.sr = librosa.load(file_path, sr=22050)
        except Exception as e:
            print(f"[Error] Load failed for {file_path}: {e}")
            self.y, self.sr = np.zeros(100), 22050
            self.bpm_value = 120.0
            self.is_analyzed = True
            return

        self.bpm_value = known_bpm if known_bpm else 120.0
        
        # --- 2. バックグラウンド解析 ---
        print(f"[{os.path.basename(file_path)}] 再生準備完了！裏で解析を開始します...")
        
        self.analysis_thread = threading.Thread(
            target=self._analyze_beats_async, 
            args=(self.bpm_value,)
        )
        self.analysis_thread.daemon = True
        self.analysis_thread.start()

    def _analyze_beats_async(self, start_bpm_val):
        """裏側で実行される重い解析処理"""
        try:
            self.tempo, self.beat_frames = librosa.beat.beat_track(
                y=self.y, sr=self.sr, start_bpm=start_bpm_val, tightness=100
            )
            
            if isinstance(self.tempo, np.ndarray):
                self.bpm_value = float(self.tempo[0])
            else:
                self.bpm_value = float(self.tempo)
                
            self.beat_times = librosa.frames_to_time(self.beat_frames, sr=self.sr)
            
            self.is_analyzed = True 
            print(f"\n[解析完了!!] {os.path.basename(self.file_path)} -> {self.bpm_value:.2f} BPM")
            
        except Exception as e:
            print(f"[Error] Async Beat track failed: {e}")
            self.bpm_value = 120.0 
            self.beat_times = np.array([])
            self.is_analyzed = True

    def play(self):
        # 再生開始
        sd.play(self.y, self.sr)
        self.start_time = time.time()
        self.is_playing = True

    # ▼▼▼ 追加したメソッド ▼▼▼
    def stop(self):
        """再生を停止する"""
        sd.stop()
        self.is_playing = False
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    def get_current_beat_phase(self):
        if not self.is_playing: return None
        
        if not self.is_analyzed or len(self.beat_times) == 0:
            return None

        current_time = time.time() - self.start_time
        duration = len(self.y) / self.sr
        if current_time > duration:
            self.is_playing = False
            return None

        idx = np.searchsorted(self.beat_times, current_time)
        if idx >= len(self.beat_times) or idx == 0:
            if idx >= len(self.beat_times) and len(self.beat_times) > 1:
                last_interval = self.beat_times[-1] - self.beat_times[-2]
                time_since_last = current_time - self.beat_times[-1]
                phase = (time_since_last / last_interval) * 2 * np.pi
                return phase % (2 * np.pi)
            return 0.0

        t_prev = self.beat_times[idx - 1]
        t_next = self.beat_times[idx]
        interval = t_next - t_prev
        if interval <= 0: return 0.0
        
        progress = (current_time - t_prev) / interval
        phase = progress * 2 * np.pi
        return phase