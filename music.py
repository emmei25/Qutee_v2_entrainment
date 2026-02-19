import librosa # pyright: ignore[reportMissingImports]
import numpy as np

def test_beat_tracking(file_path):
    print(f"🎵 音楽ファイルを読み込んでいます: {file_path}")
    print("少々お待ちください...")
    
    # 1. 音声ファイルの読み込み
    # y: 音声の波形データ（数値の配列）
    # sr: サンプリングレート（1秒間あたりのデータ数。デフォルトは22050Hz）
    y, sr = librosa.load(file_path, sr=22050)
    
    print("解析中...")

    # 2. BPM（テンポ）とビートの抽出
    # tempo: 推定されたBPM
    # beat_frames: ビートが鳴った瞬間のフレーム（配列のインデックス）番号
    tempo, beat_frames = librosa.beat.beat_track(y=y, sr=sr)

    # 3. フレーム番号を「時間（秒）」に変換
    beat_times = librosa.frames_to_time(beat_frames, sr=sr)
    
    # 配列から数値を取り出す（librosaのバージョンによる違いを吸収）
    bpm_value = float(tempo[0]) if isinstance(tempo, np.ndarray) else float(tempo)

    # --- 結果の表示 ---
    print("\n" + "="*30)
    print("✅ 解析完了！")
    print("="*30)
    print(f"📊 推定BPM (Tempo) : {bpm_value:.2f} BPM")
    print(f"🥁 検出された総ビート数: {len(beat_times)} 回")
    
    print("\n⏱️ 最初の5拍のタイミング (秒):")
    for i, t in enumerate(beat_times[:5]):
        print(f"  {i+1}拍目: {t:.3f} 秒")
        
    print("⏱️ 最後の5拍のタイミング (秒):")
    for i, t in enumerate(beat_times[-5:]):
        print(f"  {len(beat_times)-5+i+1}拍目: {t:.3f} 秒")
    print("="*30)

if __name__ == "__main__":
    # テストしたい音楽ファイルのパスをここに入力してください
    # 例: "music/test_song.wav"
    sample_file = "./music/dr_bpm080_rock.wav" 
    
    try:
        test_beat_tracking(sample_file)
    except Exception as e:
        print(f"エラーが発生しました: {e}")