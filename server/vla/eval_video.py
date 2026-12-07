"""auto_evalが残した頭部・手首カメラのコマ(<試し>/head/*.jpg・wrist/*.jpg)を、左右に並べたmp4にする。

    python eval_video.py data/vla/eval/<run>   # <run>/[r<回>/]<ポリシー>/pos<N>/ごとに video.mp4 を作る
"""
import argparse
import bisect
import json
from pathlib import Path

import cv2

HEIGHT = 480


def frames(folder):
    files = sorted(folder.glob('*.jpg'), key=lambda f: float(f.stem))
    return [float(f.stem) for f in files], files


def fit(img):
    return cv2.resize(img, (round(img.shape[1] * HEIGHT / img.shape[0]), HEIGHT))


def make_video(trial, fps):
    head_t, head_f = frames(trial / 'head')
    wrist_t, wrist_f = frames(trial / 'wrist')
    if not head_f:
        return None
    result = {}
    if (trial / 'result.json').exists():
        result = json.loads((trial / 'result.json').read_text())
    label = f"{result.get('policy', trial.parent.name)} {trial.name}"
    if 'success_guess' in result:
        label += '  guess: ' + ('success' if result['success_guess'] else 'fail')
    out = trial / 'video.mp4'
    writer = None
    t0 = head_t[0]
    for t, f in zip(head_t, head_f):
        img = fit(cv2.imread(str(f)))
        if wrist_f:
            i = min(max(bisect.bisect_left(wrist_t, t), 0), len(wrist_t) - 1)
            img = cv2.hconcat([img, fit(cv2.imread(str(wrist_f[i])))])
        cv2.putText(img, f'{label}  {t - t0:5.1f}s', (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
        cv2.putText(img, f'{label}  {t - t0:5.1f}s', (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        if writer is None:
            writer = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*'mp4v'), fps, (img.shape[1], img.shape[0]))
        writer.write(img)
    writer.release()
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run', type=Path)
    ap.add_argument('--fps', type=float, default=15.0)
    args = ap.parse_args()
    for trial in sorted(p.parent for p in args.run.glob('**/pos*/head')):
        out = make_video(trial, args.fps)
        if out:
            print(out)


if __name__ == '__main__':
    main()
