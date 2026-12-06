"""記録(お手本とauto_rolloutの試行)から「成功までの残りの長さ」を予測する価値関数を学習し、
エピソードごとにコマごとの有利さ(advantage.json)を書く。convert_episodes.py --advantageがこれを読む。

    python value.py data/vla/raw/<demos> data/vla/raw/<rollouts> --out data/vla/value/<name>

画像の特徴はImageNetで学習したResNet18(固定)で出し、関節角と合わせて小さなMLPで区間ごとの確率を出す。
"""
import argparse
import io
import json
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torchvision
from PIL import Image
from rosbags.typesys import Stores, get_typestore

from convert_episodes import CAMERAS, STATE_TOPIC, frames, read_episode

BINS = 51


def load_info(path):
    info = json.loads((path / 'episode.json').read_text())
    # お手本(auto_collect・テレオペ)と割って入った動作は成功として扱う。ポリシーの試行だけsuccessを見る。
    kind = info.get('kind', 'demo')
    return kind, bool(info.get('success', True)) if kind == 'policy' else True


class Encoder:
    def __init__(self, device):
        net = torchvision.models.resnet18(weights=torchvision.models.ResNet18_Weights.IMAGENET1K_V1)
        net.fc = nn.Identity()
        self.net = net.eval().to(device)
        self.device = device
        self.mean = torch.tensor([0.485, 0.456, 0.406], device=device).view(1, 3, 1, 1)
        self.std = torch.tensor([0.229, 0.224, 0.225], device=device).view(1, 3, 1, 1)

    @torch.no_grad()
    def __call__(self, jpegs, batch=64):
        out = []
        for i in range(0, len(jpegs), batch):
            imgs = [np.asarray(Image.open(io.BytesIO(j)).convert('RGB').resize((224, 224))) for j in jpegs[i:i + batch]]
            x = torch.from_numpy(np.stack(imgs)).to(self.device).permute(0, 3, 1, 2).float() / 255.0
            out.append(self.net((x - self.mean) / self.std).cpu().numpy().astype(np.float16))
        return np.concatenate(out)


def features(path, encoder, cache, fps, typestore):
    """エピソードのコマごとの[頭部512, 手首512, 関節角6]。変換と同じコマの切り出し方にする。"""
    file = cache / f'{path.parent.name}__{path.name}.npz'
    if file.exists():
        return np.load(file)['x']
    images, joints = read_episode(path, typestore)
    result = frames(images, joints, fps)
    if result is None:
        return None
    _, data = result
    x = np.concatenate([encoder(data[name]).astype(np.float32) for name in CAMERAS]
                       + [data[STATE_TOPIC].astype(np.float32)], axis=1)
    np.savez(file, x=x)
    return x


def targets(n, success, scale, fail_cost):
    """コマごとの正規化した価値。1コマごとに−1、失敗で終われば最後にさらに−fail_cost。"""
    remaining = np.arange(n - 1, -1, -1, dtype=np.float32)
    return np.clip(-(remaining + (0.0 if success else fail_cost)) / scale, -1.0, 0.0)


def two_hot(v, centers):
    pos = (v + 1.0) * (BINS - 1)
    lo = np.clip(np.floor(pos).astype(int), 0, BINS - 1)
    hi = np.clip(lo + 1, 0, BINS - 1)
    w = pos - lo
    t = np.zeros((len(v), BINS), dtype=np.float32)
    t[np.arange(len(v)), lo] += 1 - w
    t[np.arange(len(v)), hi] += w
    return t


def fit(train, args, centers, device):
    xs = np.concatenate([e['x'] for e in train])
    mean, std = xs.mean(0), xs.std(0) + 1e-6
    X = torch.from_numpy((xs - mean) / std).to(device)
    Y = torch.from_numpy(two_hot(np.concatenate([e['v'] for e in train]), centers)).to(device)
    model = nn.Sequential(nn.Linear(X.shape[1], 512), nn.ReLU(), nn.Dropout(0.2),
                          nn.Linear(512, 256), nn.ReLU(), nn.Linear(256, BINS)).to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=1e-3, weight_decay=1e-4)
    for _ in range(args.epochs):
        model.train()
        perm = torch.randperm(len(X), device=device)
        for i in range(0, len(X), 256):
            idx = perm[i:i + 256]
            loss = -(Y[idx] * torch.log_softmax(model(X[idx]), -1)).sum(-1).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
    model.eval()

    @torch.no_grad()
    def predict(x):
        p = torch.softmax(model(torch.from_numpy((x - mean) / std).to(device)), -1).cpu().numpy()
        return p @ centers
    return predict


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('raw', type=Path, nargs='+', help='お手本とauto_rolloutの記録のフォルダ')
    ap.add_argument('--out', type=Path, required=True, help='特徴のキャッシュの置き場')
    ap.add_argument('--fps', type=int, default=15)
    ap.add_argument('--max-frames', type=int, default=450, help='試行の長さの上限(30秒×15fps)')
    ap.add_argument('--fail-cost', type=float, default=450, help='失敗で終わった時に足す罰(コマ数で)')
    ap.add_argument('--lookahead', type=int, default=15, help='有利さを見る先のコマ数')
    ap.add_argument('--positive-ratio', type=float, default=0.4, help='ポリシーの試行のコマのうちpositiveにする割合')
    ap.add_argument('--epochs', type=int, default=30)
    ap.add_argument('--folds', type=int, default=5, help='価値を予測する本を学習から外すための分け方の数')
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()
    torch.manual_seed(args.seed)
    rng = np.random.default_rng(args.seed)
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    cache = args.out / 'features'
    cache.mkdir(parents=True, exist_ok=True)
    scale = args.max_frames + args.fail_cost
    centers = np.linspace(-1.0, 0.0, BINS, dtype=np.float32)

    typestore = get_typestore(Stores.ROS2_JAZZY)
    encoder = Encoder(device)
    episodes = []
    for path in sorted(p for raw in args.raw for p in raw.glob('episode_*') if (p / 'episode.json').exists()):
        x = features(path, encoder, cache, args.fps, typestore)
        if x is None:
            print(f'{path}: 届いていないトピックがあるため飛ばす')
            continue
        kind, success = load_info(path)
        episodes.append({'path': path, 'x': x, 'kind': kind, 'success': success,
                         'v': targets(len(x), success, scale, args.fail_cost)})
    del encoder
    print(f'{len(episodes)}本 ' + ' '.join(f'{k}:{sum(e["kind"] == k for e in episodes)}'
                                         for k in ('demo', 'policy', 'intervention')))

    # 学習に使った本の価値は丸覚えになり、有利さがただの揺らぎになる。本ごとに分けたfoldの外のモデルで予測する。
    folds = np.array_split(rng.permutation(len(episodes)), args.folds)
    for f, held in enumerate(folds):
        held = set(held.tolist())
        predict = fit([e for i, e in enumerate(episodes) if i not in held], args, centers, device)
        errs = []
        for i in held:
            episodes[i]['value'] = predict(episodes[i]['x'])
            errs.append(np.abs(episodes[i]['value'] - episodes[i]['v']).mean())
        print(f'fold {f + 1}/{args.folds}: 外した{len(held)}本の平均誤差{np.mean(errs) * scale / args.fps:.2f}秒相当')

    for e in episodes:
        v = e['value']
        n, N = len(v), args.lookahead
        k = np.arange(n)
        ahead = np.minimum(k + N, n - 1)
        end = 0.0 if e['success'] else -args.fail_cost / scale
        nxt = np.where(k + N <= n - 1, v[ahead], end)
        e['adv'] = -(ahead - k) / scale + nxt - v
    policy_adv = np.concatenate([e['adv'] for e in episodes if e['kind'] == 'policy'] or [np.zeros(1)])
    threshold = float(np.quantile(policy_adv, 1 - args.positive_ratio))
    for e in episodes:
        positive = (e['adv'] > threshold) if e['kind'] == 'policy' else np.ones(len(e['adv']), dtype=bool)
        (e['path'] / 'advantage.json').write_text(json.dumps({
            'threshold': threshold, 'lookahead': args.lookahead,
            'positive': positive.tolist(), 'advantage': np.round(e['adv'], 5).tolist(),
            'value': np.round(e['value'], 5).tolist()}))
        e['positive_ratio'] = float(positive.mean())
    print(f'しきい値{threshold:+.5f}')
    for label, sel in (('ポリシーで成功', lambda e: e['kind'] == 'policy' and e['success']),
                       ('ポリシーで失敗', lambda e: e['kind'] == 'policy' and not e['success'])):
        chosen = [e for e in episodes if sel(e)]
        if chosen:
            print(f'{label}{len(chosen)}本: positiveの割合{np.mean([e["positive_ratio"] for e in chosen]):.2f}  '
                  f'始めの価値{np.mean([e["value"][0] for e in chosen]) * scale / args.fps:+.1f}秒相当')


if __name__ == '__main__':
    main()
