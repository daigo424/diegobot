# server/vla/ VLAのデータ集め・学習・実行の手順

SO-101のアームで物をつかむポリシー(SmolVLA・ACT、LeRobot)を、実機の記録とシミュレーター(Isaac Lab)の記録から学習し、実機やシミュレーターで動かす。操作は全部リポジトリ直下の`make`で行う。記録・データセット・学習結果はgit管理外のフォルダに置かれ、置き場所はMakefileの各ターゲットのコメントに書いてある。

## 準備

- LeRobotを入れたPythonを`VLA_PYTHON`(Makefileの変数)に、Isaac Labを`ISAACLAB`と`ISAAC_BIN`(Isaac LabのPython環境の`bin`)に合わせる
- SO-101のリーダーアームを開発機にUSBで挿し、サーボの電源を入れる
- Tab補完: `~/.bashrc`に`source <このリポジトリ>/scripts/make-completion.bash`を足すと、`DATASET=`・`EPISODE=`・`SIM_DATASET=`・`POLICY=`の値をTabで補える(リポジトリ直下で使う)

## 名前の決め方

`DATASET`は記録のまとまりの名前で、同じ名前なら続きとして足し、違う名前なら別のデータセットになる。指示文`TASK`は学習に使う文で、記録に残り、変換の時にそのまま使われる。

## 実機で記録する

1. `make teleop`(リーダーアームで実機を動かす)
2. 別の端末で`make vla-collect-manual DATASET=<名前> TASK="Pick up the block" [OBJECT=<物の英語名>] [SCENE=<場面のメモ>]`
   - 記録を始める前に頭部を`HEAD_POSE`(パン,チルト[rad])へ動かす
   - `OBJECT`を渡すと、始める時に頭部カメラで物の位置・向き・大きさを測って残す(先に`make perception`を起動しておく)

| キー(文字の後にEnter) | 動き |
|---|---|
| Enter | 記録を始める／止めて保存する |
| `f` | 記録中なら止めて、失敗として別に保存する(学習には入らない) |
| `x` | 記録中なら捨てる、止めた後なら直前の1本を消す |
| `l` | 保存したエピソードの一覧 |
| `d <番号>` | そのエピソードを消す |
| `n <メモ>` | 次からの場面のメモ |
| `s <長さ> <幅> <高さ>` | 次からの物の寸法[cm](`s`だけで消す) |
| `q` | 終わる |

記録したものを見る:

- `make vla-list [DATASET=<名前>]`: データセットの一覧(名前を渡すとエピソードごとの日時・長さ・物・メモ)
- `make vla-video DATASET=<名前> [EPISODE=<番号>] [FAILED=1]`: 頭部|手首カメラの動画
- `make vla-images DATASET=<名前> [EPISODE=<番号>]`: 始める時の画像(物を測っていれば枠と切り出し)

LeRobotデータセットに変える: `make vla-convert DATASET=<名前>`

## シミュレーターで記録を増やす(Isaac Lab Mimic)

シミュレーターの中でリーダーアームを使って数本〜20本ほどつかみ、Mimicで積み木の置き場所・向きを変えた記録をたくさん作る。

1. `make vla-sim-collect-manual DATASET=<名前> TASK="Pick up the block" [SCENE=<メモ>]`
   - シミュレーターの画面を見ながらリーダーアームで操作する。積み木は1本ごとに置き直される
   - リーダーのサーボをUSBから直接読むので、`make teleop`もロボットもいらない。`make teleop`を動かしたままにすると同じUSBを取り合うので止めておく
   - キーは`make vla-collect-manual`と同じ(Enter・`f`・`x`・`l`・`d <番号>`・`n`・`q`。`s`は無い)。`save-camera <名前>`・`load-camera <名前>`・`list-camera`・`remove-camera <名前>`で画面の視点を保存・読み込み・一覧・削除できる(終わる時の視点は次の起動で戻る)。持ち上げていない状態でEnterで止めると、失敗として保存する。積み木が落ちてやり直しになった本は捨てる
   - 起動ごとに開始日時の名前のファイルへ保存し、終わるたびに、そのDATASETの成功の全部を1つのファイルにまとめ直す(各本に記録した日時が残る)
2. `make vla-sim-collect-mimic DATASET=<名前> [LIGHT=600] [NUM=50] [NUM_ENVS=4]`
   - 区切り(つかむ・持ち上げる)の注釈を付けてから、頭部・手首カメラの画像付きで成功をNUM本作る。床の模様と積み木の色は1本ごとに変わる
   - `LIGHT`は照明の明るさ。照明を変えたものも欲しければ、`LIGHT`を変えてもう一度動かす
   - Mimicを使わず、記録した本そのものを学習に使う(Mimicの効果と比べる)時は、代わりに`make vla-sim-render DATASET=<名前> [LIGHT=600]`で、記録の動きを再生して同じように画像を付ける
3. `make vla-sim-convert SIM_DATASET="<HDF5> [<HDF5>…]" DATASET=<出力の名前>`: 生成・画像付けしたHDF5をLeRobotデータセットに変える
4. 動画で見る: `make vla-sim-replay SIM_DATASET=<HDF5> [SIM_DEMOS="demo_0 demo_3"] [SIM_VIEW=0]`

## まとめる・学習する

- `make vla-merge DATASET=<出力の名前> DATASETS="<実機の名前> <シミュレーターの名前>"`: LeRobotデータセットを1つにまとめる
- `make vla-train DATASET=<LeRobotの名前> [POLICY_TYPE=smolvla|act] [STEPS=<数>] [JOB=<学習の名前>]`
  - 既定の学習の名前は`<POLICY_TYPE>_<DATASET>`。同じ名前の学習が既にあれば止まる
  - SmolVLAは`lerobot/smolvla_base`から20000ステップ、ACTは30000ステップ(どちらも画像の水増しあり)

## 動かす

- シミュレーターで数える: `make vla-sim-eval POLICY=<学習の名前>/checkpoints/last/pretrained_model [SIM_EVAL_ARGS="--random 20 --look random --save_video"]`
  - 既定は3×3の置き場所×積み木の向き2通りの18回
- 実機で動かす: `make run-policy POLICY=<…>/pretrained_model [TASK=...]`(Enterで始める／止める)

どちらも開発機で推論サーバー(`policy_server.py`)を立て、実機では`policy_runner`、シミュレーターでは`isaac/evaluate_policy.py`が同じやり方で画像と関節角を送る。

## 例: 実機の記録とMimicの記録を混ぜて学習する

```bash
make vla-sim-collect-manual DATASET=pick_block_sim TASK="Pick up the block"
make vla-sim-collect-mimic DATASET=pick_block_sim LIGHT=500
make vla-sim-collect-mimic DATASET=pick_block_sim LIGHT=750
make vla-sim-convert DATASET=pick_block_sim_mimic \
  SIM_DATASET="<pick_block_sim_light500.hdf5のパス> <pick_block_sim_light750.hdf5のパス>"
make vla-convert DATASET=pick_block_v2
make vla-merge DATASET=pick_block_v2_mimic DATASETS="pick_block_v2 pick_block_sim_mimic"
make vla-train DATASET=pick_block_v2_mimic
make vla-sim-eval POLICY=<smolvla_pick_block_v2_mimicのフォルダ>/checkpoints/last/pretrained_model
```

## 主なファイル

| ファイル | 内容 |
|---|---|
| `convert_episodes.py` | 実機の記録(rosbag)をLeRobotデータセットに変える |
| `list_episodes.py`・`episode_video.py` | 実機の記録の一覧・動画 |
| `policy_server.py` | 学習したポリシーの推論サーバー(TCP) |
| `isaac/diegobot_scene.py`・`pick_block_env.py` | シミュレーターの場面(車体・アーム・積み木・カメラ)と、つかむタスクの環境 |
| `isaac/record_teleop.py` | リーダーアームでシミュレーターの中で記録する |
| `isaac/pick_block_mimic.py`・`pick_block_mimic_env.py`・`diegobot_tasks.py` | Mimic用の環境(手先の姿勢と関節角の変換)とその登録 |
| `isaac/generate_planned.py` | 実機と同じ計画したつかみ方(真下向きのIK)で記録を作る |
| `isaac/hdf5_to_lerobot.py`・`copy_task.py` | シミュレーターの記録をLeRobotデータセットに変える |
| `isaac/render_demos.py`・`evaluate_policy.py` | シミュレーターでの再生・ポリシーの評価 |
