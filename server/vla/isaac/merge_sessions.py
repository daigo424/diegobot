"""何回かに分けて記録したHDF5のファイルを、渡した順に1つのデータセットへまとめ、エピソードの番号を付け直す。

Isaac Labのmerge_hdf5_datasets.pyと違い、エピソードが1つも無いファイルや、読めないファイル(何も書かないうちに
止められたもの)があっても、失敗せずに飛ばす。
    python server/vla/isaac/merge_sessions.py <out.hdf5> <run.hdf5>...
"""
import sys

import h5py


def main():
    out, runs = sys.argv[1], sys.argv[2:]
    count = total = 0
    have_full_args = False
    with h5py.File(out, 'w') as dst:
        data = dst.create_group('data')
        for path in runs:
            try:
                src = h5py.File(path, 'r')
            except OSError as error:
                print(f'skipped {path}: {error}')
                continue
            with src:
                # format_versionは、クォータニオンがxyzwの順だとIsaac Labに伝える。無いと、古いwxyzの順として読まれる。
                for key, value in src.attrs.items():
                    dst.attrs.setdefault(key, value)
                # env_argsにシミュレーションの設定が入るのは、エピソードを書き出したときだけなので、そのようなファイルの最初のものを使う。
                args_from_episodes = len(src['data']) > 0
                if 'env_args' in src['data'].attrs and ('env_args' not in data.attrs or (args_from_episodes and not have_full_args)):
                    data.attrs['env_args'] = src['data'].attrs['env_args']
                    have_full_args = args_from_episodes
                for name in sorted(src['data'], key=lambda n: int(n.split('_')[-1])):
                    src.copy(f'data/{name}', data, f'demo_{count}')
                    total += int(src['data'][name].attrs.get('num_samples', 0))
                    count += 1
        data.attrs['total'] = total
    print(f'{count} episodes from {len(runs)} runs -> {out}')


if __name__ == '__main__':
    main()
