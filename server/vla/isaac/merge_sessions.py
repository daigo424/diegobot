"""Merge the HDF5 files of several recording runs into one dataset, in the given order, numbering the episodes again.

Unlike Isaac Lab's merge_hdf5_datasets.py, runs that saved no episode, and files that cannot be read (a run killed
before writing anything), are skipped instead of breaking the merge.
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
                # format_version tells Isaac Lab the quaternions are xyzw; without it they are read as legacy wxyz.
                for key, value in src.attrs.items():
                    dst.attrs.setdefault(key, value)
                # A run's env_args gain the simulation settings only when it exports an episode: take the first such run's.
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
