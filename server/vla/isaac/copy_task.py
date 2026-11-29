"""Copy the instruction kept on recorded episodes onto a dataset Mimic generated from them (its episodes lose it).

    python server/vla/isaac/copy_task.py <recorded.hdf5> <generated.hdf5>
"""
import sys

import h5py


def main():
    source, target = sys.argv[1:3]
    with h5py.File(source, 'r') as f:
        tasks = {str(g.attrs['task']) for g in f['data'].values() if 'task' in g.attrs}
    if len(tasks) != 1:
        sys.exit(f'{source}: expected one instruction on its episodes, found {sorted(tasks)}')
    with h5py.File(target, 'a') as f:
        f['data'].attrs['task'] = tasks.pop()


if __name__ == '__main__':
    main()
