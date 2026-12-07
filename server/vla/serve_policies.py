"""推論サーバーをポリシーごとに別のポートで起動し、つながるのを待ってから実機の側のコマンドを動かす。

コマンドが終わるとサーバーを止める。--watchのフォルダの下にrestart_wrist_cameraのファイルが置かれたら、
--restart-cameraのコマンドで手首カメラを起動し直してファイルを消す(auto_eval・auto_rolloutがカメラの途切れを頼む印)。

例: serve_policies.py data/vla/train/a/checkpoints/last/pretrained_model b/... --first-port 5560 -- make ...
"""
import argparse
import os
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path


def wait_port(port, timeout):
    end = time.time() + timeout
    while time.time() < end:
        with socket.socket() as s:
            if s.connect_ex(('127.0.0.1', port)) == 0:
                return True
        time.sleep(1.0)
    return False


def watch(folder, restart, stop):
    while not stop.wait(2.0):
        for request in Path(folder).rglob('restart_wrist_camera'):
            print(f'[serve_policies] 手首カメラを起動し直す {time.strftime("%H:%M:%S")}', flush=True)
            subprocess.run(restart, shell=True)
            time.sleep(5.0)
            request.unlink(missing_ok=True)


def main():
    argv = sys.argv[1:]
    if '--' not in argv:
        sys.exit('使い方: serve_policies.py <チェックポイント…> [オプション] -- <実機の側のコマンド…>')
    split = argv.index('--')
    ap = argparse.ArgumentParser()
    ap.add_argument('checkpoints', nargs='+')
    ap.add_argument('--first-port', type=int, default=5555)
    ap.add_argument('--policy-args', default='', help='policy_server.pyに足す引数(全部のサーバーに同じものを渡す)')
    ap.add_argument('--watch', help='restart_wrist_cameraを探すフォルダ')
    ap.add_argument('--restart-camera', help='手首カメラを起動し直すシェルのコマンド')
    args = ap.parse_args(argv[:split])
    command = argv[split + 1:]

    server = Path(__file__).with_name('policy_server.py')
    procs = []
    stop = threading.Event()
    try:
        for i, checkpoint in enumerate(args.checkpoints):
            if not Path(checkpoint).is_dir():
                sys.exit(f'{checkpoint} が無い')
            port = args.first_port + i
            procs.append(subprocess.Popen([sys.executable, str(server), checkpoint, '--port', str(port),
                                           *args.policy_args.split()]))
            if not wait_port(port, 180.0):
                sys.exit(f'推論サーバー(ポート{port})が起動しない')
            print(f'[serve_policies] {port}: {checkpoint}', flush=True)
        if args.watch and args.restart_camera:
            os.makedirs(args.watch, exist_ok=True)
            threading.Thread(target=watch, args=(args.watch, args.restart_camera, stop), daemon=True).start()
        sys.exit(subprocess.run(command).returncode)
    finally:
        stop.set()
        for p in procs:
            p.terminate()
        for p in procs:
            try:
                p.wait(10.0)
            except subprocess.TimeoutExpired:
                p.kill()


if __name__ == '__main__':
    main()
