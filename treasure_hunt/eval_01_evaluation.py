
"""
Evaluation Runner

Runs the treasure hunt controller alongside live monitoring and optional rosbag2 recording. 
Finalises and saves evaluation data upon mission termination.
"""

import argparse
import os
import signal
import subprocess
import threading
import time

from datetime import datetime
from pathlib import Path


# Stop a running process safely.
def stop(p, timeout=8):
    if p is None or p.poll() is not None:
        return

    os.killpg(p.pid, signal.SIGINT)

    try:
        p.wait(timeout=timeout)

    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGTERM)

        try:
            p.wait(timeout=3)

        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()


def main():

    # Evaluation arguments.
    parser = argparse.ArgumentParser()

    parser.add_argument('--output', type=Path, default=Path('/home/ros2_ws/src/treasure_hunt/evaluation'))
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--bag', action='store_true')
    parser.add_argument('--no-animation', action='store_true')

    args = parser.parse_args()


    # Create a timestamped evaluation directory.
    folder = args.output / datetime.now().strftime('%Y-%m-%d_%H-%M-%S_%f')
    folder.mkdir(parents=True)

    print(f'Evaluation: {folder}', flush=True)


    # Process configuration.
    env = dict(os.environ, PYTHONUNBUFFERED='1', RCUTILS_COLORIZED_OUTPUT='0')

    children = []
    controller = None

    reason = 'interrupted'


    # Runtime logging and process management.
    with (folder / 'runtime.log').open('w', buffering=1) as log:

        # Launch a process and capture its terminal output.
        def launch(command):

            p = subprocess.Popen(
                command,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
                env=env
            )

            # Write terminal output to the runtime log.
            def pump():
                for line in p.stdout:
                    log.write(line)
                    print(line, end='', flush=True)

            t = threading.Thread(target=pump, daemon=True)
            t.start()

            children.append((p, t))

            return p


        # Start evaluation processes.
        try:

            # Live monitoring.
            monitor = launch(
                ['ros2', 'run', 'treasure_hunt', 'monitoring', str(folder)]
                + (['--headless'] if args.headless else [])
            )
            # Optional rosbag2 recording.
            if args.bag:
                topics = [
                    '/map',
                    '/clock',
                    '/odom',
                    '/cmd_vel',
                    '/scan',
                    '/tf',
                    '/tf_static',
                    '/treasure_markers',
                    '/treasure_hunt/telemetry',
                    '/treasure_hunt/events',
                    '/rosout'
                ]

                launch(['ros2', 'bag', 'record', '-o', str(folder / 'rosbag')] + topics)


            # Allow monitoring to initialise.
            time.sleep(2)

            if monitor.poll() is not None:
                raise RuntimeError('Monitor exited during startup')

            # Start the treasure hunt controller.
            controller = launch(['ros2', 'run', 'treasure_hunt', 'treasure_hunt'])

            # Monitor the mission until completion or process termination.
            while controller.poll() is None and monitor.poll() is None:

                if (folder / 'mission_finished').exists():
                    reason = 'finished'
                    break

                time.sleep(0.2)
                
            else:
                reason = 'process_exit'

        # Manual termination through Ctrl+C.
        except KeyboardInterrupt:
            reason = 'interrupted'

        # Stop all processes and finalise recordings.
        finally:

            stop(controller)
            time.sleep(0.5)

            for p, t in reversed(children):
                stop(p)
                t.join(timeout=2)

            (folder / 'termination.txt').write_text(reason + '\n')

    # Generate offline graphs and playable visualisations.
    from .eval_04_graphing import generate

    generate(folder, animate=not args.no_animation)

    print(f'Results: {folder}')


if __name__ == '__main__':
    main()
