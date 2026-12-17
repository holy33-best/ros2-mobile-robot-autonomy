
"""
Generates offline evaluation graphs, map coverage visualisations, mission summaries and standalone HTML playback using recorded data.
"""

import argparse
import csv
import json
import numpy as np

from pathlib import Path


# Data Processing.

# Read recorded JSONL data.
def read_jsonl(path):
    if not path.exists():
        return []

    rows = []

    for line in path.read_text().splitlines():
        try:
            rows.append(json.loads(line))

        except json.JSONDecodeError:
            continue

    return rows

# Extract numerical values, replacing missing data with NaN.
def values(samples, key):
    return np.asarray(
        [np.nan if sample.get(key) is None else sample[key] for sample in samples],
        dtype=float
    )

# Map Visualisation.

def draw_map(ax, grid, extent, samples, heat=False):
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Rectangle

    ax.clear()

    sample = samples[-1]

    # Draw the original occupancy map.
    # 0 = Unknown, 1 = Free space, 2 = Occupied.
    base = np.where(grid < 0, 0, np.where(grid == 0, 1, 2))

    ax.imshow(
        base,
        origin='lower',
        extent=extent,
        cmap=ListedColormap(['#a0a0a0', '#eeeeee', '#303030']),
        vmin=0,
        vmax=2,
        interpolation='nearest'
    )

    # Calculate the physical dimensions of each occupancy cell.
    dx = (extent[1] - extent[0]) / grid.shape[1]
    dy = (extent[3] - extent[2]) / grid.shape[0]

    # Convert grid coordinates into map coordinates.
    def xy(cells):
        coordinates = np.asarray(cells).reshape(-1, 2)

        x = extent[0] + (coordinates[:, 1] + 0.5) * dx
        y = extent[2] + (coordinates[:, 0] + 0.5) * dy

        return x, y

    # Exploration coverage data.
    free = set()
    observed = set()
    counts = {}

    # Draw exploration zone boundaries and collect free cells.
    for zone in sample['geometry']:
        free.update(map(tuple, zone['free']))

        x0, x1, y0, y1 = zone['bounds']

        ax.add_patch(
            Rectangle(
                (x0, y0),
                x1 - x0,
                y1 - y0,
                fill=False,
                ls='--',
                lw=0.8,
                edgecolor='gray'
            )
        )

        ax.text(x0, y1, f"Z{zone['id']}", fontsize=8, va='top')


    # Collect observed cells and observation frequencies.
    for zone in sample['zones']:
        observed.update(map(tuple, zone['observed']))

        for row, col, count in zone['counts']:
            counts[(row, col)] = counts.get((row, col), 0) + count

    # Draw unobserved sampled cells.
    if free:
        x, y = xy(sorted(free - observed))

        ax.scatter(x, y, s=8, c='#aaaaaa', marker='s', label='Unobserved samples')

    # Draw observed sampled cells.
    if observed:
        cells = sorted(observed)
        x, y = xy(cells)

        # Observation frequency heatmap.
        if heat:
            points = ax.scatter(
                x, y,
                s=20,
                c=[counts.get(cell, 1) for cell in cells],
                cmap='plasma',
                vmin=0,
                vmax=max(1, max(counts.values(), default=1)),
                marker='s',
                label='Observation frequency'
            )

            ax.figure.colorbar(points, ax=ax, label='Recorded scan observations')

        # Standard exploration coverage.
        else:
            ax.scatter(x, y, s=18, c='#37a65b', marker='s', label='Observed samples')


    # Draw the robot's estimated trajectory.
    poses = np.asarray([
        sample['pose'] for sample in samples
        if sample.get('pose') is not None
    ])

    if len(poses):
        ax.plot(poses[:, 0], poses[:, 1], color='#2463a8', lw=1, label='Estimated trajectory')

        # Current robot position and orientation.
        x, y, yaw = poses[-1]

        ax.quiver(
            x, y,
            np.cos(yaw),
            np.sin(yaw),
            angles='xy',
            scale_units='xy',
            scale=3,
            color='#2463a8'
        )


    # Draw the active exploration viewpoint.
    if sample.get('viewpoint') is not None:
        x, y, _ = sample['viewpoint']

        ax.scatter(x, y, marker='x', c='orange', s=50, label='Goal')

    # Treasure status colours.
    colors = {
        'detected': 'gold',
        'approaching': 'dodgerblue',
        'completed': 'green',
        'unreachable': 'red'
    }

    # Draw detected treasure locations and statuses.
    for treasure in sample['treasures']:
        ax.scatter(
            treasure['x'],
            treasure['y'],
            c=colors.get(treasure['status'], 'gray'),
            edgecolors='black',
            s=45,
            zorder=5
        )
        ax.annotate(
            f"T{treasure['id']}",
            (treasure['x'], treasure['y']),
            xytext=(4, 4),
            textcoords='offset points',
            fontsize=8
        )

    # Calculate the overall sampled coverage.
    coverage = 100 * len(observed) / max(1, len(free))

    ax.set(
        xlim=extent[:2],
        ylim=extent[2:],
        xlabel='Map X (m)',
        ylabel='Map Y (m)',
        title=f"Estimated coverage: {coverage:.1f}% | {sample['t']:.1f} s"
    )

    ax.set_aspect('equal')


# Live Evaluation Dashboard.

def draw_dashboard(axes, grid, extent, samples):

    map_ax, treasure_ax, coverage_ax, velocity_ax = axes.flat

    t = values(samples, 't')

    # Graph 1: Exploration map and robot trajectory.
    draw_map(map_ax, grid, extent, samples)

    # Reset the remaining graphs.
    for ax in (treasure_ax, coverage_ax, velocity_ax):
        ax.clear()
        ax.grid(alpha=0.25)
        ax.set_xlabel('Mission time (s)')

    # Graph 2: Treasure detection and collection.
    detected = [len(sample['treasures']) for sample in samples]

    completed = [
        sum(treasure['status'] == 'completed' for treasure in sample['treasures'])
        for sample in samples
    ]

    treasure_ax.step(t, detected, where='post', label='Detected')
    treasure_ax.step(t, completed, where='post', label='Completed')

    treasure_ax.set_ylabel('Treasures')
    treasure_ax.legend()

    # Graph 3: Exploration coverage per zone.
    for zone in samples[-1]['coverage']:
        coverage = [
            sample['coverage'].get(zone, np.nan)
            for sample in samples
        ]

        coverage_ax.plot(t, coverage, label=f'Z{zone}')

    coverage_ax.set_ylabel('Estimated coverage (%)')
    coverage_ax.set_ylim(0, 100)
    coverage_ax.legend(ncol=3, fontsize=7)


    # Graph 4: Commanded robot velocities.
    velocity_ax.plot(t, values(samples, 'linear'), label='Linear (m/s)')
    velocity_ax.plot(t, values(samples, 'angular'), label='Angular (rad/s)')

    velocity_ax.legend()
    velocity_ax.set_title(samples[-1]['state'])


# Offline Evaluation.

def generate(folder, animate=True):

    # Use a non-interactive backend for offline graph generation.
    import matplotlib

    matplotlib.use('Agg')

    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    # Load recorded evaluation data.
    folder = Path(folder)

    samples = read_jsonl(folder / 'telemetry.jsonl')
    events = read_jsonl(folder / 'events.jsonl')

    if not samples:
        print('No mission telemetry recorded; retaining raw files.')
        return

    # Create output directories.
    graphs = folder / 'graphs'
    playback = folder / 'playback'

    graphs.mkdir(exist_ok=True)
    playback.mkdir(exist_ok=True)

    # Mission time and final telemetry snapshot.
    t = values(samples, 't')
    final_sample = samples[-1]

    # Save and close an individual figure.
    def save(fig, name):
        fig.tight_layout()
        fig.savefig(graphs / (name + '.png'), dpi=200)
        plt.close(fig)

    # Generate a standard line graph.
    def lines(name, ylabel, series):
        fig, ax = plt.subplots(figsize=(9, 4))

        for label, y in series:
            ax.plot(t, y, label=label)

        ax.set(xlabel='Mission time (s)', ylabel=ylabel)
        ax.grid(alpha=0.3)
        ax.legend()

        save(fig, name)

    # Treasure detection and collection statistics.
    detected = [len(sample['treasures']) for sample in samples]

    completed = [
        sum(treasure['status'] == 'completed' for treasure in sample['treasures'])
        for sample in samples
    ]

    # Static Graphs.

    # Graph 1: Treasure collection over time.
    lines(
        'treasure_collection',
        'Treasures',
        [('Detected', detected), ('Completed', completed)]
    )

    # Graph 2: Exploration coverage per zone.
    zone_coverage = [
        (
            f'Z{zone}',
            [sample['coverage'].get(zone, np.nan) for sample in samples]
        )
        for zone in final_sample['coverage']
    ]

    lines('zone_coverage', 'Estimated coverage (%)', zone_coverage)

    # Graph 3: Commanded robot velocities.
    lines(
        'velocity',
        'Commanded velocity',
        [
            ('Linear (m/s)', values(samples, 'linear')),
            ('Angular (rad/s)', values(samples, 'angular'))
        ]
    )

    # Graph 4: Minimum LiDAR range.
    lines(
        'obstacle_clearance',
        'Minimum valid LiDAR range (m)',
        [('Range', values(samples, 'clearance'))]
    )

    # Graph 5: Total distance travelled.
    lines(
        'distance',
        'Odometry path length (m)',
        [('Distance', values(samples, 'distance'))]
    )

    # Graph 6: TF2 timestamp discrepancies.
    lines(
        'tf2_performance',
        'Image minus transform timestamp (s)',
        [('Last observed offset', values(samples, 'tf_delay'))]
    )

    # Graph 7: Time spent in each behavioural state.
    durations = {}

    for previous, current in zip(samples, samples[1:]):
        state = previous['state']
        duration = max(0, current['t'] - previous['t'])

        durations[state] = durations.get(state, 0) + duration

    fig, ax = plt.subplots(figsize=(9, 4))

    ax.bar(list(durations), list(durations.values()))
    ax.set_ylabel('Estimated duration (s)')
    ax.tick_params(axis='x', rotation=25)

    save(fig, 'state_duration')

    # Graph 8: Treasure approach accuracy.
    approaches = [
        event for event in events
        if event['kind'] == 'approach_distance'
    ]

    if approaches:
        fig, ax = plt.subplots(figsize=(8, 4))

        distances = [event['distance'] for event in approaches]

        ax.bar(range(len(approaches)), distances)
        ax.axhline(0.5, ls='--', label='Target')
        ax.set(xlabel='Verification attempt', ylabel='Estimated distance (m)')
        ax.legend()

        save(fig, 'approach_accuracy')

    # Map-Based Graphs and Playback.

    if (folder / 'map_data.npz').exists():

        # Load the recorded occupancy map.
        with np.load(folder / 'map_data.npz') as data:
            grid = data['grid']
            extent = data['extent']

        # Graph 9 and 10: Final coverage map and observation heatmap.
        for heat, name in [(False, 'final_coverage'), (True, 'coverage_heatmap')]:
            fig, ax = plt.subplots(figsize=(8, 7))

            draw_map(ax, grid, extent, samples, heat)

            save(fig, name)

        # Graph 11: Final evaluation dashboard.
        fig, axes = plt.subplots(2, 2, figsize=(12, 8))

        draw_dashboard(axes, grid, extent, samples)

        save(fig, 'dashboard')

        # Generate standalone HTML mission playback.
        if animate:

            # Sample uniformly across mission time, including the final snapshot.
            # Limit playback to 120 frames to reduce the output file size.
            times = np.linspace(t[0], t[-1], min(120, max(2, len(samples))))

            indices = np.searchsorted(t, times, side='right') - 1
            indices = np.clip(indices, 0, len(samples) - 1)

            fig, axes = plt.subplots(2, 2, figsize=(10, 7), dpi=80)
            fig.tight_layout()


            # Update the dashboard for each animation frame.
            def update(i):
                draw_dashboard(axes, grid, extent, samples[:i + 1])


            # Maximum embedded animation size in MB.
            plt.rcParams['animation.embed_limit'] = 64

            animation = FuncAnimation(
                fig,
                update,
                frames=indices.tolist(),
                interval=250,
                repeat=False,
                cache_frame_data=False
            )

            (playback / 'mission.html').write_text(
                animation.to_jshtml(embed_frames=True),
                encoding='utf-8'
            )

            plt.close(fig)

    # Export Numerical Evaluation Data.

    # Save telemetry as a CSV file.
    with (folder / 'telemetry.csv').open('w', newline='') as file:

        fields = [
            't',
            'state',
            'detected',
            'completed',
            'distance',
            'linear',
            'angular',
            'clearance',
            'tf_delay'
        ]

        fields += [f'zone_{zone}' for zone in final_sample['coverage']]

        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()

        for i, sample in enumerate(samples):
            row = {key: sample.get(key) for key in fields}

            row.update(detected=detected[i], completed=completed[i])
            row.update({f'zone_{zone}': progress for zone, progress in sample['coverage'].items()})

            writer.writerow(row)

    # Save individual mission events as a CSV file.
    with (folder / 'events.csv').open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['t', 'kind', 'details_json'])

        for event in events:
            details = {
                key: value for key, value in event.items()
                if key not in ('t', 'kind')
            }

            writer.writerow([event['t'], event['kind'], json.dumps(details)])

    # Mission Summary.

    # Calculate final sampled coverage.
    free = {
        tuple(cell)
        for zone in final_sample['geometry']
        for cell in zone['free']
    }

    observed = {
        tuple(cell)
        for zone in final_sample['zones']
        for cell in zone['observed']
    }

    overall_coverage = 100 * len(observed) / max(1, len(free))

    # Identify the first sample containing a completed treasure.
    first_completed = next(
        (sample['t'] for sample, count in zip(samples, completed) if count > 0),
        None
    )

    # Retrieve the mission termination reason.
    termination_file = folder / 'termination.txt'

    termination = (
        termination_file.read_text().strip()
        if termination_file.exists()
        else 'unknown'
    )

    # Compile the final evaluation summary.
    summary = {
        # Mission performance.
        'elapsed': final_sample['t'],
        'finished': final_sample['finished'],
        'termination': termination,

        # Treasure collection.
        'first_completion_sample_s': first_completed,
        'detected': detected[-1],
        'completed': completed[-1],

        # Exploration performance.
        'distance': final_sample['distance'],
        'coverage': final_sample['coverage'],
        'overall_sampled_coverage': overall_coverage,
        'state_durations': durations,

        # Vision and approach performance.
        'vision': final_sample['vision'],
        'approaches': approaches
    }

    (folder / 'summary.json').write_text(json.dumps(summary, indent=2))

# Standalone Offline Evaluation.

def main():

    # Graphing arguments.
    parser = argparse.ArgumentParser()

    parser.add_argument('folder', type=Path)
    parser.add_argument('--no-animation', action='store_true')

    args = parser.parse_args()


    # Generate evaluation results from an existing recording.
    generate(args.folder, not args.no_animation)


if __name__ == '__main__':
    main()
