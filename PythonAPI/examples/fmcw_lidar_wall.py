#!/usr/bin/env python3

# Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
# de Barcelona (UAB).
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.

"""Verify per-point Doppler from a vehicle approaching a stationary wall.

Run against a dedicated CARLA server built with sensor.lidar.fmcw. The example
owns the synchronous tick, advances the vehicle kinematically at 10 m/s and
compares two co-located sensors on the same frame. Only returns from the
spawned cube's front face enter the comparison. Speeds are in m/s.
"""

import argparse
from contextlib import ExitStack
from queue import Empty, Queue
from threading import Event
import time
import weakref

import carla
import numpy as np


DT = 0.05
SPEED = 10.0
TOLERANCE = 0.1
POINT = np.dtype([
    ('azimuth', '<f4'), ('elevation', '<f4'), ('range', '<f4'),
    ('intensity', '<f4'), ('velocity', '<f4'), ('cos_inc_angle', '<f4'),
    ('object_idx', '<u4'), ('object_tag', '<u4'), ('point_idx', '<u4'),
    ('beam_idx', 'u1'), ('valid', 'u1'), ('dynamic', 'u1'),
])


def make_scene(world, stack):
    """Place a kinematic vehicle and an 8 m stationary cube above the map."""
    library = world.get_blueprint_library()
    spawns = world.get_map().get_spawn_points()
    origin = spawns[0].location if spawns else carla.Location()
    origin.z += 120
    ego = world.spawn_actor(library.find('vehicle.tesla.model3'), carla.Transform(origin))
    stack.callback(ego.destroy)
    ego.set_simulate_physics(False)

    mount = carla.Transform(carla.Location(x=2.5, z=1.8))
    wall_bp = library.find('static.prop.mesh')
    wall_bp.set_attribute('mesh_path', '/Engine/BasicShapes/Cube.Cube')
    wall_bp.set_attribute('scale', '8')
    wall_pose = carla.Transform(origin + carla.Location(x=28.5, z=1.8))
    wall = world.spawn_actor(wall_bp, wall_pose)
    stack.callback(wall.destroy)
    return origin, ego, mount, wall, wall_pose.location.x - wall.bounding_box.extent.x


def next_frame(queue, frame):
    deadline = time.monotonic() + 15.0
    while True:
        try:
            data = queue.get(timeout=max(0, deadline - time.monotonic()))
        except Empty as exc:
            raise RuntimeError(f'Timed out waiting for sensor frame {frame}') from exc
        if data.frame == frame:
            return data
        if data.frame > frame:
            raise RuntimeError(f'Missed frame {frame}; sensor delivered {data.frame}')


def listen(sensor, stack):
    queue = Queue()
    callback = queue.put
    released = Event()
    weakref.finalize(callback, released.set)
    sensor.listen(callback)

    def stop():
        # Streaming workers release their Python callback asynchronously after stop().
        sensor.stop()
        if not released.wait(10):
            raise RuntimeError('Sensor callback did not close')

    stack.callback(stop)
    return queue


def check_wall(packet, wall_id, sensor_speed, wall_distance, compensate):
    points = np.frombuffer(packet.raw_data, dtype=POINT)
    if len(points) != len(packet):
        raise RuntimeError('FMCW packet length disagrees with its 39-byte point layout')
    slots = np.flatnonzero((points['valid'] != 0) & (points['object_idx'] == wall_id)
                           & (np.abs(points['azimuth']) < 2) & (np.abs(points['elevation']) < 2))
    if not slots.size:
        raise RuntimeError(f'Frame {packet.frame} has no near-axis valid hits on wall {wall_id}')
    hits = points[slots]
    if packet[int(slots[0])].velocity != hits['velocity'][0]:
        raise RuntimeError('Python detection.velocity disagrees with raw_data')
    if np.any(hits['dynamic']):
        raise RuntimeError(f'Frame {packet.frame} marked a return from the static wall as dynamic')
    forward = np.cos(np.deg2rad(hits['azimuth'])) * np.cos(np.deg2rad(hits['elevation']))
    # The wall's front face stays at its original world x as the sensor advances.
    face_error = np.max(np.abs(hits['range'] * forward - wall_distance))
    if not np.isfinite(face_error) or face_error > 0.05:
        raise RuntimeError(f'Frame {packet.frame} missed the fixed wall face by {face_error:.3f} m')
    expected = np.zeros_like(forward) if compensate else -sensor_speed * forward
    measured = hits['velocity']
    error = np.max(np.abs(measured - expected))
    mode = 'compensated' if compensate else 'relative'
    print(f'frame={packet.frame} {mode:11s} wall_hits={len(hits):4d} '
          f'ego={sensor_speed:+.3f} measured_median={np.median(measured):+.6f} '
          f'expected_median={np.median(expected):+.6f} max_abs_error={error:.6f}')
    if not np.isfinite(error) or error > TOLERANCE:
        raise RuntimeError(f'{mode} wall velocity error exceeds {TOLERANCE} m/s')
    return hits['point_idx'], hits['beam_idx']


def run(client):
    world = client.get_world()
    library = world.get_blueprint_library()
    if not library.filter('sensor.lidar.fmcw') or not hasattr(carla, 'FMCWLidarMeasurement'):
        raise RuntimeError('Use a server and Python wheel built with sensor.lidar.fmcw')

    with ExitStack() as stack:
        original = world.get_settings()
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = DT
        stack.callback(world.apply_settings, original)
        world.apply_settings(settings)
        origin, ego, mount, wall, wall_face_x = make_scene(world, stack)
        print(f'server={client.get_server_version()} client={client.get_client_version()} '
              f'map={world.get_map().name} ego_id={ego.id} wall_id={wall.id} '
              f'dt={DT} s, speeds and errors in m/s')
        queues = []
        for compensate in (False, True):
            bp = library.find('sensor.lidar.fmcw')
            for name, value in [('range', '50'), ('noise_stddev', '0'),
                                ('dropoff_general_rate', '0'), ('dropoff_zero_intensity', '0'),
                                ('motion_compensate', str(compensate).lower())]:
                bp.set_attribute(name, value)
            sensor = world.spawn_actor(bp, mount, attach_to=ego)
            stack.callback(sensor.destroy)
            queues.append(listen(sensor, stack))

        frame = world.tick()
        for queue in queues:
            next_frame(queue, frame)
        snapshot = world.get_snapshot()
        prev = snapshot.find(ego.id).get_transform().location
        for step in range(1, 6):
            position = origin + carla.Location(x=step * SPEED * DT)
            ego.set_transform(carla.Transform(position))
            frame = world.tick()
            snapshot = world.get_snapshot()
            current = snapshot.find(ego.id).get_transform().location
            wall_distance = wall_face_x - (current.x + mount.location.x)
            speed = (current.x - prev.x) / snapshot.timestamp.delta_seconds
            prev = current
            if snapshot.frame != frame or abs(speed - SPEED) > TOLERANCE:
                raise RuntimeError(f'Unexpected ego motion in frame {frame}: {speed:.3f} m/s')
            relative, compensated = [next_frame(queue, frame) for queue in queues]
            relative_ids = check_wall(relative, wall.id, speed, wall_distance, False)
            compensated_ids = check_wall(compensated, wall.id, speed, wall_distance, True)
            if not np.array_equal(relative_ids, compensated_ids):
                raise RuntimeError(f'The two sensors hit different wall samples in frame {frame}')
        print('PASS: both velocity modes agree with their expected values for all five frames.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=2000)
    args = parser.parse_args()
    client = carla.Client(args.host, args.port)
    # An uncooked UE editor may build the vehicle mesh on its first spawn.
    client.set_timeout(120.0)
    run(client)


if __name__ == '__main__':
    main()
