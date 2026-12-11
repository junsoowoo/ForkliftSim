import { readFile, writeFile } from 'node:fs/promises';
import { createReadStream } from 'node:fs';
import { join, resolve } from 'node:path';
import { createInterface } from 'node:readline';

const [runDirectory, vehicleCount = '3'] = process.argv.slice(2);
if (!runDirectory || !['3', '6'].includes(vehicleCount)) {
    throw new Error('Usage: node Scripts/Analyze-InboundBaseline.mjs <throughput run directory> [3|6]');
}

const folder = resolve(runDirectory, vehicleCount);
const readJson = async path => JSON.parse(await readFile(path, 'utf8'));
const [manifest, parkingLayout, result] = await Promise.all([
    readJson(resolve(runDirectory, 'workload.json')),
    readJson(resolve(runDirectory, 'parking-layout.json')),
    readJson(join(folder, 'result.json')),
]);

let first, last;
const phaseTimes = {};
const observedJobs = new Map();
const palletTimes = new Map(manifest.map(pallet => [pallet.load, {}]));
const departure = new Map();
const traffic = new Map();
const overlap = {
    parking: { peak: 0, at_least_two_s: 0, at_least_three_s: 0 },
    dock_jobs: { peak: 0, at_least_two_s: 0, at_least_three_s: 0 },
    truck_withdrawal: { peak: 0, at_least_two_s: 0, at_least_three_s: 0 },
};
const waveOverlap = new Map([...new Set(manifest.map(pallet => pallet.wave))].map(wave => [wave, {
    dock_jobs: { peak: 0, at_least_two_s: 0, at_least_three_s: 0 },
    truck_withdrawal: { peak: 0, at_least_two_s: 0, at_least_three_s: 0 },
}]));
let unobservedS = 0;

const handlingStates = new Set(['pickup', 'dropoff']);
const departurePhase = 'positioning_from_parking';
const phaseOf = vehicle => handlingStates.has(vehicle.job.state) && vehicle.handling && vehicle.handling !== 'idle'
    ? vehicle.handling : vehicle.job.state;

function countOverlap(window, count, duration) {
    window.peak = Math.max(window.peak, count);
    if (count >= 2) window.at_least_two_s += duration;
    if (count >= 3) window.at_least_three_s += duration;
}

function observe(frame, gap) {
    const now = frame.sim_s;
    if (gap < 0 || frame.run_id !== result.run_id || !Array.isArray(frame.loads)) {
        throw new Error('Expected a monotonic timeline for the current throughput result');
    }
    const duration = gap <= .75 ? gap : 0;
    unobservedS += gap - duration;
    phaseTimes[frame.inbound_phase] ??= now;
    const currentTasks = new Map(frame.tasks.map(task => [task.job_id, task]));
    const moving = { parking: 0, dock_jobs: 0, truck_withdrawal: 0 };
    const movingByWave = new Map();
    for (const vehicle of frame.vehicles) {
        const job = vehicle.job;
        const pose = vehicle.localization;
        if (!departure.has(vehicle.id)) departure.set(vehicle.id, {});
        const parking = departure.get(vehicle.id);
        if (frame.inbound_phase === 'waiting_for_truck' && Number.isFinite(pose?.x_m) && Number.isFinite(pose?.y_m)) {
            parking.initial_pose_m ??= [pose.x_m, pose.y_m];
        }
        if (job.kind === 'dock_position') {
            parking.route_released_s ??= now - (job.elapsed_s ?? 0);
            if (vehicle.moving && job.engaged) {
                parking.first_measured_motion_s ??= now;
                ++moving.parking;
            }
            if (job.state === 'complete') parking.dock_arrival_s ??= now;
        }
        if (!job.id) continue;
        if (!observedJobs.has(job.id)) {
            observedJobs.set(job.id, { vehicle_id: vehicle.id, first_seen_s: now, phases_s: {}, first_phase_s: {}, reason_s: {} });
        }
        const observation = observedJobs.get(job.id);
        const task = currentTasks.get(job.id);
        const work = manifest.find(pallet => pallet.load === task?.load_id);
        const leg = job.kind === 'dock_position' ? 'parking'
            : work && task.destination === work.staging_slot ? 'truck_to_staging'
            : work && task.destination === work.storage_slot ? 'staging_to_rack' : 'other';
        const phase = phaseOf(vehicle);
        observation.first_phase_s[phase] ??= now;
        if (job.engaged) observation.phases_s[phase] = (observation.phases_s[phase] ?? 0) + duration;
        if (leg === 'truck_to_staging') {
            parking.first_dock_job_s ??= now;
            if (vehicle.moving && job.engaged) {
                ++moving.dock_jobs;
                if (!movingByWave.has(work.wave)) movingByWave.set(work.wave, { dock_jobs: 0, truck_withdrawal: 0 });
                const wave = movingByWave.get(work.wave);
                ++wave.dock_jobs;
                if (job.state === 'pickup' && vehicle.handling === 'pick_withdraw') {
                    ++moving.truck_withdrawal;
                    ++wave.truck_withdrawal;
                    observation.first_measured_withdrawal_s ??= now;
                    observation.last_measured_withdrawal_s = now;
                }
            }
        } else if (leg === 'staging_to_rack' && job.state === 'pickup') {
            palletTimes.get(task.load_id).rack_pickup_started_s ??= now;
        }
        const blocker = frame.waits.find(wait => wait.vehicle_id === vehicle.id)?.blocked_by;
        if (job.traffic_waiting || job.reason?.startsWith('traffic_wait') || blocker) {
            const key = JSON.stringify([leg, phase, blocker || job.reason || 'reservation']);
            traffic.set(key, (traffic.get(key) ?? 0) + duration);
        }
        const reason = vehicle.handling_reason || job.reason;
        if (job.engaged && reason) observation.reason_s[reason] = (observation.reason_s[reason] ?? 0) + duration;
    }
    for (const pallet of manifest) {
        const load = frame.loads.find(record => record.id === pallet.load);
        const times = palletTimes.get(pallet.load);
        if (load?.slot === pallet.staging_slot) times.first_staged_s ??= now;
        if (load?.slot === pallet.storage_slot) times.first_rack_slot_s ??= now;
    }
    for (const [key, count] of Object.entries(moving)) {
        countOverlap(overlap[key], count, duration);
    }
    for (const [wave, counts] of movingByWave) {
        for (const [key, count] of Object.entries(counts)) countOverlap(waveOverlap.get(wave)[key], count, duration);
    }
}

const lines = createInterface({ input: createReadStream(join(folder, 'timeline.jsonl'), 'utf8'), crlfDelay: Infinity });
for await (const line of lines) {
    if (!line) continue;
    const frame = JSON.parse(line);
    first ??= frame;
    if (last) observe(last, frame.sim_s - last.sim_s);
    last = frame;
}
if (!last || last.sim_s !== result.sim_s) throw new Error('Timeline does not include the final recorded frame');
observe(last, 0);

function taskFor(pallet, destination) {
    const task = result.tasks.find(task => task.load_id === pallet.load && task.destination === destination);
    if (!task) return null;
    return { ...task, observations: observedJobs.get(task.job_id) ?? null };
}

const arrival = phaseTimes[departurePhase];
const parked = Array.from(departure, ([vehicle_id, data], index) => {
    const expected = parkingLayout[index]?.center_m;
    const initial = data.initial_pose_m;
    const initialError = expected && initial ? Math.hypot(expected[0] - initial[0], expected[1] - initial[1]) : null;
    return { vehicle_id, ...data, expected_parking_xy_m: expected ?? null, initial_parking_error_m: initialError,
        wait_after_truck_arrival_s: arrival != null && data.first_measured_motion_s != null ? data.first_measured_motion_s - arrival : null,
        wait_at_dock_s: data.dock_arrival_s != null && data.first_dock_job_s != null ? data.first_dock_job_s - data.dock_arrival_s : null };
});
const pallets = manifest.map(pallet => {
    const stage = taskFor(pallet, pallet.staging_slot);
    const rack = taskFor(pallet, pallet.storage_slot);
    const current = last.loads.find(load => load.id === pallet.load)?.slot ?? null;
    const times = palletTimes.get(pallet.load);
    return { ...pallet, ...times, current_slot: current, truck_to_staging: stage, staging_to_rack: rack,
        staging_storage_s: times.first_staged_s != null && times.rack_pickup_started_s != null ?
            times.rack_pickup_started_s - times.first_staged_s : null,
        staging_wait_at_end_s: times.first_staged_s != null && current === pallet.staging_slot &&
            times.rack_pickup_started_s == null ? last.sim_s - times.first_staged_s : null,
        verified: current === pallet.storage_slot && [stage, rack].every(task =>
            task?.state === 'completed' && task.pickup_receipt && task.dropoff_receipt) };
});

const waits = Array.from(traffic, ([key, duration]) => {
    const [leg, phase, blocker] = JSON.parse(key);
    return { leg, phase, blocker, observed_vehicle_s: duration };
}).sort((a, b) => b.observed_vehicle_s - a.observed_vehicle_s);
const waitTotals = Object.fromEntries(['truck_to_staging', 'staging_to_rack'].map(leg => {
    const assigned = pallets.map(pallet => pallet[leg]).filter(Boolean);
    return [leg, {
        tasks_observed: assigned.length,
        queue_vehicle_s: assigned.reduce((sum, task) => sum + task.queue_wait_s, 0),
        traffic_vehicle_s: assigned.reduce((sum, task) => sum + task.traffic_wait_s, 0),
        held_vehicle_s: assigned.reduce((sum, task) => sum + task.held_s, 0),
    }];
}));
const verified = pallets.filter(pallet => pallet.verified).length;
const completedStaging = pallets.filter(pallet => pallet.truck_to_staging?.dropoff_receipt).length;
const stagingTimes = pallets.flatMap(pallet => pallet.staging_storage_s == null ? [] : [pallet.staging_storage_s]);
const observedS = last.sim_s - first.sim_s;
const report = {
    run_id: result.run_id, stop: result.stop, expected_pallets: manifest.length,
    verified_at_assigned_racks: verified, confirmed_staging_placements: completedStaging,
    peak_truck_withdrawal_native: result.peak_truck_withdraw_moving,
    lidar_synchronization: last.vehicles.flatMap(vehicle => {
        const sync = vehicle.localization;
        return Number.isFinite(sync?.lidar_pairs_deferred) ? [{ vehicle_id: vehicle.id,
            deferred_pairs: sync.lidar_pairs_deferred, processed_after_wait: sync.lidar_deferred_pairs_processed }] : [];
    }),
    actual_realtime_ratio: result.actual_ratio, start_sim_s: first.sim_s, stop_sim_s: last.sim_s,
    actual_wall_s: result.observed_wall_s, phase_first_observed_s: phaseTimes,
    rack_pallets_per_sim_hour: observedS > 0 ? verified * 3600 / observedS : null,
    rack_pallets_per_wall_hour: result.observed_wall_s > 0 ? verified * 3600 / result.observed_wall_s : null,
    staging_wait: { measured_pallets: stagingTimes.length,
        mean_s: stagingTimes.length ? stagingTimes.reduce((sum, seconds) => sum + seconds, 0) / stagingTimes.length : null,
        max_s: stagingTimes.length ? Math.max(...stagingTimes) : null },
    parking_departures: parked, overlap, unload_waves: Array.from(waveOverlap, ([wave, counts]) =>
        ({ wave: wave + 1, ...counts })), exact_task_waits: waitTotals, sampled_traffic_waits: waits, pallets,
    measurement: { time_unit: 'simulation seconds', movement: 'fresh localization and ground speed above 0.05 m/s',
        sampling: 'first observed transitions and left-endpoint intervals; gaps over 0.75 s excluded', unobserved_s: unobservedS },
};
await writeFile(join(folder, 'inbound-baseline.json'), JSON.stringify(report, null, 2) + '\n');
console.log(JSON.stringify({
    stop: report.stop, staging: completedStaging, verified_at_racks: verified,
    native_peak_withdrawing: report.peak_truck_withdrawal_native,
    parking_departures: parked.map(vehicle => [vehicle.vehicle_id, vehicle.first_measured_motion_s]),
    report: join(folder, 'inbound-baseline.json'),
}, null, 2));
