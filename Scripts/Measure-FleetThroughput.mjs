import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { createWriteStream } from 'node:fs';
import { createHash } from 'node:crypto';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { setTimeout as wait } from 'node:timers/promises';
import { parseArgs } from 'node:util';
import { createTelemetryServer } from '../Web/PhysicsLab/bridge.mjs';

const root = fileURLToPath(new URL('..', import.meta.url));
const { values } = parseArgs({ options: {
    vehicles: { type: 'string', default: '3,6' },
    'engine-root': { type: 'string', default: 'C:/Program Files/Epic Games/UE_5.6' },
    'sim-limit': { type: 'string', default: '4800' },
    'stall-window': { type: 'string', default: '60' },
} });
const counts = values.vehicles.split(',').map(Number);
const limit = Number(values['sim-limit']);
const stallWindow = Number(values['stall-window']);
if (!counts.every(count => count === 3 || count === 6) || new Set(counts).size !== counts.length ||
    !Number.isFinite(limit) || limit <= 0 || !Number.isFinite(stallWindow) || stallWindow <= 0) {
    throw new Error('Use vehicle counts 3 and/or 6 and positive simulation time limits.');
}

const layout = JSON.parse(await readFile(join(root, 'Config/WarehouseCampus.json'), 'utf8'));
const manifest = layout.inbound_manifest;
if (!manifest?.length) throw new Error('The configured warehouse has no wing-body manifest.');
const totalLegs = manifest.length * 2;

const folder = join(root, 'Saved/Validation/Throughput', new Date().toISOString().replace(/[:.]/g, '-'));
await mkdir(folder, { recursive: true });
console.log(`Fleet comparison outputs: ${folder}`);
await writeFile(join(folder, 'workload.json'), JSON.stringify(manifest, null, 2));
await writeFile(join(folder, 'parking-layout.json'), JSON.stringify(layout.parking, null, 2));
const sourceFiles = ['Config/WarehouseCampus.json', 'Config/CampusOperations.json', 'Binaries/Win64/UnrealEditor-ForkliftSim.dll'];
const hashes = await Promise.all(sourceFiles.map(async path => [
    path, createHash('sha256').update(await readFile(join(root, path))).digest('hex'),
]));
await writeFile(join(folder, 'run-settings.json'), JSON.stringify({
    vehicle_counts: counts, playback: '1x', physics_hz: 480, solver_iterations: 16,
    rendering: 'offscreen 1280x800, screen percentage 75', traffic_policy: 'section_windows',
    hashes: Object.fromEntries(hashes), stall_window_sim_s: stallWindow,
}, null, 2));

async function measure(count) {
    const output = join(folder, String(count));
    await mkdir(output);
    const bridge = createTelemetryServer({ port: 0, historyLimit: 3 });
    const origin = `http://127.0.0.1:${await bridge.listen()}`;
    const frames = createWriteStream(join(output, 'timeline.jsonl'), 'utf8');
    const startup = performance.now();
    let editor, editorExited, sequence, first, last, firstThirty, progress, failure;
    let stop = 'wall_limit';
    try {
        editor = spawn(join(values['engine-root'], 'Engine/Binaries/Win64/UnrealEditor-Cmd.exe'), [
            join(root, 'ForkliftSim.uproject'), '/Game/Maps/WarehouseCampus', '-game', '-WarehouseLab',
            `-CampusVehicles=${count}`, '-CampusTraffic=section_windows', '-StabilityLab', '-PayloadLab',
            '-HydraulicLab', '-Mecanum', '-ReducedMecanum', '-ReducedPhysicsHz=480', '-CampusRealtime',
            '-MecanumPositionIterations=16', '-MecanumVelocityIterations=16', '-CameraViews',
            '-RenderOffscreen', '-dx11', '-windowed', '-ResX=1280', '-ResY=800', '-ForceRes',
            '-unattended', '-nosound', '-nosplash', '-NoAssetRegistryCacheWrite',
            '-ini:Engine:[/Script/Engine.PhysicsSettings]:MaxSubstepDeltaTime=0.0020833333333333333',
            '-ini:Engine:[/Script/Engine.PhysicsSettings]:MaxSubsteps=128',
            '-ExecCmds=r.AntiAliasingMethod 1,r.ScreenPercentage 75,sg.ShadowQuality 1,sg.PostProcessQuality 1',
            `-WebTelemetry=${origin}/api/telemetry`, `-abslog=${join(output, 'unreal.log')}`,
        ], { stdio: 'ignore', windowsHide: true });
        editorExited = once(editor, 'exit').catch(error => { failure = error; });
        let receivedAt = startup;
        let nextStatus = startup;
        while (!failure && editor.exitCode === null && performance.now() - startup < 5_400_000) {
            const snapshot = await fetch(origin + '/api/snapshot', { signal: AbortSignal.timeout(5000) }).then(response => response.json());
            const frame = snapshot.latest?.frame;
            const fleet = frame?.fleet;
            const board = fleet?.task_board;
            if (snapshot.status === 'running' && board?.enabled && frame.source.sequence !== sequence) {
                sequence = frame.source.sequence;
                receivedAt = performance.now();
                if (fleet.vehicles.length !== count) throw new Error(`Expected ${count} vehicles, received ${fleet.vehicles.length}`);
                if (board.inbound_phase) {
                    const vehicles = fleet.vehicles.map(vehicle => ({ id: vehicle.vehicle_id,
                        job: vehicle.campus_job, handling: vehicle.handling_control?.state,
                        handling_reason: vehicle.handling_control?.reason,
                        moving: vehicle.drive_estimator?.localized && vehicle.drive_estimator.map_velocity_fresh &&
                            Math.hypot(vehicle.drive_estimator.ground_vx_mps, vehicle.drive_estimator.ground_vy_mps) > .05,
                        groundspeed_mps: vehicle.drive_estimator?.map_velocity_fresh ?
                            Math.hypot(vehicle.drive_estimator.ground_vx_mps, vehicle.drive_estimator.ground_vy_mps) : null,
                        lidar: vehicle.lidar_safety, localization: {
                            localized: vehicle.drive_estimator?.localized,
                            match_age_s: vehicle.drive_estimator?.match_age_s,
                            match_points: vehicle.drive_estimator?.match_points,
                            match_rms_m: vehicle.drive_estimator?.match_rms_m,
                            lidar_pairs_deferred: vehicle.drive_estimator?.lidar_pairs_deferred,
                            lidar_deferred_pairs_processed: vehicle.drive_estimator?.lidar_deferred_pairs_processed,
                            x_m: vehicle.drive_estimator?.map_x_m, y_m: vehicle.drive_estimator?.map_y_m,
                            yaw_rad: vehicle.drive_estimator?.map_yaw_rad,
                        },
                    }));
                    const previous = last;
                    last = { sim_s: board.sim_s, sent_ms: frame.source.sent_at_ms, game_fps: frame.game_fps,
                        run_id: board.run_id, kpi: board.kpi, tasks: board.tasks, loads: board.loads, vehicles,
                        waits: fleet.traffic_waits, deadlock: fleet.deadlock_vehicles, energy: board.energy,
                        peak_moving: board.peak_measured_moving,
                        peak_truck_withdraw_moving: board.peak_truck_withdraw_moving, inbound_phase: board.inbound_phase };
                    first ??= last;
                    if (!firstThirty && last.sim_s - first.sim_s >= 30) {
                        const fraction = (first.sim_s + 30 - previous.sim_s) / (last.sim_s - previous.sim_s);
                        const endMs = previous.sent_ms + fraction * (last.sent_ms - previous.sent_ms);
                        firstThirty = 30_000 / (endMs - first.sent_ms);
                    }
                    if (!frames.write(JSON.stringify(last) + '\n')) await once(frames, 'drain');

                    const signature = JSON.stringify([board.tasks.map(task => [task.phase, task.state, task.vehicle_id]),
                        vehicles.map(vehicle => [vehicle.job.state, vehicle.job.waypoint, vehicle.handling]),
                        board.energy.completed_charges]);
                    const distance = board.kpi.distance_est_m;
                    if (!progress || signature !== progress.signature || distance >= progress.distance + .15) {
                        progress = { signature, distance, time: board.sim_s };
                    }
                    if (board.inbound_phase === 'complete') {
                        const verifyLeg = (id, slot) => board.tasks.some(task =>
                            task.load_id === id && task.destination === slot && task.state === 'completed' &&
                            task.pickup_receipt && task.dropoff_receipt);
                        const verified = board.kpi.completed === totalLegs && manifest.every(expected =>
                            verifyLeg(expected.load, expected.staging_slot) && verifyLeg(expected.load, expected.storage_slot) &&
                            board.loads.some(load => load.id === expected.load && load.slot === expected.storage_slot));
                        if (!verified) throw new Error('Completed batch lacks pickup, dropoff or inventory confirmation');
                        stop = 'all_completed';
                        break;
                    }
                    const unresolved = board.tasks.filter(task => !['completed', 'cancelled', 'interrupted'].includes(task.state));
                    if (board.inbound_phase === 'recovery_required' || (unresolved.length &&
                        unresolved.every(task => task.recovery_required && ['failed', 'paused'].includes(task.state)))) {
                        stop = 'operator_recovery_required';
                        break;
                    }
                    if (board.sim_s - first.sim_s >= limit) { stop = 'simulation_limit'; break; }
                    if (board.sim_s - progress.time >= stallWindow && !board.energy.vehicles.some(vehicle => vehicle.charging)) {
                        stop = 'no_progress'; break;
                    }
                    if (receivedAt >= nextStatus) {
                        console.log(`${count} vehicles | ${board.sim_s.toFixed(1)} sim s | ${board.inbound_phase} | ${board.kpi.completed}/${totalLegs} complete | ` +
                            vehicles.map(vehicle => `${vehicle.id} ${vehicle.job.state}: ${vehicle.job.reason || vehicle.handling}`).join(' | '));
                        nextStatus = receivedAt + 20_000;
                    }
                }
            }
            if (performance.now() - receivedAt > 90_000) throw new Error('No new Unreal telemetry for 90 wall seconds');
            await wait(200);
        }
        if (failure) throw failure;
        if (editor.exitCode !== null && stop === 'wall_limit') throw new Error(`Unreal exited with code ${editor.exitCode}`);
        if (!first) throw new Error('No Unreal inbound telemetry');
    } finally {
        await Promise.all([new Promise(resolve => frames.end(resolve)), bridge.close()]);
        // The standalone editor is this script's disposable child. The report
        // uses its last running snapshot, before shutdown marks work interrupted.
        if (editor?.exitCode === null) editor.kill();
        if (editorExited) await editorExited;
    }

    const sim = last.sim_s - first.sim_s;
    const wall = (last.sent_ms - first.sent_ms) / 1000;
    const result = { vehicle_count: count, stop, start_sim_s: first.sim_s, observed_sim_s: sim, observed_wall_s: wall,
        first_30_sim_s_actual_ratio: firstThirty ?? null,
        actual_ratio: wall > 0 ? sim / wall : null, throughput_per_sim_hour: sim > 0 ? last.kpi.completed * 3600 / sim : null,
        throughput_per_wall_hour: wall > 0 ? last.kpi.completed * 3600 / wall : null,
        traffic_wait_vehicle_s: last.tasks.reduce((total, task) => total + task.traffic_wait_s, 0),
        ...last };
    await writeFile(join(output, 'result.json'), JSON.stringify(result, null, 2));
    console.log(`${count} vehicles | ${stop} | ${last.kpi.completed}/${totalLegs} complete | ${sim.toFixed(1)} sim s / ${wall.toFixed(1)} wall s`);
    return result;
}

const results = [];
for (const count of counts) {
    try { results.push(await measure(count)); }
    catch (error) {
        results.push({ vehicle_count: count, stop: 'error', error: error.message });
        console.error(error);
        process.exitCode = 1;
    }
    await writeFile(join(folder, 'comparison.json'), JSON.stringify(results, null, 2));
}
