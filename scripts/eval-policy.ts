import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname } from 'node:path';
import { createNeuralPolicy, classicalPolicyDescriptor, validateDrivingPolicyModel } from '../src/autonomy/learned/policy';
import { createSafeguardedPolicy } from '../src/autonomy/learned/safety';
import type { IDrivingPolicyModel } from '../src/autonomy/learned/types';
import { defaultVehicleParameters } from '../src/autonomy/types';
import { buildDemoRide, buildHeldOutRoutes, loadSlcMap, streetNameLocator } from './lib/driving-routes';
import { driveRide } from './lib/ride-run';
import type { IRunMetrics } from './lib/ride-run';

interface ICliOptions {
  modelPath: string;
  outPath: string;
}

function parseOptions(argv: string[]): ICliOptions {
  const options: ICliOptions = { modelPath: 'public/models/driving-policy.json', outPath: 'docs/ai-driver-results.md' };

  for (let index = 0; index < argv.length; index++) {
    const value = argv[index + 1] ?? '';

    if (argv[index] === '--model') {
      options.modelPath = value;
      index++;
    } else if (argv[index] === '--out') {
      options.outPath = value;
      index++;
    }
  }

  return options;
}

function formatOptional(value: number | null, digits: number): string {
  return value === null ? 'n/a' : value.toFixed(digits);
}

function formatTable(rows: IRunMetrics[]): string {
  const header =
    '| Route | Seen in training | Driver | Completed | Mean xte (m) | Max xte (m) | Osc. / km | Stop error (m) | Predicted (s) | Actual (s) | Fallbacks | First fallback |';
  const divider = '|---|---|---|---|---|---|---|---|---|---|---|---|';
  const lines = rows.map((row) =>
    [
      '',
      row.routeName,
      row.seenInTraining ? 'yes' : 'no',
      row.driverLabel,
      row.completed ? 'yes' : `no (${row.outcome})`,
      row.meanCrossTrackMeters.toFixed(3),
      row.maxCrossTrackMeters.toFixed(2),
      row.oscillationsPerKm.toFixed(1),
      formatOptional(row.stopErrorMeters, 2),
      formatOptional(row.predictedSeconds, 1),
      formatOptional(row.actualSeconds, 1),
      String(row.fallbackCount),
      row.firstFallback === '' ? '-' : row.firstFallback,
      '',
    ].join(' | ').trim(),
  );

  return [header, divider, ...lines].join('\n');
}

function loadModel(modelPath: string): IDrivingPolicyModel | null {
  if (!existsSync(modelPath)) {
    return null;
  }

  return validateDrivingPolicyModel(JSON.parse(readFileSync(modelPath, 'utf8')));
}

function main(): void {
  const options = parseOptions(process.argv.slice(2));
  const map = loadSlcMap();
  const routes = [buildDemoRide(map.world), ...buildHeldOutRoutes(map, defaultVehicleParameters)];
  const model = loadModel(options.modelPath);
  const neural = model ? createNeuralPolicy(model) : null;
  const locateStreetName = streetNameLocator(map);
  const rows: IRunMetrics[] = [];

  for (const route of routes) {
    rows.push(driveRide(map, route, classicalPolicyDescriptor, null).metrics);

    if (neural) {
      const safeguard = createSafeguardedPolicy(neural.policy, classicalPolicyDescriptor.policy, { locateStreetName });
      rows.push(driveRide(map, route, neural, safeguard).metrics);
    }
  }

  const headerLines = [
    '# AI driver results',
    '',
    `- Date: ${new Date().toISOString().slice(0, 10)}`,
    model
      ? `- Model: \`${options.modelPath}\`, ${neural?.parameterCount ?? 0} parameters, trained ${model.trainedAt} on ${model.trainingSampleCount} samples`
      : `- Model: none found at \`${options.modelPath}\`; classical driver only`,
    '- Each run is a full ride through `RideDriver` on the SLC graph: home -> pickup -> destination -> home, window 9:00-17:00, request at 13:30, 0.02 s ticks, 20 min limit.',
    '- The neural driver runs behind the safety monitor (2.0 m cross-track, 45° heading, or stalled 3 s short of the stop; the classical expert itself peaks at 1.48 m and 40° in the demo ride\'s tight corners); a fallback hands the rest of that leg to the classical controller.',
    '- The demo ride was seen in training. The held-out pickup/drop-off pairs were never used for training, and no training ride leg shares more than 2 road segments with a held-out passenger leg (home legs still use the streets around the owner\'s home).',
    '- Oscillation counts steering sign changes per km (0.5° deadband). Stop error is the mean distance to the target at each arrival.',
    '',
    'Routes:',
    '',
    ...routes.map((route) => `- ${route.description}`),
    '',
  ];
  const table = formatTable(rows);
  const document = `${headerLines.join('\n')}\n${table}\n`;
  mkdirSync(dirname(options.outPath), { recursive: true });
  writeFileSync(options.outPath, document);
  console.log(document);
}

main();
